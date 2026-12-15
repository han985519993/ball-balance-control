# 平衡球闭环控制系统（Ball Balance）

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Python](https://img.shields.io/badge/Python-3.10%2B-blue.svg)](https://www.python.org/)
[![Vision](https://img.shields.io/badge/Vision-MaixCAM2-orange.svg)]()

用**机器视觉测位置 + 步进电机摆杆**把小球稳定在轨道中心的一套完整实验平台：MaixCAM2 相机识别小球并把坐标经串口回传，下位机驱动 42 步进电机调整轨道倾角，上位机负责数据采集、PID 调参与自动平衡控制。

项目最初为「平衡球」控制实验搭建，重点不在炫技，而在**把一条完整的「感知 → 决策 → 执行 → 采集 → 复盘」链路跑通并留下可复现的数据**。

---

## 目录

- [系统组成](#系统组成)
- [目录结构](#目录结构)
- [硬件与接线](#硬件与接线)
- [串口协议](#串口协议)
- [视觉与标定](#视觉与标定)
- [控制算法](#控制算法)
- [运行方式](#运行方式)
- [数据采集](#数据采集)
- [自测](#自测)
- [已知问题](#已知问题)
- [许可与第三方](#许可与第三方)

---

## 系统组成

```
┌──────────────┐   串口 115200    ┌──────────────┐   串口 115200   ┌───────────────┐
│  MaixCAM2    │ ──── 坐标 x ───> │  上位机 PC    │ ── SPEED/GOTO ─> │  电机控制板    │
│  (视觉识别)   │                  │  Python GUI  │ <── POS 回读 ── │  (步进驱动)    │
└──────────────┘                  └──────────────┘                 └───────────────┘
                                         │                                  │
                                         │ CSV 记录                          │ 脉冲 / 方向
                                         ▼                                  ▼
                                   离线分析与调参                     42 步进电机 → 摆杆
```

- **视觉端**：MaixCAM2（Sipeed），`maix` Python SDK，取相机中间 16:3 有效带（640×120），检测小球并输出横向像素坐标。
- **上位机**：Python 3 + tkinter GUI，负责串口收发、状态机控制、PID 计算、CSV 记录与可视化。
- **执行端**：步进电机拉动摆杆改变轨道倾角；闭环由视觉位置反馈构成。

---

## 目录结构

```
ball-balance-control/
├── auto_balance_gui.py            # 主程序：GUI + 自动平衡状态机 + PID + 数据记录（约 2100 行）
├── collect_data.py                # 采集核心：串口解析、视觉标定、计划生成、CSV 写入
├── collect_data_gui.py            # 采集专用 GUI（手动/阶跃/保持/随机增量的实验编排）
├── headless_center_train.py       # 无界面：中心 PID 自动整定脚本
├── edge_release_test.py           # 无界面：边缘释放/回中测试
├── main.py                        # MaixCAM2 端：检测 + UART0 发送
├── maix_ball_vision_uart_cxcy.py  # MaixCAM2 端：输出 cx/cy 原始像素的版本
├── firmware/
│   └── stm32f103/                 # STM32F103RC + ATD5984 步进驱动参考工程（Keil）
│       ├── USER/                  # main.c、启动文件、Template.uvprojx
│       ├── HAREWARE/              # ADC、ATD5984 步进驱动
│       ├── SYSTEM/                # delay / sys / usart
│       └── STM32F10x_FWLib/       # ST 标准外设库
├── requirements.txt
├── run_auto_balance.bat           # 双击启动自动平衡
├── run_collect_gui.bat            # 双击启动采集 GUI
├── LICENSE
└── README.md
```

> `firmware/` 是**步进驱动参考实现**（角度往返演示），详见[已知问题](#已知问题)第 2 条。

---

## 硬件与接线

| 部件 | 说明 |
|---|---|
| 视觉 | MaixCAM2，UART0：`U0T/A28` → USB-TTL RX，`U0R/A29` → USB-TTL TX，GND 共地 |
| 电机控制板 | 串口 115200 文本协议（实机为 ESP32-S3 步进板，见已知问题） |
| 步进电机 | 42 步进，1.8°/整步，驱动器 16 细分 → **0.1125°/脉冲** |
| 驱动芯片 | ATD5984（STEP / DIR / SLEEP 三线控制） |
| 结构 | 步进电机带动摆杆，摆杆推动轨道一端升降，改变小球滚动的加速度 |

STM32F103RC 参考工程的引脚分配（`HAREWARE/ATD5984/ATD5984.h`）：

| 信号 | 引脚 |
|---|---|
| STEP | PC8 |
| DIR | PC13 |
| SLEEP（使能） | PD2 |
| 串口 | USART1，115200 |
| 电池采样 | ADC1 |

步进 PWM 由 TIM 输出，`STEP_A_PWM_Init(7199, 6)`，脉冲频率决定角速度。

---

## 串口协议

上位机与电机控制板之间是**按行分隔的纯文本协议**（UTF-8，`\n` 结尾），无需二进制解析，便于串口助手直接调试。

### 上位机 → 控制板

| 命令 | 含义 |
|---|---|
| `SPEED <n>` | 设置步进速度，单位 steps/s |
| `GOTO <n>` | 运动到目标步数位置（相对软件零点，可正可负） |
| `POS?` | 查询当前位置 |
| `STOP` | 立即停止 |

### 控制板 → 上位机

```text
POS current=<当前步数> target=<目标步数> moving=<0|1> speed=<steps/s>
```

上位机按 `current / target / moving / speed` 四个键值解析，并记录接收时刻（wall clock + monotonic），用于后续分析指令延迟。

### 视觉 → 上位机

视觉端每 33 ms 发一行，可接受多种格式（`collect_data.py` 的 `parse_vision_line`）：

- `x=<cm>` / `ball_x=<cm>` / `position=<cm>`
- `cx=<px> cy=<px>`（自动按标定换算成 cm）
- `timestamp,x`（两个数字，最后一个是位置）
- 可选时间戳键：`t` / `time` / `timestamp` / `ts` / `vision_timestamp`

---

## 视觉与标定

小球位置用**手工标尺标定**，把像素中心映射到厘米：

| 参考点 | 像素 cx |
|---|---|
| −10 cm | 45 |
| −5 cm | 150 |
| 0 cm | 264 |
| +5 cm | 375 |
| +10 cm | 485 |

由此得到 `ZERO_CX_PX = 264.0`、`PX_PER_CM_NEG ≈ 21.9`、`PX_PER_CM_POS ≈ 22.1`，两侧比例分别计算以吸收镜头畸变造成的轻微不对称。

MaixCAM2 端只取画面中部的 **640×120** 条带（16:3），因为轨道占据的正是这一带：既减少无效像素，也避免上下区域的反光干扰。检测使用 `maix.nn` 的 **YOLOv5** 模型（`model_311343.mud`）加面积过滤，输出球心 `cx/cy`；`maix_ball_vision_uart_cxcy.py` 保留原始像素输出，便于在上位机侧重标。

> **模型文件不随仓库分发**：脚本按当前目录 `model_311343.mud` → `/root/models/lase/model_311343.mud` 的顺序查找，需要自行训练并放到设备上。

> **换相机、换镜头、换安装高度后必须重新标定**，否则 `cm` 坐标整体偏移，PID 会稳定在错误的点。

---

## 控制算法

`auto_balance_gui.py` 中的中心 PID（`compute_center_pid_target`）：

| 参数 | 值 |
|---|---|
| `CENTER_PID_KP` | 18.0 |
| `CENTER_PID_KI` | 0.0（积分未启用） |
| `CENTER_PID_KD` | 8.0 |
| `CENTER_PID_MAX_STEPS` | 360 |
| 最小/中等/强输出 | 70 / 120 / 220 步 |
| 制动段 | 260 步，阻尼 120 步 |
| 边缘逃逸 | 320 步起，按 40 步递增，上限 560 步 |

设计要点：

- **分段输出下限**：偏差很小时按 70/120/220 分档给一个最小动作量，克服静摩擦死区，否则小幅偏差会被电机「吃掉」。
- **速度项参与阻尼**：`vx` 与位置同向时提前反向制动，抑制过冲。
- **制动段 + 阻尼段**：快速接近目标时先按固定步数反打，再切换小步长微调。
- **边缘逃逸**：小球接近轨道端点时不再走 PID，直接大步长反向拉回，优先保证不脱轨。
- **扰动训练**：`compute_training_perturb_target` 在保持位置时注入 8~55 步的随机扰动，用于采集带扰动的数据。

`headless_center_train.py` 是同一套算法的无界面版本（控制周期 40 ms，视觉 α=0.70、速度 α=0.45），用于批量跑整定实验。

---

## 运行方式

### 1. 环境

```bash
pip install -r requirements.txt      # 仅需 pyserial
```

GUI 依赖标准库 `tkinter`（Windows 官方 Python 自带）。视觉端脚本在 MaixCAM2 上运行，依赖设备自带的 `maix` SDK，**不在 PC 上安装**。

### 2. 视觉端（MaixCAM2）

```bash
# 将脚本放到设备上执行，UART0 接到 USB-TTL
python main.py
```

### 3. 上位机

```bash
python auto_balance_gui.py --auto-connect    # 自动扫描串口并连接
python collect_data_gui.py                   # 只采集，不自动控制
```

Windows 用户可直接双击 `run_auto_balance.bat` / `run_collect_gui.bat`。

无界面模式：

```bash
python collect_data.py --motor-port COM23 --vision-port COM22 --mode step_response
python headless_center_train.py
python edge_release_test.py
```

### 4. GUI 常用参数

`auto_balance_gui.py` 支持的启动参数：

| 参数 | 作用 |
|---|---|
| `--auto-connect` | 自动探测并连接两个串口 |
| `--auto-center` | 启动后立即执行回中 |
| `--auto-task` | 自动跑完整任务序列 |
| `--center-training` | 进入中心扰动训练 |
| `--neutral-position <n>` | 强制指定机械零点步数 |

---

## 数据采集

`collect_data.py` 支持 5 种实验模式：`manual_rounds` / `step_response` / `hold_positions` / `random_delta` / `listen_only`。

CSV 每行包含时间戳、行类型、阶段、目标位置、原始与滤波后的位置、速度、电机 current/target/moving/speed、指令事件等字段，行类型区分 `sample` / `action_event` 等，便于离线画阶跃响应、算延迟和拟合模型。

采集文件默认写入脚本同目录下的 `data/`（已在 `.gitignore` 中排除）。

---

## 自测

无需硬件即可验证控制逻辑：

```bash
python auto_balance_gui.py --self-test
```

自测覆盖 PD 用例、积分限幅、前馈、制动判据、中心 PID、扰动目标六组断言。**当前有 2 个中心 PID 用例不通过**，见下节。

---

## 已知问题

### 1. 中心 PID 自测有 2 个用例不通过（保留原始控制逻辑）

`auto_balance_gui.py --self-test` 在中心 PID 一组中断言失败，其余各组均通过：

| 输入 | 期望 | 实际 |
|---|---|---|
| `x=-3.0 cm, vx=-4.8 cm/s` | 100 步 | **92 步** |
| `x=-1.6 cm, vx=+6.0 cm/s` | 58 步 | **-19 步** |

第一条是输出幅值差 8 步（限幅与分档叠加的结果），第二条方向相反 —— 说明这两组期望值是按更早一版的 PD 增益写的，后来调参改动了 `KP/KD` 与分档阈值，用例没有同步更新。

**处理方式：保留原始控制逻辑不做修改，等实机调参时再连同期望值一起更新。** 这比「改期望值让测试通过」诚实，也避免掩盖真实的调参变化。将这两处期望值临时改为实际值后，整组自测可通过，可据此确认其余逻辑正确。

### 2. 电机控制固件不在本仓库

上位机使用 `SPEED / GOTO / POS? / STOP` 文本协议，实机对接的是 **ESP32-S3 步进控制板**（见 `collect_data.py` 的参数说明）。该固件未随本仓库发布。

仓库内的 `firmware/stm32f103/` 是**步进驱动的参考实现**：STM32F103RC + ATD5984，包含 GPIO/定时器 PWM 配置、脉冲计数、角度换算（0.1125°/脉冲）与 `MotorA_GotoAngle()` 等接口，`USER/main.c` 为 0→90→180° 往返演示。它可以直接烧录验证电机与驱动板，但**不含上述文本协议的命令解析层**。要接入上位机，需在其基础上补一个 USART1 行缓冲 + 命令分发，并按协议格式回 `POS ...`。

### 3. 无界面脚本的串口是硬编码的

`headless_center_train.py` 与 `edge_release_test.py` 顶部写死了 `COM23`（电机）/ `COM22`（视觉）。换机器或换 USB 口需要改这两行；GUI 版本会按 `COM23 → COM21`（电机）与 `COM22 → COM21`（视觉）顺序探测，并在下拉框里列出全部串口。

### 4. 视觉标定依赖现场

标定表与 `ZERO_CX_PX` / `PX_PER_CM_*` 是按当时的相机高度与轨道位置实测的。重新安装后必须重标，否则位置零点偏移，平衡点会整体漂移。

### 5. YOLOv5 模型文件不在仓库中

`main.py` 依赖 `model_311343.mud`（MaixCAM2 的 YOLOv5 模型），该文件未随仓库发布。没有它视觉端无法启动检测，需自行采集小球图像训练后放到设备目录。

---

## 许可与第三方

本项目原创代码（上位机 Python、视觉脚本、控制算法）以 **MIT License** 发布，详见 [LICENSE](LICENSE)。

以下内容版权归各自权利人，不在 MIT 授权范围内：

- `firmware/stm32f103/` 中的 ST 标准外设库（`STM32F10x_FWLib`、`CORE`、`USER/stm32f10x*`）版权归 STMicroelectronics；
- `firmware/stm32f103/USER/main.c` 与 `HAREWARE/ATD5984/` 源自轮趣科技（WHEELTEC）步进驱动示例，保留原厂版权声明，仅作参考；
- MaixCAM2 的 `maix` SDK 及其模型文件归 Sipeed 所有。

代码按「现状」提供，实验涉及的电气与机械操作请自行评估安全风险。

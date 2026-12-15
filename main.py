from maix import camera, display, image, nn, app, comm, time, uart, pinmap, err
import struct
import os

REPORT_ON = True
APP_CMD_DETECT_RES = 0x02
RATIO = 16 / 3

# MaixCAM2 UART0: U0T / U0R
# U0T / A28 / UART0_TX -> USB-TTL RX
# U0R / A29 / UART0_RX -> USB-TTL TX, optional
# GND -> USB-TTL GND
DATA_UART_DEV = "/dev/ttyS0"
DATA_UART_BAUD = 115200
DATA_UART_TX_PIN = "A28"
DATA_UART_RX_PIN = "A29"
DATA_UART_TX_FUNC = "UART0_TX"
DATA_UART_RX_FUNC = "UART0_RX"

SEND_PERIOD_MS = 33
HEARTBEAT_PERIOD_MS = 1000
BALL_CLASS_ID = -1

# Manual ruler calibration, using ball center x pixel.
# 0cm: cx=264
# -5cm: cx=150
# +5cm: cx=375
# -10cm: cx=45
# +10cm: cx=485
ZERO_CX_PX = 264.0
PX_PER_CM_NEG = (264.0 - 45.0) / 10.0
PX_PER_CM_POS = (485.0 - 264.0) / 10.0


def encode_objs(objs):
    body = b""
    for obj in objs:
        body += struct.pack("<hhHHHf", obj.x, obj.y, obj.w, obj.h, obj.class_id, obj.score)
    return body


def init_data_uart():
    try:
        print("UART devices:", uart.list_devices())
    except Exception as e:
        print("UART list warning:", e)

    if DATA_UART_TX_PIN and DATA_UART_RX_PIN:
        try:
            err.check_raise(pinmap.set_pin_function(DATA_UART_TX_PIN, DATA_UART_TX_FUNC), "Failed to set UART TX")
            err.check_raise(pinmap.set_pin_function(DATA_UART_RX_PIN, DATA_UART_RX_FUNC), "Failed to set UART RX")
        except Exception as e:
            print("UART pinmap warning:", e)

    serial_dev = uart.UART(DATA_UART_DEV, DATA_UART_BAUD)
    serial_dev.write_str("# vision uart ready\r\n")
    serial_dev.write_str("# output: t=<seconds>,x=<cm>,x_px=<px>,score=<conf>\r\n")
    return serial_dev


def select_ball(objs):
    best = None
    for obj in objs:
        if BALL_CLASS_ID >= 0 and obj.class_id != BALL_CLASS_ID:
            continue
        if best is None or obj.score > best.score:
            best = obj
    return best


def cx_to_cm(cx):
    if cx >= ZERO_CX_PX:
        return (cx - ZERO_CX_PX) / PX_PER_CM_POS
    return (cx - ZERO_CX_PX) / PX_PER_CM_NEG


def cm_to_screen_x(cm, left, right):
    zero_x = (left + right) / 2
    half_w = (right - left) / 2
    return int(zero_x + (cm / 10.0) * half_w)


model_path = "model_311343.mud"
if not os.path.exists(model_path):
    model_path = "/root/models/lase/model_311343.mud"
detector = nn.YOLOv5(model=model_path)

CAM_W = 640
CAM_H = 480
MODEL_W = detector.input_width()
MODEL_H = detector.input_height()

cam = camera.Camera(CAM_W, CAM_H, detector.input_format())
dis = display.Display()
p = comm.CommProtocol(buff_size=1024)
data_uart = init_data_uart()

last_time = time.ticks_ms()
last_send_time = 0
last_heartbeat_time = 0

while not app.need_exit():
    img_origin = cam.read()
    img_infer = img_origin.resize(MODEL_W, MODEL_H)
    objs = detector.detect(img_infer, conf_th=0.5, iou_th=0.45)

    scale_x = CAM_W / MODEL_W
    scale_y = CAM_H / MODEL_H
    for obj in objs:
        obj.x = int(obj.x * scale_x)
        obj.y = int(obj.y * scale_y)
        obj.w = int(obj.w * scale_x)
        obj.h = int(obj.h * scale_y)

    ball = select_ball(objs)
    ball_cx = None
    ball_cy = None
    ball_x_cm = None

    if ball:
        ball_cx = ball.x + ball.w / 2
        ball_cy = ball.y + ball.h / 2
        ball_x_cm = cx_to_cm(ball_cx)

    if len(objs) > 0 and REPORT_ON:
        body = encode_objs(objs)
        p.report(APP_CMD_DETECT_RES, body)

    now = time.ticks_ms()
    if ball and now - last_send_time >= SEND_PERIOD_MS:
        t = now / 1000.0
        data_uart.write_str(
            f"t={t:.3f},x={ball_x_cm:.3f},x_px={ball_cx:.1f},score={ball.score:.3f}\r\n"
        )
        last_send_time = now
    elif now - last_heartbeat_time >= HEARTBEAT_PERIOD_MS:
        data_uart.write_str("# status=no_ball\r\n")
        last_heartbeat_time = now

    for obj in objs:
        img_origin.draw_rect(obj.x, obj.y, obj.w, obj.h, color=image.COLOR_RED)
        msg = f"{detector.labels[obj.class_id]}: {obj.score:.2f}"
        img_origin.draw_string(obj.x, obj.y, msg, color=image.COLOR_RED)

    if ball:
        img_origin.draw_circle(int(ball_cx), int(ball_cy), 5, color=image.COLOR_GREEN, thickness=2)
        img_origin.draw_string(
            int(ball_cx) + 8,
            int(ball_cy),
            f"X={ball_x_cm:+.2f}cm",
            color=image.COLOR_GREEN,
        )

    w = img_origin.width()
    h = img_origin.height()
    target_w = h * RATIO

    if target_w <= w:
        cut_w = int((w - target_w) / 2)
        show_img = img_origin.crop(cut_w, 0, int(target_w), h)
    else:
        target_h = w / RATIO
        cut_h = int((h - target_h) / 2)
        show_img = img_origin.crop(0, cut_h, w, int(target_h))

    dt = now - last_time
    last_time = now
    fps = 1000.0 / dt if dt > 0 else 0
    show_img.draw_string(10, 10, f"FPS:{fps:.1f}", color=image.COLOR_GREEN, scale=1.5)

    if ball:
        show_img.draw_string(10, 42, f"X:{ball_x_cm:+.2f}cm", color=image.COLOR_GREEN, scale=1.5)
    else:
        show_img.draw_string(10, 42, "no ball", color=image.COLOR_RED, scale=1.5)

    ruler_left = 90
    ruler_right = show_img.width() - 90
    ruler_y = show_img.height() - 42

    show_img.draw_line(ruler_left, ruler_y, ruler_right, ruler_y, color=image.COLOR_WHITE, thickness=2)

    for cm in range(-10, 11):
        tick_x = cm_to_screen_x(cm, ruler_left, ruler_right)
        tick_h = 22 if cm % 5 == 0 else 12
        show_img.draw_line(tick_x, ruler_y, tick_x, ruler_y + tick_h, color=image.COLOR_WHITE, thickness=2)
        if cm % 5 == 0:
            label = "0" if cm == 0 else f"{cm:+d}"
            show_img.draw_string(tick_x - 14, ruler_y - 28, label, color=image.COLOR_WHITE)

    if ball:
        pointer_x = cm_to_screen_x(max(-10, min(10, ball_x_cm)), ruler_left, ruler_right)
        show_img.draw_circle(pointer_x, ruler_y + 30, 5, color=image.COLOR_GREEN, thickness=2)
        show_img.draw_line(pointer_x, ruler_y + 8, pointer_x, ruler_y + 26, color=image.COLOR_GREEN, thickness=2)

    dis.show(show_img)

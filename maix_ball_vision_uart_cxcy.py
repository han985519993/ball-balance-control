from maix import camera, display, image, nn, app, comm, time, uart, pinmap, err
import struct
import os

REPORT_ON = True
APP_CMD_DETECT_RES = 0x02

# MaixCAM2 UART0:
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

# Keep this exactly in the same coordinate system as your latest calibration.
CAM_W = 640
CAM_H = 480

# 16:9 display canvas. The real useful camera view is the middle 16:3 band.
SHOW_W = 640
SHOW_H = 360
VIEW_W = SHOW_W
VIEW_H = int(SHOW_W * 3 / 16)  # 640x120
VIEW_SRC_X = 0
VIEW_SRC_Y = int((CAM_H - VIEW_H) / 2)  # 180
VIEW_DST_X = 0
VIEW_DST_Y = int((SHOW_H - VIEW_H) / 2)  # 120
VIEW_DST_BOTTOM = VIEW_DST_Y + VIEW_H

# Ruler calibration from measured ball center pixels.
# The +9/+10 cm samples jumped to cx~108, cy~416, so they are bad detections.
CALIBRATION_POINTS = [
    (-8.0, 150.0, 256.0),
    (-7.0, 172.0, 259.0),
    (-6.0, 192.0, 258.0),
    (-5.0, 218.0, 256.0),
    (-4.0, 252.0, 258.0),
    (-3.0, 268.0, 258.0),
    (-2.0, 298.0, 259.5),
    (-1.0, 321.0, 259.0),
    (0.0, 346.0, 258.6),
    (1.0, 371.0, 260.0),
    (2.0, 394.0, 259.0),
    (3.0, 419.0, 259.0),
    (4.0, 442.0, 261.5),
    (5.0, 471.0, 262.0),
    (6.0, 491.0, 260.0),
    (7.0, 510.0, 261.0),
    (8.0, 537.0, 261.5),
]

VALID_CY_MIN = 220.0
VALID_CY_MAX = 310.0
RULER_MIN_CM = -12
RULER_MAX_CM = 12
RULER_MARGIN_PX = 42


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

    try:
        err.check_raise(pinmap.set_pin_function(DATA_UART_TX_PIN, DATA_UART_TX_FUNC), "Failed to set UART TX")
        err.check_raise(pinmap.set_pin_function(DATA_UART_RX_PIN, DATA_UART_RX_FUNC), "Failed to set UART RX")
    except Exception as e:
        print("UART pinmap warning:", e)

    serial_dev = uart.UART(DATA_UART_DEV, DATA_UART_BAUD)
    serial_dev.write_str("# vision uart ready\r\n")
    serial_dev.write_str("# output: t=<seconds>,x=<cm>,cx=<px>,cy=<px>,w=<px>,h=<px>,score=<conf>\r\n")
    return serial_dev


def select_ball(objs):
    best = None
    for obj in objs:
        if BALL_CLASS_ID >= 0 and obj.class_id != BALL_CLASS_ID:
            continue
        if best is None or obj.score > best.score:
            best = obj
    return best


def interpolate_x_from_cx(cx):
    points = CALIBRATION_POINTS
    if cx <= points[0][1]:
        left = points[0]
        right = points[1]
    elif cx >= points[-1][1]:
        left = points[-2]
        right = points[-1]
    else:
        left = points[0]
        right = points[-1]
        for i in range(len(points) - 1):
            if points[i][1] <= cx <= points[i + 1][1]:
                left = points[i]
                right = points[i + 1]
                break

    left_cm, left_cx, _left_cy = left
    right_cm, right_cx, _right_cy = right
    if right_cx == left_cx:
        return left_cm
    ratio = (cx - left_cx) / (right_cx - left_cx)
    return left_cm + ratio * (right_cm - left_cm)


def cx_to_cm(cx, cy):
    if cy < VALID_CY_MIN or cy > VALID_CY_MAX:
        return None
    x_cm = interpolate_x_from_cx(cx)
    if x_cm < RULER_MIN_CM:
        return float(RULER_MIN_CM)
    if x_cm > RULER_MAX_CM:
        return float(RULER_MAX_CM)
    return x_cm


def cm_to_ruler_screen_x(cm):
    usable_w = SHOW_W - 2 * RULER_MARGIN_PX
    ratio = (cm - RULER_MIN_CM) / (RULER_MAX_CM - RULER_MIN_CM)
    return int(RULER_MARGIN_PX + ratio * usable_w)


def draw_object_on_view(canvas, obj, label):
    crop_left = VIEW_SRC_X
    crop_top = VIEW_SRC_Y
    crop_right = VIEW_SRC_X + VIEW_W
    crop_bottom = VIEW_SRC_Y + VIEW_H

    x1 = max(obj.x, crop_left)
    y1 = max(obj.y, crop_top)
    x2 = min(obj.x + obj.w, crop_right)
    y2 = min(obj.y + obj.h, crop_bottom)
    if x2 <= x1 or y2 <= y1:
        return

    dx = VIEW_DST_X + x1 - crop_left
    dy = VIEW_DST_Y + y1 - crop_top
    dw = x2 - x1
    dh = y2 - y1
    canvas.draw_rect(int(dx), int(dy), int(dw), int(dh), color=image.COLOR_RED, thickness=2)
    canvas.draw_string(int(dx), max(VIEW_DST_Y + 2, int(dy) - 18), label, color=image.COLOR_RED)


def draw_ruler(canvas, x_cm):
    ruler_y = VIEW_DST_BOTTOM + 52
    canvas.draw_line(
        RULER_MARGIN_PX,
        ruler_y,
        SHOW_W - RULER_MARGIN_PX,
        ruler_y,
        color=image.COLOR_WHITE,
        thickness=2,
    )

    for cm in range(RULER_MIN_CM, RULER_MAX_CM + 1):
        tick_x = cm_to_ruler_screen_x(float(cm))
        tick_h = 24 if cm % 2 == 0 else 12
        canvas.draw_line(tick_x, ruler_y, tick_x, ruler_y + tick_h, color=image.COLOR_WHITE, thickness=2)
        if cm % 2 == 0:
            label = "0" if cm == 0 else f"{cm:+d}"
            canvas.draw_string(tick_x - 15, ruler_y - 30, label, color=image.COLOR_WHITE)

    if x_cm is not None:
        pointer_x = cm_to_ruler_screen_x(x_cm)
        canvas.draw_line(pointer_x, ruler_y - 16, pointer_x, ruler_y + 30, color=image.COLOR_GREEN, thickness=3)
        canvas.draw_circle(pointer_x, ruler_y + 34, 5, color=image.COLOR_GREEN, thickness=2)


model_path = "model_311343.mud"
if not os.path.exists(model_path):
    model_path = "/root/models/xc/model_311343.mud"
detector = nn.YOLOv5(model=model_path)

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
        ball_x_cm = cx_to_cm(ball_cx, ball_cy)

    if len(objs) > 0 and REPORT_ON:
        body = encode_objs(objs)
        p.report(APP_CMD_DETECT_RES, body)

    now = time.ticks_ms()
    if ball and ball_x_cm is not None and now - last_send_time >= SEND_PERIOD_MS:
        t = now / 1000.0
        data_uart.write_str(
            f"t={t:.3f},x={ball_x_cm:.3f},cx={ball_cx:.1f},cy={ball_cy:.1f},w={ball.w},h={ball.h},score={ball.score:.3f}\r\n"
        )
        last_send_time = now
    elif (not ball or ball_x_cm is None) and now - last_heartbeat_time >= HEARTBEAT_PERIOD_MS:
        data_uart.write_str("# status=no_ball\r\n" if not ball else "# status=bad_cy\r\n")
        last_heartbeat_time = now

    dt = now - last_time
    last_time = now
    fps = 1000.0 / dt if dt > 0 else 0

    view_img = img_origin.crop(VIEW_SRC_X, VIEW_SRC_Y, VIEW_W, VIEW_H)
    canvas = image.Image(SHOW_W, SHOW_H, image.Format.FMT_RGB888)
    canvas.draw_image(VIEW_DST_X, VIEW_DST_Y, view_img)

    for obj in objs:
        label = f"{detector.labels[obj.class_id]}:{obj.score:.2f}"
        draw_object_on_view(canvas, obj, label)

    if ball:
        dst_cx = int(VIEW_DST_X + ball_cx - VIEW_SRC_X)
        dst_cy = int(VIEW_DST_Y + ball_cy - VIEW_SRC_Y)
        if VIEW_DST_Y <= dst_cy <= VIEW_DST_BOTTOM:
            canvas.draw_circle(dst_cx, dst_cy, 5, color=image.COLOR_GREEN, thickness=2)

    if ball and ball_x_cm is not None:
        x_text = f"X:{ball_x_cm:+.2f}cm"
    elif ball:
        x_text = "X:-- bad cy"
    else:
        x_text = "X:-- no ball"

    canvas.draw_string(24, 34, x_text, color=image.COLOR_GREEN, scale=2.0)
    canvas.draw_string(SHOW_W - 150, 42, f"FPS:{fps:.1f}", color=image.COLOR_GREEN, scale=1.2)
    draw_ruler(canvas, ball_x_cm)

    dis.show(canvas)

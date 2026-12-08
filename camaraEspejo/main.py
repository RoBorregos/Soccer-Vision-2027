import sensor
import time
import math
import pyb
from pyb import UART
CENTER_X = 180
CENTER_Y = 117
ROBOT_RADIUS = 10
MIRROR_RADIUS = 100
ANGLE_OFFSET = -2.4
INVERT_ANGLE = True
CAMERA_BRIGHTNESS = -2
CAMERA_CONTRAST = -4
CAMERA_SATURATION = -6
MIN_PIXELS = 10
MIN_AREA = 10
BALL_MIN_ROUNDNESS = 0.3
GOAL_PIXELS_THRESHOLD = 100
GOAL_AREA_THRESHOLD = 300
BALL_THRESHOLDS = [
    (46, 65, 12, 47, 21, 30),
    (48, 68, 15, 41, 19, 32)
]
YELLOW_THRESHOLDS = [
    (41, 68, 0, 22, 27, 42),
    (34, 73, -3, 19, 29, 46)
]
BLUE_THRESHOLDS = [
    (13, 14, -3, 12, -11, -8),
    (9, 17, -5, 18, -14, -3),
    (13, 19, 5, 8, -18, -3),
]
uart = UART(3, 115200)
led = pyb.LED(3)
def initialize_sensor():
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_auto_whitebal(True)
    sensor.skip_frames(time=2000)
    r_gain, g_gain, b_gain = sensor.get_rgb_gain_db()
    sensor.set_auto_gain(False)
    sensor.set_auto_exposure(False)
    sensor.set_auto_whitebal(False, rgb_gain_db=(r_gain - 1.4, g_gain, b_gain - 1.0))
    sensor.set_brightness(CAMERA_BRIGHTNESS)
    sensor.set_contrast(CAMERA_CONTRAST)
    sensor.set_saturation(CAMERA_SATURATION)
def center(img):
    cx = CENTER_X if CENTER_X is not None else img.width() // 2
    cy = CENTER_Y if CENTER_Y is not None else img.height() // 2
    return cx, cy
def field_roi(img, cx, cy):
    x = max(cx - MIRROR_RADIUS, 0)
    y = max(cy - MIRROR_RADIUS, 0)
    w = min(cx + MIRROR_RADIUS, img.width()) - x
    h = min(cy + MIRROR_RADIUS, img.height()) - y
    return (x, y, w, h)
def wrap180(ang):
    while ang > 180.0:
        ang -= 360.0
    while ang < -180.0:
        ang += 360.0
    return ang
def polar(x, y, cx, cy):
    dx = x - cx
    dy = cy - y
    dist = math.sqrt(dx * dx + dy * dy)
    ang = math.degrees(math.atan2(dx, dy))
    if INVERT_ANGLE:
        ang = -ang
    return dist, wrap180(ang + ANGLE_OFFSET)
def in_field(dist):
    return ROBOT_RADIUS < dist < MIRROR_RADIUS
def roundness(b):
    try:
        return b.roundness()
    except AttributeError:
        return 1.0
def detect_ball(img, roi, cx, cy):
    blobs = img.find_blobs(BALL_THRESHOLDS, roi=roi, pixels_threshold=MIN_PIXELS,
                           area_threshold=MIN_AREA, merge=True)
    for b in sorted(blobs, key=lambda b: b.area(), reverse=True):
        dist, ang = polar(b.cx(), b.cy(), cx, cy)
        if not in_field(dist) or roundness(b) <= BALL_MIN_ROUNDNESS:
            continue
        img.draw_rectangle(b.rect(), color=(255, 255, 255))
        img.draw_line((cx, cy, b.cx(), b.cy()), color=(255, 0, 0))
        return dist, ang, b.area()
    return 0, 0, 0
def detect_goal(img, roi, thresholds, color, cx, cy):
    blobs = img.find_blobs(thresholds, roi=roi, pixels_threshold=GOAL_PIXELS_THRESHOLD,
                           area_threshold=GOAL_AREA_THRESHOLD, merge=True)
    for b in sorted(blobs, key=lambda b: b.area(), reverse=True):
        dist, ang = polar(b.cx(), b.cy(), cx, cy)
        if not in_field(dist):
            continue
        img.draw_rectangle(b.rect(), color=color)
        img.draw_line((cx, cy, b.cx(), b.cy()), color=color)
        return dist, ang
    return 0, 0
def draw_guides(img, cx, cy):
    img.draw_circle(cx, cy, ROBOT_RADIUS, color=(255, 0, 255))
    img.draw_circle(cx, cy, MIRROR_RADIUS, color=(255, 0, 255))
    img.draw_cross(cx, cy, color=(255, 255, 255), size=10)
    rad = math.radians(-ANGLE_OFFSET if not INVERT_ANGLE else ANGLE_OFFSET)
    fx = int(cx + MIRROR_RADIUS * math.sin(rad))
    fy = int(cy - MIRROR_RADIUS * math.cos(rad))
def main():
    initialize_sensor()
    clock = time.clock()
    while True:
        led.toggle()
        clock.tick()
        img = sensor.snapshot()
        cx, cy = center(img)
        roi = field_roi(img, cx, cy)
        d_ball, a_ball, area_ball = detect_ball(img, roi, cx, cy)
        d_y, a_y = detect_goal(img, roi, YELLOW_THRESHOLDS, (0, 255, 0), cx, cy)
        d_b, a_b = detect_goal(img, roi, BLUE_THRESHOLDS, (0, 0, 255), cx, cy)
        draw_guides(img, cx, cy)
        data = "{:.1f} {:.1f} {} {:.1f} {:.1f} {:.1f} {:.1f}\n".format(
            d_ball, a_ball, area_ball, d_y, a_y, d_b, a_b)
        uart.write(data)
        print(clock.fps(), "fps |", data)
main()

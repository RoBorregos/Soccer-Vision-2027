# Calibrador de umbrales LAB - CAMARA ESPEJO / omnidireccional (OpenMV, API sensor)
#
# Uso:
#   1. Abrir este archivo en OpenMV IDE y darle Run (NO guardarlo como main.py).
#   2. Por cada objetivo de TARGETS el cuadro amarillo aparece a (dist, angulo) del
#      centro del espejo, con la MISMA convencion de angulo que main.py (0 = frente).
#      Pon el objeto ahi durante AIM_MS; luego captura. Con TRACK=True el cuadro
#      sigue al objeto dentro del anillo util: muevelo alrededor del robot y a
#      distintas distancias para cubrir la distorsion del espejo.
#   3. Al terminar cada objetivo se imprime el bloque listo para pegar en main.py
#      y se muestra un preview con los blobs detectados (solo dentro del anillo).
#
# IMPORTANTE: "Config de camara" y "Geometria" deben ser IDENTICAS a main.py.

import sensor
import time
import math

# ---------------- Config de camara (copia de camaraEspejo/main.py) ----------------
CAMERA_BRIGHTNESS = -2
CAMERA_CONTRAST = -4
CAMERA_SATURATION = -6
WB_OFFSET_DB = (-1.4, 0.0, -1.0)   # main.py: (r_gain - 1.4, g_gain, b_gain - 1.0)

# ---------------- Geometria del espejo (copia de camaraEspejo/main.py) ----------------
CENTER_X = 180
CENTER_Y = 117
ROBOT_RADIUS = 10
MIRROR_RADIUS = 100
ANGLE_OFFSET = -2.4
INVERT_ANGLE = True

# ---------------- Objetivos: (nombre, distancia px, angulo deg, color de preview) ----------------
TARGETS = [
    ("BALL", 45, 0, (255, 255, 255)),
    ("YELLOW", 80, 0, (0, 255, 0)),
    ("BLUE", 80, 180, (0, 0, 255)),
]

# ---------------- Parametros del calibrador ----------------
ROI_SIZE = 8                # lado maximo del cuadro (px); los objetos se ven chicos en el espejo
AIM_MS = 5000
SAMPLES_TARGET = 120
MIN_SAMPLES = 15
CAPTURE_TIMEOUT_MS = 20000
SAMPLE_PERIOD_MS = 40
PCT_LO = 0.05
PCT_HI = 0.95
FRAME_TRIM = 0.05
MAX_ROI_STDEV = 12
REF_MAX_DELTA = 15          # antes de seguir: rechaza muestras lejos (L/A/B) de la primera (evita aprender fondo)
MARGIN_L = 4
MARGIN_A = 3
MARGIN_B = 3
TRACK = True
TRACK_AFTER = 10
TRACK_WINDOW = 60
TRACK_MIN_PIXELS = 6
PREVIEW_MS = 5000
PREVIEW_PIXELS = 10         # mismos minimos que main.py (MIN_PIXELS / MIN_AREA)
PREVIEW_AREA = 10


def attr(obj, name):
    # Compatibilidad: firmware viejo expone metodos, el nuevo atributos.
    x = getattr(obj, name)
    return x() if callable(x) else x


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


def init_camera():
    # Misma secuencia que initialize_sensor() de main.py.
    sensor.reset()
    sensor.set_pixformat(sensor.RGB565)
    sensor.set_framesize(sensor.QVGA)
    sensor.set_auto_whitebal(True)
    sensor.skip_frames(time=2000)
    r_gain, g_gain, b_gain = sensor.get_rgb_gain_db()
    sensor.set_auto_gain(False)
    sensor.set_auto_exposure(False)
    sensor.set_auto_whitebal(False, rgb_gain_db=(r_gain + WB_OFFSET_DB[0],
                                                 g_gain + WB_OFFSET_DB[1],
                                                 b_gain + WB_OFFSET_DB[2]))
    sensor.set_brightness(CAMERA_BRIGHTNESS)
    sensor.set_contrast(CAMERA_CONTRAST)
    sensor.set_saturation(CAMERA_SATURATION)
    print("Camara: rgb_gain_db =", sensor.get_rgb_gain_db(), "| gain_db =", sensor.get_gain_db(),
          "| exposure_us =", sensor.get_exposure_us())
    print("AVISO: WB/exposicion se aprenden al arrancar; los umbrales solo valen si main.py arranca con la misma luz.")


def wrap180(ang):
    while ang > 180.0:
        ang -= 360.0
    while ang < -180.0:
        ang += 360.0
    return ang


def polar(x, y):
    # Identica a polar() de main.py.
    dx = x - CENTER_X
    dy = CENTER_Y - y
    dist = math.sqrt(dx * dx + dy * dy)
    ang = math.degrees(math.atan2(dx, dy))
    if INVERT_ANGLE:
        ang = -ang
    return dist, wrap180(ang + ANGLE_OFFSET)


def to_pixel(dist, ang):
    # Inversa de polar(): (dist, angulo del robot) -> pixel.
    raw = ang - ANGLE_OFFSET
    if INVERT_ANGLE:
        raw = -raw
    rad = math.radians(raw)
    return int(round(CENTER_X + dist * math.sin(rad))), int(round(CENTER_Y - dist * math.cos(rad)))


def in_field(dist):
    return ROBOT_RADIUS < dist < MIRROR_RADIUS


def field_roi(img):
    x = max(CENTER_X - MIRROR_RADIUS, 0)
    y = max(CENTER_Y - MIRROR_RADIUS, 0)
    w = min(CENTER_X + MIRROR_RADIUS, img.width()) - x
    h = min(CENTER_Y + MIRROR_RADIUS, img.height()) - y
    return (x, y, w, h)


def grab():
    return sensor.snapshot()


def roi_at(img, cx, cy, size):
    x = clamp(cx - size // 2, 0, img.width() - size)
    y = clamp(cy - size // 2, 0, img.height() - size)
    return (x, y, size, size)


def sample(img, cx, cy, size):
    # LAB calculado por OpenMV (misma tabla que usa find_blobs).
    # Si el cuadro no es uniforme (objeto chico / borde) reintenta con la mitad.
    while True:
        roi = roi_at(img, cx, cy, size)
        st = img.get_statistics(roi=roi)
        sd = max(attr(st, "l_stdev"), attr(st, "a_stdev"), attr(st, "b_stdev"))
        if sd <= MAX_ROI_STDEV:
            break
        if size <= 4:
            return None, st
        size = max(4, size // 2)
    h = img.get_histogram(roi=roi)
    lo = h.get_percentile(PCT_LO)
    hi = h.get_percentile(PCT_HI)
    s = (attr(lo, "l_value"), attr(hi, "l_value"),
         attr(lo, "a_value"), attr(hi, "a_value"),
         attr(lo, "b_value"), attr(hi, "b_value"))
    return s, st


def compute_threshold(samples):
    n = len(samples)
    k = int(n * FRAME_TRIM)
    limits = ((MARGIN_L, 0, 100), (MARGIN_A, -128, 127), (MARGIN_B, -128, 127))
    out = []
    for ch in range(3):
        m, vmin, vmax = limits[ch]
        lo = sorted(s[2 * ch] for s in samples)[k]
        hi = sorted(s[2 * ch + 1] for s in samples)[n - 1 - k]
        out.append(clamp(lo - m, vmin, vmax))
        out.append(clamp(hi + m, vmin, vmax))
    return tuple(out)


def track(img, thr, cx, cy):
    win = roi_at(img, cx, cy, TRACK_WINDOW)
    blobs = img.find_blobs([thr], roi=win, pixels_threshold=TRACK_MIN_PIXELS,
                           area_threshold=TRACK_MIN_PIXELS, merge=True)
    best = None
    best_d2 = 0
    for b in blobs:
        bx, by = attr(b, "cx"), attr(b, "cy")
        if not in_field(polar(bx, by)[0]):
            continue  # ignora el cuerpo del robot y lo que esta fuera del espejo
        d2 = (bx - cx) ** 2 + (by - cy) ** 2
        if best is None or d2 < best_d2:
            best, best_d2 = b, d2
    if best is None:
        return None
    size = clamp(min(attr(best, "w"), attr(best, "h")) // 2, 4, ROI_SIZE)
    return attr(best, "cx"), attr(best, "cy"), size


def draw_guides(img):
    # Coordenadas en tupla: obligatorio en firmware v5, aceptado en los anteriores.
    img.draw_circle((CENTER_X, CENTER_Y, ROBOT_RADIUS), color=(255, 0, 255))
    img.draw_circle((CENTER_X, CENTER_Y, MIRROR_RADIUS), color=(255, 0, 255))
    fx, fy = to_pixel(MIRROR_RADIUS, 0)
    img.draw_line((CENTER_X, CENTER_Y, fx, fy), color=(255, 0, 255))  # frente del robot


def hud(img, line1, line2=None):
    img.draw_rectangle((0, 0, img.width(), 22 if line2 else 12), color=(0, 0, 0), fill=True)
    img.draw_string((2, 2), line1, color=(255, 255, 255))
    if line2:
        img.draw_string((2, 12), line2, color=(255, 255, 255))


def aim(name, x, y):
    t0 = time.ticks_ms()
    while True:
        img = grab()
        left = AIM_MS - time.ticks_diff(time.ticks_ms(), t0)
        if left <= 0:
            return
        roi = roi_at(img, x, y, ROI_SIZE)
        st = img.get_statistics(roi=roi)
        draw_guides(img)
        img.draw_rectangle(roi, color=(255, 255, 0), thickness=2)
        hud(img, "{}: pon el objeto en el cuadro {:.1f}s".format(name, left / 1000),
            "LAB {} {} {}".format(attr(st, "l_mean"), attr(st, "a_mean"), attr(st, "b_mean")))


def capture(name, x, y):
    samples = []
    rejected = 0
    thr = None
    ref = None
    cx, cy, size = x, y, ROI_SIZE
    t0 = last = time.ticks_ms()
    while len(samples) < SAMPLES_TARGET and time.ticks_diff(time.ticks_ms(), t0) < CAPTURE_TIMEOUT_MS:
        img = grab()
        lost = False
        if thr is not None:
            t = track(img, thr, cx, cy)
            if t is None:
                lost = True  # sin objeto no se muestrea (evita aprender el fondo)
            else:
                cx, cy, size = t
        roi = roi_at(img, cx, cy, size)
        now = time.ticks_ms()
        if not lost and time.ticks_diff(now, last) >= SAMPLE_PERIOD_MS:
            last = now
            s, st = sample(img, cx, cy, size)
            if s is not None and thr is None:
                m = (attr(st, "l_mean"), attr(st, "a_mean"), attr(st, "b_mean"))
                if ref is None:
                    ref = m
                elif max(abs(m[i] - ref[i]) for i in range(3)) > REF_MAX_DELTA:
                    s = None
            if s is None:
                rejected += 1
            else:
                samples.append(s)
                if TRACK and len(samples) >= TRACK_AFTER and len(samples) % 5 == 0:
                    thr = compute_threshold(samples)
        dist, ang = polar(cx, cy)
        draw_guides(img)
        img.draw_rectangle(roi, color=(255, 0, 0) if lost else (0, 255, 0), thickness=2)
        hud(img, "{}: {}/{} rech {}".format(name, len(samples), SAMPLES_TARGET, rejected),
            "PERDIDO: regresalo al cuadro" if lost else "d={:.0f} ang={:.0f}{}".format(
                dist, ang, " siguiendo" if thr else ""))
    return samples, rejected


def preview(results, duration_ms):
    t0 = time.ticks_ms()
    while duration_ms is None or time.ticks_diff(time.ticks_ms(), t0) < duration_ms:
        img = grab()
        roi = field_roi(img)
        counts = []
        for name, thr, color in results:
            blobs = img.find_blobs([thr], roi=roi, pixels_threshold=PREVIEW_PIXELS,
                                   area_threshold=PREVIEW_AREA, merge=True)
            n = 0
            for b in blobs:
                if not in_field(polar(attr(b, "cx"), attr(b, "cy"))[0]):
                    continue
                n += 1
                img.draw_rectangle((attr(b, "x"), attr(b, "y"), attr(b, "w"), attr(b, "h")), color=color)
            counts.append("{}:{}".format(name, n))
        draw_guides(img)
        hud(img, "PREVIEW " + " ".join(counts))


def print_result(name, thr, n, rejected):
    print("\n# {}: {} muestras, {} rechazadas".format(name, n, rejected))
    print("{}_THRESHOLDS = [\n    {},\n]".format(name, thr))


def main():
    init_camera()
    results = []
    for name, dist, ang, color in TARGETS:
        x, y = to_pixel(dist, ang)
        while True:
            aim(name, x, y)
            samples, rejected = capture(name, x, y)
            if len(samples) >= MIN_SAMPLES:
                break
            print("{}: solo {} muestras validas ({} rechazadas). Reintentando; si se repite sube MAX_ROI_STDEV o baja ROI_SIZE.".format(
                name, len(samples), rejected))
        thr = compute_threshold(samples)
        print_result(name, thr, len(samples), rejected)
        results.append((name, thr, color))
        preview([(name, thr, color)], PREVIEW_MS)
    print("\n# ===== Resumen (pegar en camaraEspejo/main.py) =====")
    for name, thr, _ in results:
        print("{}_THRESHOLDS = [\n    {},\n]".format(name, thr))
    preview(results, None)


main()

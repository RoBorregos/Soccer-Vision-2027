# Calibrador de camara + umbrales LAB - CAMARA FRONTAL (OpenMV firmware v5, API csi)
#
# Uso:
#   1. Abrir este archivo en OpenMV IDE y darle Run (NO guardarlo como main.py).
#   2. Apunta a la cancha (con lineas blancas/paredes visibles, SIN pelota ni
#      porteria amarilla en cuadro). El calibrador:
#      a) ajusta exposicion/ganancia: cancha a TARGET_L sin saturar las altas luces
#         (ventanas, sol, reflejos) -> imagen algo oscura con colores reales;
#      b) ajusta balance de blancos con los pixeles grises de la escena (WB_MODE
#         "scene") para quitar el tono amarillo; o con hoja gris ("sheet").
#      Imprime EXPOSURE_US / GAIN_DB / WB_RGB_GAIN_DB / BRIGHTNESS / CONTRAST /
#      SATURATION: pegalos en camaraFrontal/main.py, si no, los umbrales de color
#      no van a coincidir con lo que ve main.py.
#   4. Por cada objetivo de TARGETS: hay AIM_MS para poner el objeto en el cuadro
#      amarillo; luego captura. Con TRACK=True el cuadro sigue al objeto: muevelo
#      a distintas distancias/zonas de luz. Al final imprime los *_THRESHOLDS
#      listos para pegar y muestra un preview con los blobs detectados.
#
# La seccion "Config de camara" debe quedar IDENTICA a main.py (pega el bloque que imprime).

import csi
import time
import math

# ---------------- Config de camara (copia de camaraFrontal/main.py) ----------------
EXPOSURE_US = None
GAIN_CEILING = 2
GAIN_DB = 0.0
BRIGHTNESS = -3
CONTRAST = -4
SATURATION = 0              # main.py tenia -6: desaturar junta el naranja de la pelota con el fondo amarillento
WB_RGB_GAIN_DB = None
WB_CORRECTION_DB = (0.0, 0.0, 0.0)
IMG_GAMMA = 1.0
IMG_BRIGHTNESS = 0.0
FRAME_W, FRAME_H = 320, 240   # QVGA

# ---------------- Auto-calibracion de exposicion / ganancia ----------------
AUTO_EXPOSURE_CAL = True    # False = usa EXPOSURE_US/GAIN_DB de arriba tal cual (igual que main.py)
TARGET_L = 40               # brillo medio buscado en la cancha (L de LAB, 0-100); menor = mas oscuro
TARGET_L_TOL = 2
EXPO_ROI = (0, 80, 320, 160)  # zona donde se mide la cancha (parte baja); arriba suele entrar luz de ventanas
HIGHLIGHT_PCT = 0.98        # percentil de altas luces medido en TODA la imagen
HIGHLIGHT_L_MAX = 85        # ese percentil no debe pasar de aqui: luz natural/reflejos no se saturan (lavan el color)
FIELD_MIN_L = 25            # piso: la cancha nunca mas oscura que esto aunque haya mucha luz natural
MIN_EXPOSURE_US = 100
MAX_EXPOSURE_US = 15000     # limite por desenfoque de movimiento; arriba de esto se usa ganancia
MAX_GAIN_DB = 24.0          # mas ganancia = mas ruido
EXPO_CAL_ITERS = 25
SETTLE_FRAMES = 4           # frames a descartar tras cada cambio (el sensor tarda en aplicarlo)
EXPO_MAX_STEP = 2.0         # cambio maximo de luz por iteracion (x2 / /2): evita sobreoscilar
# "ae"    : usa el AUTO-exposicion del propio sensor con una meta de brillo mas baja
#           (registros AEC del OV5640) y luego la CONGELA. Recomendado.
# "manual": lazo propio escribiendo exposicion/ganancia (si el sensor no responde, lo avisa).
EXPO_MODE = "ae"
AE_REGS = (0x3A0F, 0x3A10, 0x3A1B, 0x3A1E, 0x3A11, 0x3A1F)  # OV5640: zonas estable/rapida del AEC (Y 0-255)
AE_ITERS = 6
AE_SETTLE_MS = 1500         # tiempo para que el auto del sensor converja tras cambiar la meta
AE_SCALE_MIN = 0.25
AE_SCALE_MAX = 2.0
LOCK_MAX_DL = 8             # al congelar, la cancha no debe cambiar mas que esto en L

# ---------------- Balance de blancos ----------------
# "scene": automatico con los pixeles casi grises de la escena (lineas, paredes, robot), sin hoja.
# "sheet": hoja gris/blanca frente a la camara (algoritmo de main.py).
# "boot" : el que aprende la camara al arrancar (comportamiento original de main.py).
WB_MODE = "scene"
NEUTRAL_THRESHOLD = (20, 95, -12, 15, -15, 30)  # LAB "casi gris": a estrecho (deja fuera la alfombra verde), b hasta 30 para atrapar el tinte amarillo
MIN_NEUTRAL_PIXELS = 400    # pixeles grises minimos para confiar en la medicion
WB_TARGET_A = 0
WB_TARGET_B = -2            # meta ligeramente fria: aleja el fondo de los amarillos/naranjas
WB_TOL = 1.5
WB_CAL_ITERATIONS = 40
WB_CAL_STEP_DB = 0.1        # dB por unidad de a/b
WB_MAX_STEP_DB = 1.0        # cambio maximo por iteracion (estabilidad)
WB_MAX_DELTA_DB = 9.0       # tope de correccion respecto al WB inicial (evita que se dispare)

# ---------------- Objetivos: (nombre, x, y, color de preview) ----------------
# (x, y) = posicion inicial del cuadro de muestreo en la imagen 320x240 (ya con hmirror).
TARGETS = [
	("BALL", 160, 160, (255, 255, 255)),
	("YELLOW", 160, 110, (0, 255, 0)),
	("BLUE", 160, 110, (0, 0, 255)),
]

# ---------------- Parametros del calibrador de color ----------------
ROI_SIZE = 12               # lado maximo del cuadro de muestreo (px)
AIM_MS = 5000               # tiempo para apuntar antes de capturar
SAMPLES_TARGET = 120        # muestras aceptadas para terminar
MIN_SAMPLES = 15            # minimo para dar un umbral valido
CAPTURE_TIMEOUT_MS = 20000  # tiempo maximo de captura por objetivo
SAMPLE_PERIOD_MS = 40       # separacion minima entre muestras
PCT_LO = 0.05               # percentiles por frame (descartan pixeles sueltos)
PCT_HI = 0.95
FRAME_TRIM = 0.05           # fraccion de frames extremos descartados al final
MAX_ROI_STDEV = 12          # si el cuadro no es uniforme (borde, reflejo) se rechaza
REF_MAX_DELTA = 15          # antes de seguir: rechaza muestras lejos (L/A/B) de la primera (evita aprender fondo)
MARGIN_L = 4                # margen agregado al umbral final
MARGIN_A = 3
MARGIN_B = 3
TRACK = True                # el cuadro sigue al objeto usando el umbral provisional
TRACK_AFTER = 10            # muestras antes de empezar a seguir
TRACK_WINDOW = 80           # ventana de busqueda alrededor del cuadro (px)
TRACK_MIN_PIXELS = 8
PREVIEW_MS = 5000           # preview tras cada objetivo
PREVIEW_PIXELS = 15         # mismos minimos que main.py (MIN_PIXELS / MIN_FAR_AREA)
PREVIEW_AREA = 20


def attr(obj, name):
	# Compatibilidad: firmware v5 expone atributos, el viejo metodos.
	x = getattr(obj, name)
	return x() if callable(x) else x


def clamp(v, lo, hi):
	return lo if v < lo else hi if v > hi else v


# Valores ORDENADOS a la camara. El control y lo que se imprime para main.py usan estos,
# no la lectura del sensor: en algunos sensores exposure_us()/gain_db() regresan otra
# escala que la del setter y el lazo se quedaba sobreexpuesto.
CMD = {"exp": 0, "gain": 0.0, "rgb": (0.0, 0.0, 0.0)}
AE_AUTO = {"regs": None}    # si el sensor no respeta lo manual: metas AEC para dejar el auto encendido


def set_exposure(cam, exposure_us, gain_db):
	CMD["exp"], CMD["gain"] = exposure_us, gain_db
	cam.auto_exposure(False, exposure_us=exposure_us)
	cam.auto_gain(False, gain_db=gain_db)


def set_wb(cam, gains):
	CMD["rgb"] = tuple(gains)
	cam.auto_whitebal(False, rgb_gain_db=CMD["rgb"])


def init_camera():
	# Misma secuencia que initialize_open() de main.py; el WB se calibra aparte (WB_MODE).
	cam = csi.CSI()
	cam.reset()
	cam.pixformat(csi.RGB565)
	cam.framesize(csi.QVGA)
	cam.snapshot(time=3000)  # auto exposicion/ganancia/WB se asientan
	auto_exp, auto_gain = cam.exposure_us(), cam.gain_db()
	print("Auto al arrancar: exposure_us = {} | gain_db = {:.2f}".format(auto_exp, auto_gain))
	exposure_us = auto_exp if EXPOSURE_US is None else EXPOSURE_US
	# Con AUTO_EXPOSURE_CAL se parte de la ganancia que eligio el auto en vez de forzar GAIN_DB.
	gain_db = auto_gain if AUTO_EXPOSURE_CAL else GAIN_DB
	CMD["gain"] = gain_db
	cam.auto_gain(False, gain_db=gain_db)
	cam.gainceiling(GAIN_CEILING)
	if WB_RGB_GAIN_DB is None:
		learned = cam.rgb_gain_db()
		gains = tuple(learned[i] + WB_CORRECTION_DB[i] for i in range(3))
	else:
		gains = WB_RGB_GAIN_DB
	set_wb(cam, gains)
	CMD["exp"] = exposure_us
	cam.auto_exposure(False, exposure_us=exposure_us)
	# OV5640: brillo -4..4, contraste -3..3, saturacion -3..3. Fuera de rango el driver
	# lo IGNORA y regresa False (asi pasaba con CONTRAST=-4 y SATURATION=-6 de main.py).
	for nombre, fn, v in (("BRIGHTNESS", cam.brightness, BRIGHTNESS), ("CONTRAST", cam.contrast, CONTRAST),
						  ("SATURATION", cam.saturation, SATURATION)):
		if fn(v) is False:
			print("AVISO: {} = {} fuera de rango para este sensor; se ignora (queda el valor por defecto).".format(nombre, v))
	cam.hmirror(True)
	cam.transpose(False)
	return cam, CMD["rgb"]


def grab(cam):
	img = cam.snapshot()
	img.gamma(gamma=IMG_GAMMA, brightness=IMG_BRIGHTNESS)
	return img


def settle(cam):
	cam.snapshot(frames=SETTLE_FRAMES)


def hud(img, line1, line2=None):
	# Firmware v5: las coordenadas de draw_* van en una sola tupla.
	img.draw_rectangle((0, 0, img.width(), 22 if line2 else 12), color=(0, 0, 0), fill=True)
	img.draw_string((2, 2), line1, color=(255, 255, 255))
	if line2:
		img.draw_string((2, 12), line2, color=(255, 255, 255))


def roi_at(cx, cy, size):
	x = clamp(cx - size // 2, 0, FRAME_W - size)
	y = clamp(cy - size // 2, 0, FRAME_H - size)
	return (x, y, size, size)


def countdown(cam, line1, ms, roi=None):
	t0 = time.ticks_ms()
	while True:
		left = ms - time.ticks_diff(time.ticks_ms(), t0)
		if left <= 0:
			return
		img = grab(cam)
		st = img.get_statistics(roi=roi) if roi else img.get_statistics()
		if roi:
			img.draw_rectangle(roi, color=(255, 255, 0), thickness=2)
		hud(img, "{} {:.1f}s".format(line1, left / 1000),
			"LAB {} {} {}".format(attr(st, "l_mean"), attr(st, "a_mean"), attr(st, "b_mean")))


# ---------------- Exposicion / ganancia ----------------
def l_to_y(l):
	# L de LAB -> luminancia relativa (lineal con la luz que llega al sensor).
	return ((max(l, 0) + 16) / 116) ** 3


def y_to_l(y):
	return 116 * min(y, 1.0) ** (1 / 3) - 16


def measure(cam):
	img = grab(cam)
	l = attr(img.get_statistics(roi=EXPO_ROI), "l_mean")
	hi = attr(img.get_histogram().get_percentile(HIGHLIGHT_PCT), "l_value")
	return img, l, hi


def light_factor(l, hi):
	# Factor de luz deseado: cancha a TARGET_L, altas luces <= HIGHLIGHT_L_MAX, cancha >= FIELD_MIN_L.
	y_l = l_to_y(l)
	f = min(l_to_y(TARGET_L) / y_l, l_to_y(HIGHLIGHT_L_MAX) / l_to_y(hi))
	return max(f, l_to_y(FIELD_MIN_L) / y_l)


def calibrate_exposure_ae(cam):
	# El auto-exposicion del sensor hace el trabajo; solo se le baja/sube la meta
	# (registros AEC) hasta que la cancha quede en TARGET_L sin saturar altas luces.
	# Luego se congela con los valores que eligio (lectura/escritura exacta en OV5640).
	try:
		base = [cam.__read_reg(r) for r in AE_REGS]
	except Exception as e:
		print("AE: no puedo leer registros del sensor ({}); uso el lazo manual.".format(e))
		return calibrate_exposure(cam)
	if not all(isinstance(v, int) and v > 0 for v in base):
		print("AE: no pude leer los registros AEC ({}); uso EXPO_MODE manual.".format(base))
		return calibrate_exposure(cam)
	print("AE: metas originales del sensor {}".format([hex(v) for v in base]))
	cam.auto_exposure(True)
	cam.auto_gain(True)
	scale = 1.0
	l = hi = 0
	for i in range(AE_ITERS):
		for r, v in zip(AE_REGS, base):
			cam.__write_reg(r, clamp(int(v * scale), 1, 255))
		t0 = time.ticks_ms()
		while time.ticks_diff(time.ticks_ms(), t0) < AE_SETTLE_MS:
			img, l, hi = measure(cam)
			hud(img, "AE {}/{}: meta x{:.2f} cancha L={} altas={}".format(i + 1, AE_ITERS, scale, l, hi),
				"exp={}us gain={:.1f}dB (auto)".format(cam.exposure_us(), cam.gain_db()))
		f = light_factor(l, hi)
		print("AE: meta x{:.2f} -> cancha L={} altas={} | auto eligio exp={} gain={:.2f}".format(
			scale, l, hi, cam.exposure_us(), cam.gain_db()))
		if abs(y_to_l(l_to_y(l) * f) - l) <= TARGET_L_TOL + 1:
			break
		new = clamp(scale * f, AE_SCALE_MIN, AE_SCALE_MAX)
		if new == scale:
			print("AE: meta en su limite (x{:.2f}).".format(scale))
			break
		scale = new
	# Congelar. Si el auto eligio exposicion larga (desenfoque), se reparte la misma luz:
	# exposicion <= MAX_EXPOSURE_US y el resto en ganancia.
	exp, gain = cam.exposure_us(), cam.gain_db()
	if exp > MAX_EXPOSURE_US:
		gain = min(gain + 20 * math.log10(exp / MAX_EXPOSURE_US), MAX_GAIN_DB)
		print("AE: el auto eligio exp={}us; congelo en {}us y compenso con ganancia {:.2f}dB.".format(exp, MAX_EXPOSURE_US, gain))
		exp = MAX_EXPOSURE_US
	set_exposure(cam, exp, round(gain, 2))
	settle(cam)
	img, l2, hi2 = measure(cam)
	print("AE congelado: exp={} gain={:.2f} | cancha L antes={} despues={} | altas {} -> {}".format(
		exp, gain, l, l2, hi, hi2))
	if abs(l2 - l) <= LOCK_MAX_DL:
		return True
	print("AVISO: al congelar cambio el brillo (L {} -> {}). Corrigiendo con el lazo manual...".format(l, l2))
	if calibrate_exposure(cam):
		return True
	# El sensor no respeta exposicion/ganancia manual: se deja el auto con la meta baja.
	regs = [clamp(int(v * scale), 1, 255) for v in base]
	for r, v in zip(AE_REGS, regs):
		cam.__write_reg(r, v)
	cam.auto_exposure(True)
	cam.auto_gain(True)
	AE_AUTO["regs"] = regs
	print("AVISO: el sensor no respeta exposicion manual; se queda el AUTO del sensor con meta x{:.2f}.".format(scale))
	return False


def calibrate_exposure(cam):
	# Lazo cerrado sobre la luz total E = exposicion * 10^(ganancia/20), usando los
	# valores ORDENADOS (CMD) y midiendo la imagen:
	#   - meta: la cancha (EXPO_ROI) a TARGET_L
	#   - tope: altas luces de toda la imagen <= HIGHLIGHT_L_MAX (no lavar colores con luz natural)
	#   - piso: la cancha >= FIELD_MIN_L
	# Primero exposicion (menos ruido) hasta MAX_EXPOSURE_US; el resto con ganancia.
	# Al bajar, la ganancia baja primero. OK solo con 2 mediciones seguidas en tolerancia.
	exp, gain = CMD["exp"], CMD["gain"]
	ok = 0
	no_resp = 0
	prev = None  # (L medida, factor pedido) del paso anterior
	for i in range(EXPO_CAL_ITERS):
		img, l, hi = measure(cam)
		f = clamp(light_factor(l, hi), 1 / EXPO_MAX_STEP, EXPO_MAX_STEP)
		l_pred = y_to_l(l_to_y(l) * f)
		# Si se pide >=15% de cambio de luz y la imagen no se mueve 4 veces seguidas, el sensor no responde.
		if prev is not None and abs(prev[1] - 1) >= 0.15 and abs(l - prev[0]) < 1:
			no_resp += 1
		else:
			no_resp = 0
		if no_resp >= 4:
			print("AVISO: la imagen NO cambia con la exposicion/ganancia manual (cancha L={} fija; sensor reporta exp={})."
				  " Manda este log completo.".format(l, cam.exposure_us()))
			return False
		hud(img, "Exposicion {}/{}: cancha L={} altas={}".format(i + 1, EXPO_CAL_ITERS, l, hi),
			"exp={}us gain={:.1f}dB".format(exp, gain))
		if abs(l_pred - l) <= TARGET_L_TOL:
			ok += 1
			if ok >= 2:
				print("Exposicion OK: cancha L={} | altas luces p{:.0f}={}{}".format(
					l, HIGHLIGHT_PCT * 100, hi, " (limitada por luz natural/reflejos)" if l < TARGET_L - TARGET_L_TOL else ""))
				return True
			settle(cam)
			continue
		ok = 0
		e_new = exp * (10 ** (gain / 20)) * f
		exp_req = int(clamp(e_new, MIN_EXPOSURE_US, MAX_EXPOSURE_US))
		gain_req = round(clamp(20 * math.log10(e_new / exp_req), 0.0, MAX_GAIN_DB), 2)
		if exp_req == exp and abs(gain_req - gain) < 0.05:
			print("Exposicion: limite alcanzado (exp={} gain={:.1f}); cancha L={} altas={}. Ajusta MIN/MAX_EXPOSURE_US o MAX_GAIN_DB.".format(
				exp, gain, l, hi))
			return False
		set_exposure(cam, exp_req, gain_req)
		prev = (l, (exp_req * 10 ** (gain_req / 20)) / (exp * 10 ** (gain / 20)))
		exp, gain = exp_req, gain_req
		settle(cam)
		print("Exposicion: cancha L={} altas={} -> ordeno exp={} gain={:.2f} | sensor reporta exp={} gain={:.2f}".format(
			l, hi, exp, gain, cam.exposure_us(), cam.gain_db()))
	print("Exposicion: no convergio en {} iteraciones; revisa TARGET_L o la luz.".format(EXPO_CAL_ITERS))
	return False


# ---------------- Balance de blancos ----------------
def wb_step(gains, start, a, b, only_reduce_red):
	# a>0 = rojizo -> menos rojo; b>0 = amarillo -> mas azul. Paso y desvio total acotados.
	r_db, g_db, b_db = gains
	r0, b0 = start[0], start[2]
	if a > 0 or not only_reduce_red:
		r_db -= clamp(WB_CAL_STEP_DB * a, -WB_MAX_STEP_DB, WB_MAX_STEP_DB)
	b_db += clamp(WB_CAL_STEP_DB * b, -WB_MAX_STEP_DB, WB_MAX_STEP_DB)
	r_db = clamp(r_db, r0 - WB_MAX_DELTA_DB, r0 + WB_MAX_DELTA_DB)
	b_db = clamp(b_db, b0 - WB_MAX_DELTA_DB, b0 + WB_MAX_DELTA_DB)
	return r_db, g_db, b_db


def calibrate_wb_scene(cam, gains):
	# Gris de la escena: solo pixeles casi neutros (lineas, paredes, robot). La pelota,
	# la alfombra verde y las porterias quedan fuera de NEUTRAL_THRESHOLD.
	# Solo QUITA rojo (nunca lo agrega): la alfombra verde jalaria la imagen a calido.
	start = gains
	a = b = None
	for i in range(WB_CAL_ITERATIONS):
		img = grab(cam)
		blobs = img.find_blobs([NEUTRAL_THRESHOLD], pixels_threshold=50, area_threshold=50, merge=True)
		n = sum(attr(b, "pixels") for b in blobs)
		if n < MIN_NEUTRAL_PIXELS:
			print("WB escena: solo {} pixeles grises; apunta a lineas/paredes o usa WB_MODE = \"sheet\".".format(n))
			break
		st = img.get_statistics(thresholds=[NEUTRAL_THRESHOLD])
		a = attr(st, "a_mean") - WB_TARGET_A
		b = attr(st, "b_mean") - WB_TARGET_B
		hud(img, "WB escena {}/{}: gris a={} b={} ({} px)".format(
			i + 1, WB_CAL_ITERATIONS, attr(st, "a_mean"), attr(st, "b_mean"), n),
			"rgb_db=({:.2f}, {:.2f}, {:.2f})".format(*gains))
		if abs(b) <= WB_TOL and a <= WB_TOL:
			print("WB escena OK: gris a={} b={}".format(attr(st, "a_mean"), attr(st, "b_mean")))
			break
		new = wb_step(gains, start, a, b, True)
		if new == gains:
			print("WB escena: tope WB_MAX_DELTA_DB alcanzado; queda gris a={} b={}.".format(attr(st, "a_mean"), attr(st, "b_mean")))
			break
		gains = new
		set_wb(cam, gains)
		settle(cam)
	else:
		print("WB escena: no convergio en {} iteraciones; queda a={} b={} respecto a la meta (sube WB_MAX_DELTA_DB si toco el tope).".format(
			WB_CAL_ITERATIONS, a, b))
	return gains


def calibrate_wb_sheet(cam, gains):
	# Igual que calibrate_white_balance de main.py, con pasos acotados y meta WB_TARGET_*.
	start = gains
	roi = (FRAME_W // 4, FRAME_H // 4, FRAME_W // 2, FRAME_H // 2)
	countdown(cam, "WB: pon hoja gris/blanca en el cuadro", AIM_MS, roi)
	for _ in range(WB_CAL_ITERATIONS):
		img = grab(cam)
		st = img.get_statistics(roi=roi)
		a, b, l = attr(st, "a_mean"), attr(st, "b_mean"), attr(st, "l_mean")
		hud(img, "WB hoja: a={} b={} L={}".format(a, b, l), "rgb_db=({:.2f}, {:.2f}, {:.2f})".format(*gains))
		if l > 95:
			print("WB hoja: saturada (L={}), usa hoja gris o menos luz".format(l))
		n = NEUTRAL_THRESHOLD
		if attr(st, "l_stdev") > MAX_ROI_STDEV or not (n[0] <= l <= n[1] and n[2] <= a <= n[3] and n[4] <= b <= n[5]):
			print("WB hoja: no veo una hoja gris uniforme en el cuadro (L={} a={} b={}); WB sin cambios.".format(l, a, b))
			break
		a -= WB_TARGET_A
		b -= WB_TARGET_B
		if abs(a) <= WB_TOL and abs(b) <= WB_TOL:
			break
		new = wb_step(gains, start, a, b, False)
		if new == gains:
			print("WB hoja: tope WB_MAX_DELTA_DB alcanzado; queda a={} b={}.".format(a + WB_TARGET_A, b + WB_TARGET_B))
			break
		gains = new
		set_wb(cam, gains)
		settle(cam)
	print("WB hoja listo: ({:.2f}, {:.2f}, {:.2f})".format(*gains))
	countdown(cam, "WB listo: QUITA la hoja", AIM_MS)
	return gains


def print_camera_config(cam):
	print("\n# ===== Ajustes de camara: pegar en camaraFrontal/main.py (y en este calibrador) =====")
	if AE_AUTO["regs"] is None:
		print("EXPOSURE_US = {}".format(CMD["exp"]))
		print("GAIN_DB = {:.2f}".format(CMD["gain"]))
	else:
		print("# !! Tu sensor NO respeta exposicion/ganancia manual: en main.py NO fijes EXPOSURE_US/GAIN_DB.")
		print("# !! Deja cam.auto_exposure(True) y cam.auto_gain(True) y despues del setup agrega:")
		print("AE_TARGET_REGS = ({})".format(", ".join("(0x{:04X}, {})".format(r, v) for r, v in zip(AE_REGS, AE_AUTO["regs"]))))
		print("# for r, v in AE_TARGET_REGS:")
		print("#     cam.__write_reg(r, v)")
	print("WB_RGB_GAIN_DB = ({:.2f}, {:.2f}, {:.2f})".format(*CMD["rgb"]))
	print("BRIGHTNESS = {}\nCONTRAST = {}\nSATURATION = {}".format(BRIGHTNESS, CONTRAST, SATURATION))
	print("# (diagnostico, NO pegar) sensor reporta: exposure_us={} gain_db={:.2f} rgb_gain_db={}".format(
		cam.exposure_us(), cam.gain_db(), cam.rgb_gain_db()))


# ---------------- Umbrales de color ----------------
def sample(img, cx, cy, size):
	# LAB calculado por OpenMV (misma tabla que usa find_blobs).
	# Si el cuadro no es uniforme (objeto chico / borde) reintenta con la mitad.
	while True:
		roi = roi_at(cx, cy, size)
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
	win = roi_at(cx, cy, TRACK_WINDOW)
	blobs = img.find_blobs([thr], roi=win, pixels_threshold=TRACK_MIN_PIXELS,
						   area_threshold=TRACK_MIN_PIXELS, merge=True)
	if not blobs:
		return None
	b = min(blobs, key=lambda b: (attr(b, "cx") - cx) ** 2 + (attr(b, "cy") - cy) ** 2)
	size = clamp(min(attr(b, "w"), attr(b, "h")) // 2, 4, ROI_SIZE)
	return attr(b, "cx"), attr(b, "cy"), size


def capture(cam, name, x, y):
	samples = []
	rejected = 0
	thr = None
	ref = None
	cx, cy, size = x, y, ROI_SIZE
	t0 = last = time.ticks_ms()
	while len(samples) < SAMPLES_TARGET and time.ticks_diff(time.ticks_ms(), t0) < CAPTURE_TIMEOUT_MS:
		img = grab(cam)
		lost = False
		if thr is not None:
			t = track(img, thr, cx, cy)
			if t is None:
				lost = True  # sin objeto no se muestrea (evita aprender el fondo)
			else:
				cx, cy, size = t
		roi = roi_at(cx, cy, size)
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
		color = (255, 0, 0) if lost else (0, 255, 0)
		img.draw_rectangle(roi, color=color, thickness=2)
		hud(img, "{}: capturando {}/{} rech {}".format(name, len(samples), SAMPLES_TARGET, rejected),
			"PERDIDO: regresalo al cuadro" if lost else ("siguiendo" if thr else "manten el objeto quieto"))
	return samples, rejected


def preview(cam, results, duration_ms):
	t0 = time.ticks_ms()
	while duration_ms is None or time.ticks_diff(time.ticks_ms(), t0) < duration_ms:
		img = grab(cam)
		counts = []
		for name, thr, color in results:
			blobs = img.find_blobs([thr], pixels_threshold=PREVIEW_PIXELS,
								   area_threshold=PREVIEW_AREA, merge=True)
			counts.append("{}:{}".format(name, len(blobs)))
			for b in blobs:
				img.draw_rectangle((attr(b, "x"), attr(b, "y"), attr(b, "w"), attr(b, "h")), color=color)
		hud(img, "PREVIEW " + " ".join(counts))


def print_result(name, thr, n, rejected):
	print("\n# {}: {} muestras, {} rechazadas".format(name, n, rejected))
	print("{}_THRESHOLDS = [\n\t{},\n]".format(name, thr))


def main():
	cam, gains = init_camera()
	if AUTO_EXPOSURE_CAL or WB_MODE == "scene":
		countdown(cam, "Apunta a la cancha (sin pelota/porteria)", AIM_MS)
	if AUTO_EXPOSURE_CAL:
		if EXPO_MODE == "ae":
			calibrate_exposure_ae(cam)
		else:
			calibrate_exposure(cam)
	if WB_MODE == "scene":
		gains = calibrate_wb_scene(cam, gains)
	elif WB_MODE == "sheet":
		gains = calibrate_wb_sheet(cam, gains)
	if AUTO_EXPOSURE_CAL and EXPO_MODE != "ae" and WB_MODE != "boot":
		calibrate_exposure(cam)  # el WB cambia un poco el brillo: reajuste fino
	print_camera_config(cam)
	results = []
	for name, x, y, color in TARGETS:
		while True:
			countdown(cam, "{}: pon el objeto en el cuadro".format(name), AIM_MS,
					  roi_at(x, y, ROI_SIZE))
			samples, rejected = capture(cam, name, x, y)
			if len(samples) >= MIN_SAMPLES:
				break
			print("{}: solo {} muestras validas ({} rechazadas). Reintentando; si se repite sube MAX_ROI_STDEV o baja ROI_SIZE.".format(
				name, len(samples), rejected))
		thr = compute_threshold(samples)
		print_result(name, thr, len(samples), rejected)
		results.append((name, thr, color))
		preview(cam, [(name, thr, color)], PREVIEW_MS)
	print_camera_config(cam)
	print("\n# ===== Umbrales (pegar en camaraFrontal/main.py) =====")
	for name, thr, _ in results:
		print("{}_THRESHOLDS = [\n\t{},\n]".format(name, thr))
	preview(cam, results, None)


main()

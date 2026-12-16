"""Detección del brazo en vídeo. La usa capturar.py.

Dos métodos, que se pueden aplicar al mismo vídeo limpio:
  - pose:        MediaPipe localiza las articulaciones. No necesita preparar nada.
  - marcadores:  sigue tres pegatinas de color (hombro, codo y muñeca) señaladas con un clic.

Aquí solo se trabaja en píxeles. La conversión a metros y los ángulos están en procesar.py.
"""

from __future__ import annotations

import contextlib
import csv
import hashlib
import os
import urllib.request
from pathlib import Path

import cv2
import imageio_ffmpeg
import mediapipe as mp
import numpy as np
from mediapipe.tasks.python import BaseOptions, vision

DIR_CAPTURA = Path(__file__).resolve().parent
DIR_MODELOS = DIR_CAPTURA / "modelos"

URL_MODELO = (
    "https://storage.googleapis.com/mediapipe-models/pose_landmarker/"
    "pose_landmarker_{n}/float16/1/pose_landmarker_{n}.task"
)
# lite: vista previa en directo. heavy: detección definitiva sobre el vídeo grabado.
SHA256_MODELO = {
    "lite": "59929e1d1ee95287735ddd833b19cf4ac46d29bc7afddbbf6753c459690d574a",
    "heavy": "64437af838a65d18e5ba7a0d39b465540069bc8aae8308de3e318aad31fcbc7b",
}

# Índices de MediaPipe Pose para cada brazo
PUNTOS = {
    "derecho": {"hombro": 12, "codo": 14, "muneca": 16, "menique": 18, "indice": 20, "cadera": 24},
    "izquierdo": {"hombro": 11, "codo": 13, "muneca": 15, "menique": 17, "indice": 19, "cadera": 23},
}
NOMBRES = list(PUNTOS["derecho"])
CAMPOS_CRUDO = ["frame", "tiempo_s"] + [f"{n}_{c}" for n in NOMBRES for c in ("x_px", "y_px", "vis")]

# Colores BGR de los dibujos
ROJO, AZUL, AMARILLO, BLANCO = (0, 0, 255), (255, 170, 0), (0, 215, 255), (255, 255, 255)


def ruta_modelo(nombre: str) -> Path:
    """Devuelve la ruta del modelo y lo descarga de Google la primera vez."""
    ruta = DIR_MODELOS / f"pose_landmarker_{nombre}.task"
    if not ruta.exists():
        print(f"[*] Descargando modelo '{nombre}' (solo la primera vez)...")
        DIR_MODELOS.mkdir(exist_ok=True)
        with urllib.request.urlopen(URL_MODELO.format(n=nombre), timeout=120) as r:
            datos = r.read()
        if hashlib.sha256(datos).hexdigest() != SHA256_MODELO[nombre]:
            raise RuntimeError(f"El modelo '{nombre}' descargado no coincide con el esperado. Reinténtalo.")
        ruta.write_bytes(datos)
    return ruta


@contextlib.contextmanager
def _sin_mensajes_internos():
    """Oculta los avisos internos de MediaPipe. Los errores reales llegan como excepciones."""
    copia, nulo = os.dup(2), os.open(os.devnull, os.O_WRONLY)
    os.dup2(nulo, 2)
    try:
        yield
    finally:
        os.dup2(copia, 2)
        os.close(copia)
        os.close(nulo)


class DetectorPose:
    """Detecta los puntos de un brazo con MediaPipe en fotogramas consecutivos."""

    def __init__(self, brazo: str, modelo: str):
        self.indices = PUNTOS[brazo]
        self._ultimo_ms = -1
        opciones = vision.PoseLandmarkerOptions(
            # Se pasa el contenido y no la ruta: MediaPipe falla con tildes o eñes en Windows.
            base_options=BaseOptions(model_asset_buffer=ruta_modelo(modelo).read_bytes()),
            running_mode=vision.RunningMode.VIDEO,
            num_poses=1,
            min_pose_detection_confidence=0.6,
            min_tracking_confidence=0.6,
        )
        with _sin_mensajes_internos():
            self._detector = vision.PoseLandmarker.create_from_options(opciones)
        self.descripcion = f"MediaPipe {mp.__version__}, Pose Landmarker {modelo} (float16, v1)"

    def detectar(self, frame_bgr: np.ndarray, t_s: float) -> dict[str, tuple[float, float, float]] | None:
        """Devuelve {punto: (x_px, y_px, visibilidad)} o None si no hay persona."""
        ms = max(int(round(t_s * 1000)), self._ultimo_ms + 1)  # MediaPipe exige tiempos crecientes
        self._ultimo_ms = ms
        rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)
        res = self._detector.detect_for_video(mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb), ms)
        if not res.pose_landmarks:
            return None
        alto, ancho = frame_bgr.shape[:2]
        lm = res.pose_landmarks[0]
        return {n: (lm[i].x * ancho, lm[i].y * alto, float(lm[i].visibility or 0.0)) for n, i in self.indices.items()}

    def __enter__(self):
        return self

    def __exit__(self, *_):
        with _sin_mensajes_internos():
            self._detector.close()


class DetectorMarcadores:
    """Sigue tres marcadores de color a partir de su posición en el primer fotograma."""

    TOL_COLOR = 22.0   # distancia máxima de color en el plano a-b de CIELAB
    TOL_LUZ = 70.0     # diferencia máxima de luminosidad

    def __init__(self, primer_frame: np.ndarray, centros: dict[str, tuple[int, int]]):
        self.descripcion = "Marcadores de color con seguimiento en CIELAB"
        self.radio = max(30.0, 0.07 * primer_frame.shape[0])  # radio de búsqueda [px]
        lab = cv2.cvtColor(primer_frame, cv2.COLOR_BGR2LAB).astype(np.float32)
        self._estado = {}
        for n, (x, y) in centros.items():
            zona = lab[max(y - 3, 0):y + 4, max(x - 3, 0):x + 4].reshape(-1, 3)
            color = np.median(zona, axis=0)
            mascara = self._mascara(lab, color)
            _, etiquetas, stats, _ = cv2.connectedComponentsWithStats(mascara)
            area = float(stats[etiquetas[y, x], cv2.CC_STAT_AREA]) if etiquetas[y, x] else 100.0
            if mascara.sum() > 3 * area or area > 0.02 * mascara.size:
                print(f"[!] El color del marcador de {n} se repite en la escena: puede perderse. "
                      "Usa otro color que no haya en la ropa ni en el fondo.")
            self._estado[n] = {"color": color, "area": area, "pos": np.array([x, y], float),
                               "vel": np.zeros(2), "perdidos": 0}

    def _mascara(self, lab: np.ndarray, color: np.ndarray) -> np.ndarray:
        dif = lab - color
        m = (np.hypot(dif[..., 1], dif[..., 2]) < self.TOL_COLOR) & (np.abs(dif[..., 0]) < self.TOL_LUZ)
        return cv2.morphologyEx(m.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    def detectar(self, frame_bgr: np.ndarray, t_s: float) -> dict[str, tuple[float, float, float]] | None:
        alto, ancho = frame_bgr.shape[:2]
        salida = {}
        for n, e in self._estado.items():
            # Se busca alrededor de la posición prevista; si se pierde, la zona crece hasta toda la imagen.
            previsto = e["pos"] + (e["vel"] if e["perdidos"] == 0 else 0)
            r = self.radio * 2.0 ** min(e["perdidos"], 6)
            x0, x1 = int(max(previsto[0] - r, 0)), int(min(previsto[0] + r + 1, ancho))
            y0, y1 = int(max(previsto[1] - r, 0)), int(min(previsto[1] + r + 1, alto))
            hallado = None
            if x1 - x0 > 4 and y1 - y0 > 4:
                lab = cv2.cvtColor(frame_bgr[y0:y1, x0:x1], cv2.COLOR_BGR2LAB).astype(np.float32)
                num, _, stats, centros = cv2.connectedComponentsWithStats(self._mascara(lab, e["color"]))
                # El tamaño descarta ruido, ropa y objetos parecidos. Durante el seguimiento se admiten manchas
                # pequeñas, porque la pegatina se ve borrosa al moverse rápido; para recuperarla se exige más.
                minimo = 0.02 if e["perdidos"] == 0 else 0.15
                candidatos = [i for i in range(1, num) if stats[i, cv2.CC_STAT_AREA] >= 12
                              and minimo < stats[i, cv2.CC_STAT_AREA] / e["area"] < 4.0]
                if candidatos:
                    # La mancha más cercana a la posición prevista y de tamaño más parecido al del marcador
                    def nota(i):
                        d = np.hypot(centros[i][0] + x0 - previsto[0], centros[i][1] + y0 - previsto[1])
                        return -((d / r) ** 2) - 0.3 * np.log(stats[i, cv2.CC_STAT_AREA] / e["area"]) ** 2
                    hallado = centros[max(candidatos, key=nota)] + (x0, y0)
            if hallado is None:
                e["perdidos"] += 1
                continue
            e["vel"] = hallado - e["pos"] if e["perdidos"] == 0 else np.zeros(2)
            e["pos"], e["perdidos"] = hallado, 0
            salida[n] = (float(hallado[0]), float(hallado[1]), 1.0)
        return salida or None

    def __enter__(self):
        return self

    def __exit__(self, *_):
        pass


def elegir_marcadores(frame: np.ndarray) -> dict[str, tuple[int, int]]:
    """Pide un clic sobre cada marcador en el primer fotograma."""
    nombres, centros = ["hombro", "codo", "muneca"], {}
    ventana = "Clic en HOMBRO, CODO y MUNECA   [R] repetir  [Enter] aceptar"

    def clic(evento, x, y, *_):
        if evento == cv2.EVENT_LBUTTONDOWN and len(centros) < 3:
            centros[nombres[len(centros)]] = (x, y)

    cv2.namedWindow(ventana)
    cv2.setMouseCallback(ventana, clic)
    try:
        while True:
            img = frame.copy()
            texto = f"Clic en: {nombres[len(centros)]}" if len(centros) < 3 else "[Enter] aceptar   [R] repetir"
            cv2.putText(img, texto, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
            cv2.putText(img, texto, (12, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.9, BLANCO, 2, cv2.LINE_AA)
            for n, c in centros.items():
                cv2.drawMarker(img, c, BLANCO, cv2.MARKER_CROSS, 26, 2)
                cv2.putText(img, n, (c[0] + 16, c[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.7, BLANCO, 2, cv2.LINE_AA)
            cv2.imshow(ventana, img)
            tecla = cv2.waitKey(20) & 0xFF
            if tecla in (ord("r"), ord("R")):
                centros.clear()
            elif tecla in (13, 10) and len(centros) == 3:
                return dict(centros)
            if tecla == 27 or cv2.getWindowProperty(ventana, cv2.WND_PROP_VISIBLE) < 1:
                raise SystemExit("[*] Marcado cancelado. El vídeo limpio está guardado; impórtalo con --video.")
    finally:
        cv2.destroyAllWindows()


class EscritorVideo:
    """Escribe un MP4 en H.264, que se abre en PowerPoint y en el navegador."""

    def __init__(self, ruta: Path, ancho: int, alto: int, fps: float, rapido: bool = False):
        self._tam = (ancho - ancho % 2, alto - alto % 2)  # H.264 exige dimensiones pares
        self._gen = imageio_ffmpeg.write_frames(
            str(ruta), self._tam, pix_fmt_in="bgr24", fps=fps, codec="libx264", macro_block_size=1,
            output_params=["-preset", "ultrafast" if rapido else "medium", "-crf", "17" if rapido else "20"],
        )
        self._gen.send(None)

    def escribir(self, frame_bgr: np.ndarray) -> None:
        w, h = self._tam
        self._gen.send(np.ascontiguousarray(frame_bgr[:h, :w]))

    def cerrar(self) -> None:
        self._gen.close()


def dibujar_brazo(frame: np.ndarray, puntos: dict | None, estela: list[tuple[int, int]] | None = None) -> np.ndarray:
    """Devuelve una copia del fotograma con el brazo y la estela de la muñeca dibujados."""
    img = frame.copy()
    e = max(img.shape[0] / 720.0, 0.5)  # escala de los dibujos según la resolución
    if estela and len(estela) > 1:
        cv2.polylines(img, [np.array(estela, np.int32)], False, (0, 255, 255), max(1, round(2 * e)), cv2.LINE_AA)
    if not puntos:
        return img
    p = {n: (int(round(v[0])), int(round(v[1]))) for n, v in puntos.items()}
    if "hombro" in p and "codo" in p:
        cv2.line(img, p["hombro"], p["codo"], AZUL, round(5 * e), cv2.LINE_AA)
    if "codo" in p and "muneca" in p:
        cv2.line(img, p["codo"], p["muneca"], AMARILLO, round(5 * e), cv2.LINE_AA)
    for nombre, texto, color in (("hombro", "Hombro", ROJO), ("codo", "Codo", AZUL), ("muneca", "Muneca", AMARILLO)):
        if nombre not in p:
            continue
        x, y = p[nombre]
        cv2.circle(img, (x, y), round(9 * e), color, -1, cv2.LINE_AA)
        cv2.circle(img, (x, y), round(13 * e), BLANCO, max(1, round(2 * e)), cv2.LINE_AA)
        cv2.putText(img, texto, (x + round(18 * e), y - round(10 * e)), cv2.FONT_HERSHEY_SIMPLEX,
                    0.65 * e, color, max(1, round(2 * e)), cv2.LINE_AA)
    return img


def detectar_video(ruta_video: Path, tiempos: list[float], detector, ruta_crudo: Path, ruta_dibujos: Path) -> int:
    """Pasa el detector por todos los fotogramas. Guarda los píxeles crudos y el vídeo con dibujos.

    Devuelve cuántos fotogramas tienen hombro, codo y muñeca detectados.
    """
    cap = cv2.VideoCapture(str(ruta_video))
    ancho, alto = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    fps = (len(tiempos) - 1) / (tiempos[-1] - tiempos[0])
    video = EscritorVideo(ruta_dibujos, ancho, alto, fps)
    detectados, estela = 0, []
    try:
        with detector, open(ruta_crudo, "w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(CAMPOS_CRUDO)
            for k, t in enumerate(tiempos):
                ok, frame = cap.read()
                if not ok:
                    raise RuntimeError(f"El vídeo termina en el fotograma {k}, pero hay {len(tiempos)} tiempos.")
                puntos = detector.detectar(frame, t)
                fila = [k, f"{t:.4f}"]
                puntos = puntos or {}
                detectados += all(n in puntos for n in ("hombro", "codo", "muneca"))
                if "muneca" in puntos:
                    estela.append((int(puntos["muneca"][0]), int(puntos["muneca"][1])))
                for n in NOMBRES:
                    fila += [f"{puntos[n][0]:.2f}", f"{puntos[n][1]:.2f}", f"{puntos[n][2]:.3f}"] if n in puntos else [""] * 3
                w.writerow(fila)
                video.escribir(dibujar_brazo(frame, puntos, estela))
                if k % 60 == 0:
                    print(f"\r[*] Detectando brazo: {100 * k // len(tiempos)} %", end="", flush=True)
    finally:
        video.cerrar()
        cap.release()
    print("\r[+] Detección terminada.     ")
    return detectados

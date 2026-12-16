"""Detección del brazo en vídeo. La usa capturar.py.

MediaPipe localiza directamente las articulaciones, sin preparar nada.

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

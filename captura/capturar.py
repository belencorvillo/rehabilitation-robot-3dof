"""Graba una toma del ejercicio y la guarda en datos/<sujeto>/toma_NN, sin sobrescribir nunca.

    python capturar.py --sujeto hombre                    graba con la cámara
    python capturar.py --sujeto mujer --video movil.mp4   usa un vídeo ya grabado
    ... --metodo marcadores                               sigue pegatinas de color en vez de MediaPipe

Mientras se graba solo se guarda el vídeo limpio. La detección se hace después, fotograma a
fotograma, para que un ordenador lento no pierda muestras.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import shutil
import sys
import threading
import time
from collections import deque
from pathlib import Path

import cv2

import procesar
from vision import (DetectorMarcadores, DetectorPose, EscritorVideo, detectar_video, dibujar_brazo,
                    elegir_marcadores)

VENTANA = "Captura - [G] grabar/terminar   [Q] salir"


class Camara:
    """Lee la cámara en un hilo propio: la vista previa nunca frena la grabación."""

    def __init__(self, indice: int, ancho: int, alto: int, espejo: bool):
        api = cv2.CAP_DSHOW if sys.platform == "win32" else cv2.CAP_ANY
        self.cap = cv2.VideoCapture(indice, api)
        if not self.cap.isOpened():
            raise SystemExit(f"[-] No se pudo abrir la cámara {indice}. Prueba con --cam 1.")
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, ancho)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, alto)
        self.cap.set(cv2.CAP_PROP_FPS, 30)
        self.espejo = espejo
        self.ultimo = None
        self.fallo = None
        self.tiempos: list[float] = []
        self._llegadas: deque[float] = deque(maxlen=60)
        self._video = None
        self._cerrojo = threading.Lock()
        self._activo = True
        self._hilo = threading.Thread(target=self._bucle, daemon=True)
        self._hilo.start()

    def _bucle(self) -> None:
        try:
            while self._activo:
                ok, frame = self.cap.read()
                t = time.perf_counter()
                if not ok:
                    raise RuntimeError("la cámara ha dejado de enviar imagen")
                if self.espejo:
                    frame = cv2.flip(frame, 1)
                self._llegadas.append(t)
                with self._cerrojo:
                    if self._video is not None:
                        self._video.escribir(frame)
                        self.tiempos.append(t)
                self.ultimo = frame
        except Exception as e:  # el hilo principal lo comprueba y avisa
            self.fallo = e

    @property
    def fps(self) -> float:
        ll = list(self._llegadas)
        return (len(ll) - 1) / (ll[-1] - ll[0]) if len(ll) > 1 else 0.0

    @property
    def grabando(self) -> bool:
        return self._video is not None

    def empezar(self, ruta: Path) -> None:
        alto, ancho = self.ultimo.shape[:2]
        video = EscritorVideo(ruta, ancho, alto, max(self.fps, 1.0), rapido=True)
        with self._cerrojo:
            self._video = video

    def terminar(self) -> None:
        with self._cerrojo:
            video, self._video = self._video, None
        if video is not None:
            video.cerrar()

    def cerrar(self) -> None:
        self._activo = False
        self._hilo.join(timeout=3)
        self.terminar()
        self.cap.release()


def nueva_toma(sujeto: str) -> Path:
    """Crea la siguiente carpeta toma_NN libre."""
    base = procesar.DIR_DATOS / sujeto
    base.mkdir(parents=True, exist_ok=True)
    usados = [int(d.name[5:]) for d in base.glob("toma_*") if d.name[5:].isdigit()]
    carpeta = base / f"toma_{max(usados, default=0) + 1:02d}"
    carpeta.mkdir()  # da error si ya existe: nunca se reutiliza una toma
    return carpeta


def grabar(args) -> tuple[Path, list[float]] | None:
    """Vista previa y grabación. Devuelve la carpeta y los tiempos, o None si se sale sin grabar."""
    camara = Camara(args.cam, args.ancho, args.alto, args.espejo)
    carpeta = None
    t0 = time.perf_counter()
    try:
        with DetectorPose(args.brazo, "lite") as detector:
            while True:
                if camara.fallo:
                    raise SystemExit(f"[-] Error de captura: {camara.fallo}. La toma no se ha procesado.")
                if camara.ultimo is None:
                    if time.perf_counter() - t0 > 10:
                        raise SystemExit("[-] La cámara no envía imagen. ¿La está usando otro programa?")
                    time.sleep(0.02)
                    continue
                frame = camara.ultimo
                # Con marcadores no se dibuja nada en directo: se señalan al terminar.
                puntos = detector.detectar(frame, time.perf_counter() - t0) if args.metodo == "pose" else None
                vista = dibujar_brazo(frame, puntos)
                if camara.grabando:
                    dur = camara.tiempos[-1] - camara.tiempos[0] if camara.tiempos else 0.0
                    texto, color = f"GRABANDO {args.sujeto} {dur:4.1f} s  [G] terminar", (0, 0, 255)
                else:
                    texto, color = f"{args.sujeto}, brazo {args.brazo}, {camara.fps:.0f} fps  [G] grabar  [Q] salir", (0, 200, 0)
                cv2.rectangle(vista, (0, 0), (vista.shape[1], 40), (20, 20, 20), -1)
                cv2.putText(vista, texto, (12, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2, cv2.LINE_AA)
                cv2.imshow(VENTANA, vista)
                tecla = cv2.waitKey(1) & 0xFF
                if tecla in (ord("g"), ord("G")):
                    if camara.grabando:
                        break
                    if camara.fps < 20:
                        print(f"[!] La cámara va a {camara.fps:.0f} fps. Enciende más luz antes de grabar.")
                    carpeta = nueva_toma(args.sujeto)
                    camara.empezar(carpeta / "video_limpio.mp4")
                    print(f"[*] Grabando en {carpeta}")
                elif tecla in (ord("q"), ord("Q"), 27):
                    break
    finally:
        camara.cerrar()
        cv2.destroyAllWindows()
    if carpeta is None:
        return None
    return carpeta, [t - camara.tiempos[0] for t in camara.tiempos]


def importar(args) -> tuple[Path, list[float]]:
    """Copia un vídeo ya grabado a una toma nueva y lee el tiempo real de cada fotograma."""
    origen = Path(args.video)
    if not origen.is_file():
        raise SystemExit(f"[-] No existe el vídeo {origen}")
    cap = cv2.VideoCapture(str(origen))
    tiempos = []
    while cap.grab():
        tiempos.append(cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0)
    cap.release()
    # Si el vídeo es el de otra toma, se aprovechan sus tiempos reales de cámara.
    reales = origen.parent / "tiempos.csv"
    if origen.stem == "video_limpio" and reales.exists():
        with open(reales, encoding="utf-8") as f:
            leidos = [float(r["tiempo_s"]) for r in csv.DictReader(f)]
        if len(leidos) == len(tiempos):
            tiempos = leidos
    if len(tiempos) < 2 or any(b <= a for a, b in zip(tiempos, tiempos[1:])):
        raise SystemExit("[-] No se puede leer el tiempo de los fotogramas. Convierte el vídeo a MP4 y reinténtalo.")
    carpeta = nueva_toma(args.sujeto)
    destino = carpeta / f"video_limpio{origen.suffix.lower()}"
    shutil.copyfile(origen, destino)
    return carpeta, [t - tiempos[0] for t in tiempos]


def main() -> None:
    p = argparse.ArgumentParser(description="Graba una toma del ejercicio de Codman.")
    p.add_argument("--sujeto", required=True, choices=procesar.SUJETOS)
    p.add_argument("--brazo", default="derecho", choices=["derecho", "izquierdo"],
                   help="brazo que se mueve, el más cercano a la cámara (por defecto: derecho)")
    p.add_argument("--metodo", default="pose", choices=["pose", "marcadores"],
                   help="pose: MediaPipe. marcadores: tres pegatinas de color (por defecto: pose)")
    p.add_argument("--video", help="vídeo ya grabado, en lugar de la cámara")
    p.add_argument("--nota", default="", help="comentario que se guarda con la toma")
    p.add_argument("--cam", type=int, default=0, help="número de cámara")
    p.add_argument("--ancho", type=int, default=1280)
    p.add_argument("--alto", type=int, default=720)
    p.add_argument("--espejo", action="store_true", help="solo si la cámara entrega la imagen en espejo")
    args = p.parse_args()
    if args.video and args.espejo:
        p.error("--espejo solo se usa con la cámara")

    resultado = importar(args) if args.video else grabar(args)
    if resultado is None:
        print("[*] Has salido sin grabar.")
        return
    carpeta, tiempos = resultado
    if len(tiempos) < 2:
        raise SystemExit(f"[-] La toma {carpeta.name} no tiene fotogramas suficientes.")

    with open(carpeta / "tiempos.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["frame", "tiempo_s"])
        w.writerows([k, f"{t:.4f}"] for k, t in enumerate(tiempos))

    video = next(carpeta.glob("video_limpio.*"))
    cap = cv2.VideoCapture(str(video))
    primer_frame = cap.read()[1]
    cap.release()
    meta = {
        "captura": {
            "sujeto": args.sujeto,
            "toma": carpeta.name,
            "fecha": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
            "nota": args.nota,
            "origen": f"video importado: {Path(args.video).parent.name}/{Path(args.video).name}" if args.video else f"camara {args.cam}",
            "brazo": args.brazo,
            "espejo_corregido": args.espejo,
            "video": video.name,
            "sha256_video": hashlib.sha256(video.read_bytes()).hexdigest(),
            "resolucion_px": [primer_frame.shape[1], primer_frame.shape[0]],
            "fotogramas": len(tiempos),
            "duracion_s": round(tiempos[-1], 3),
            "fps_real": round((len(tiempos) - 1) / tiempos[-1], 2),
            "hueco_maximo_entre_fotogramas_s": round(max(b - a for a, b in zip(tiempos, tiempos[1:])), 3),
        }
    }
    procesar.guardar_meta(carpeta, meta)

    if args.metodo == "pose":
        detector = DetectorPose(args.brazo, "heavy")
    else:
        detector = DetectorMarcadores(primer_frame, elegir_marcadores(primer_frame))
    detectados = detectar_video(video, tiempos, detector, carpeta / "crudo.csv", carpeta / "video_dibujos.mp4")
    meta["deteccion"] = {
        "metodo": args.metodo,
        "detalle": detector.descripcion,
        "fotogramas_con_brazo": detectados,
    }
    procesar.guardar_meta(carpeta, meta)
    print(f"[+] Toma guardada en {carpeta}")
    try:
        procesar.procesar_toma(carpeta)
    except procesar.ErrorToma as e:
        print(f"[!] El vídeo y los datos crudos están a salvo, pero falta procesar: {e}")
        print(f"    Después ejecuta: python procesar.py --sujeto {args.sujeto} --toma {int(carpeta.name[5:])}")


if __name__ == "__main__":
    main()

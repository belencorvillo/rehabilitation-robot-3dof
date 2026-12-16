"""Tarea 1: de las tomas elegidas a la trayectoria de referencia, el volumen de trabajo y la memoria.

    python tarea1.py          calcula y actualiza cifras, tablas y figuras de la memoria
    python tarea1.py --pdf    además compila memoria/memoria.pdf

Las decisiones del equipo están en config.json (ver README.md).

Ejes: X hacia delante del paciente, Z hacia arriba, origen en el hombro. Unidades SI.
Ángulos: 0° es el brazo colgando, positivo hacia delante; codo a 0° en extensión.
q3 es el giro de la empuñadura sobre el eje del antebrazo: 0° con la palma paralela a la pierna y positivo en
sentido horario, mirando desde el hombro hacia la mano.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import brentq
from scipy.spatial import ConvexHull

RAIZ = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(RAIZ / "captura"))
from procesar import PROP_ANTEBRAZO, PROP_BRAZO, maximos_delante  # noqa: E402

DIR_RESULTADOS = RAIZ / "tarea1" / "resultados"
DIR_MEMORIA = RAIZ / "memoria"
SUJETOS = ["hombre", "mujer"]

PROP_AGARRE = 0.054   # muñeca-agarre / altura: mitad de la longitud de la mano (0,108·altura)
DT = 0.005            # paso de la referencia [s]
N_FASE = 200          # muestras por ciclo normalizado
ARMONICOS = 4         # armónicos de Fourier de la referencia
FACTORES_TABLA = [1.0, 1.5, 2.0, 3.0]
COLOR = {"hombre": "#257de0", "mujer": "#f47230"}
TINTA, GRIS = "#191919", "#666666"


class Falta(Exception):
    """Falta un dato o una decisión que el equipo puede arreglar."""


# ---------------------------------------------------------------- lectura

def leer_config() -> dict:
    c = json.loads((RAIZ / "tarea1" / "config.json").read_text(encoding="utf-8"))
    if c["fuente"] not in ("ambos", *SUJETOS):
        raise Falta('config.json: "fuente" debe ser "ambos", "hombre" o "mujer".')
    if c["factor_periodo"] < 1:
        raise Falta('config.json: "factor_periodo" debe ser 1 o mayor (1 = velocidad capturada).')
    if not (isinstance(c["ciclos"], int) and c["ciclos"] >= 1):
        raise Falta('config.json: "ciclos" debe ser un entero, 1 o mayor.')
    if c["anchura_max_m"] is not None and c["anchura_max_m"] <= 0:
        raise Falta('config.json: "anchura_max_m" debe ser positiva, o null para no limitarla.')
    for s in SUJETOS:
        if not (isinstance(c[f"tomas_{s}"], list) and c[f"tomas_{s}"]):
            raise Falta(f'config.json: "tomas_{s}" debe ser una lista, por ejemplo [2, 3, 5].')
    if c["margen_m"] <= 0:
        raise Falta('config.json: "margen_m" debe ser mayor que 0.')
    return c


def leer_persona(sujeto: str, numeros: list[int]) -> dict:
    """Todas las tomas elegidas de una persona, con sus longitudes estimadas."""
    tomas = []
    for k in numeros:
        carpeta = RAIZ / "captura" / "datos" / sujeto / f"toma_{k:02d}"
        if not (carpeta / "procesado.csv").exists():
            raise Falta(f"no existe {carpeta / 'procesado.csv'}. Procesa la toma con captura/procesar.py.")
        with open(carpeta / "procesado.csv", encoding="utf-8") as f:
            filas = list(csv.DictReader(f))
        tomas.append({"carpeta": carpeta, "numero": k,
                      "d": {c: np.array([float(r[c]) if r[c] else np.nan for r in filas]) for c in filas[0]},
                      "p": json.loads((carpeta / "meta.json").read_text(encoding="utf-8"))["procesado"]})
    p = tomas[0]["p"]
    if any(tm["p"]["altura_m"] != p["altura_m"] for tm in tomas):
        raise Falta(f"las tomas de {sujeto} se procesaron con alturas distintas. Repite captura/procesar.py con --rehacer.")
    h = p["altura_m"]
    return {"sujeto": sujeto, "tomas": tomas, "altura": h, "agarre_m": PROP_AGARRE * h,
            "L1": PROP_BRAZO * h, "La": PROP_ANTEBRAZO * h, "L2": (PROP_ANTEBRAZO + PROP_AGARRE) * h}


# ---------------------------------------------------------------- análisis

def extraer_ciclos(persona: dict) -> None:
    """Ciclo medio de brazo y codo con todas las tomas. Un ciclo va de un máximo hacia delante al siguiente."""
    candidatos = []
    for tm in persona["tomas"]:
        th, t = tm["d"]["angulo_pendulo_deg"], tm["d"]["tiempo_s"]
        picos = maximos_delante(th)
        candidatos += [(tm, a, b, np.ptp(th[a:b + 1]), t[b] - t[a]) for a, b in zip(picos[:-1], picos[1:])
                       if tm["d"]["valido"][a:b + 1].all()]
        tm["tramos"] = []
    if candidatos:
        amp, dur = (np.median([c[i] for c in candidatos]) for i in (3, 4))
    usados = [c for c in candidatos if abs(c[3] / amp - 1) <= 0.3 and abs(c[4] / dur - 1) <= 0.3]
    for tm, a, b, *_ in usados:
        tm["tramos"].append((a, b))
    sin = [tm["carpeta"].name for tm in persona["tomas"] if not tm["tramos"]]
    if sin or len(usados) < 2:
        raise Falta(f"{persona['sujeto']}: sin ciclos completos y parecidos a los demás en {', '.join(sin) or 'las tomas'}. "
                    "Quita la toma de config.json o revisa su recorte.")
    fase, ciclos = np.arange(N_FASE) / N_FASE, []
    for tm, a, b, *_ in usados:
        t = tm["d"]["tiempo_s"]
        ciclos.append([np.interp(t[a] + fase * (t[b] - t[a]), t, tm["d"][c]) for c in ("angulo_brazo_deg", "angulo_codo_deg")])
    persona["ciclos"] = np.deg2rad(ciclos)           # [ciclo, articulación, fase]
    persona["media"] = persona["ciclos"].mean(axis=0)
    persona["T"] = float(np.mean([c[4] for c in usados]))
    persona["descartados"] = len(candidatos) - len(usados)


def fourier(y: np.ndarray, fi: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Serie truncada de un ciclo y sus dos primeras derivadas respecto a la fase [rad]."""
    c = np.fft.rfft(y) / len(y)
    f, f1, f2 = np.full_like(fi, c[0].real), np.zeros_like(fi), np.zeros_like(fi)
    for k in range(1, ARMONICOS + 1):
        e = 2 * c[k] * np.exp(1j * k * fi)
        f, f1, f2 = f + e.real, f1 + (1j * k * e).real, f2 - k * k * e.real
    return f, f1, f2


def empunadura(q: np.ndarray, q1: np.ndarray, q2: np.ndarray, L1: float, L2: float) -> dict:
    """Posición, velocidad y aceleración del agarre. q = [brazo, codo]; q1 y q2, sus derivadas."""
    a, a1, a2 = q[0], q1[0], q2[0]
    b, b1, b2 = q[0] + q[1], q1[0] + q1[1], q2[0] + q2[1]

    def s(u):  # dirección, medida desde la vertical
        return np.column_stack((np.sin(u), -np.cos(u)))

    def n(u):  # su derivada
        return np.column_stack((np.cos(u), np.sin(u)))

    return {"p": L1 * s(a) + L2 * s(b),
            "v": L1 * n(a) * a1[:, None] + L2 * n(b) * b1[:, None],
            "a": L1 * (n(a) * a2[:, None] - s(a) * (a1**2)[:, None])
            + L2 * (n(b) * b2[:, None] - s(b) * (b1**2)[:, None])}


def ciclo_estacionario(media: np.ndarray, T: float, L1: float, L2: float) -> dict:
    fi, w = np.linspace(0, 2 * np.pi, 2001), 2 * np.pi / T
    f, f1, f2 = np.array([fourier(y, fi) for y in media]).transpose(1, 0, 2)
    return empunadura(f, w * f1, w * w * f2, L1, L2)


def reposo(media: np.ndarray, L1: float, La: float) -> np.ndarray:
    """Codo en su flexión media y muñeca en la vertical del hombro."""
    e = float(media[1].mean())
    return np.array([-np.arctan2(La * np.sin(e), L1 + La * np.cos(e)), e])


def angulo_muneca(q: np.ndarray, q1: np.ndarray, q2: np.ndarray, L1: float, La: float) -> tuple:
    """Ángulo de la recta hombro-muñeca respecto a la vertical [rad] y sus dos primeras derivadas."""
    m = empunadura(q, q1, q2, L1, La)
    (x, y), (x1, y1), (x2, y2) = ((m[k][:, 0], -m[k][:, 1]) for k in "pva")
    r2 = x * x + y * y
    th1 = (x1 * y - x * y1) / r2
    return np.arctan2(x, y), th1, (x2 * y - x * y2) / r2 - 2 * th1 * (x * x1 + y * y1) / r2


def ley_giro(delante: float, atras: float, q3_delante: float, q3_atras: float) -> tuple[float, float]:
    """Coeficientes de q3 = a·th + b·th², que pasa por (0, 0) y por los dos extremos del péndulo."""
    a, b = np.linalg.solve([[delante, delante**2], [atras, atras**2]], [q3_delante, q3_atras])
    if (a + 2 * b * delante) * (a + 2 * b * atras) < 0:
        raise Falta("el péndulo es demasiado asimétrico para que q3 gire siempre en el mismo sentido entre extremos.")
    return float(a), float(b)


def referencia(media: np.ndarray, q0: np.ndarray, A: float, T: float, ciclos: int, persona: dict,
               giro: tuple[float, float]) -> dict:
    """Reposo, un ciclo creciente, `ciclos` a amplitud plena, un ciclo decreciente y reposo.

    q(t) = q0 + A·w(t)·(F(fase) - q0), con w quíntica: velocidad y aceleración nulas en los extremos.
    """
    dur = (ciclos + 2) * T
    t = np.linspace(0, dur, int(round(dur / DT)) + 1)
    w, w1, w2 = np.ones_like(t), np.zeros_like(t), np.zeros_like(t)
    for zona, tau, signo in ((t < T, t / T, 1), (t > dur - T, (dur - t) / T, -1)):
        x = tau[zona]
        w[zona] = 10 * x**3 - 15 * x**4 + 6 * x**5
        w1[zona] = signo * (30 * x**2 - 60 * x**3 + 30 * x**4) / T
        w2[zona] = (60 * x - 180 * x**2 + 120 * x**3) / T**2
    om = 2 * np.pi / T
    fi = om * t + 1.5 * np.pi      # arranca cerca del centro, hacia delante
    q, q1, q2 = [], [], []
    for y, c in zip(media, q0):
        f, f1, f2 = fourier(y, fi)
        f, f1, f2 = f - c, om * f1, om * om * f2
        q.append(c + A * w * f)
        q1.append(A * (w1 * f + w * f1))
        q2.append(A * (w2 * f + 2 * w1 * f1 + w * f2))
    r = {"t": t, "q": np.array(q), "q1": np.array(q1), "q2": np.array(q2)}
    r.update(empunadura(r["q"], r["q1"], r["q2"], persona["L1"], persona["L2"]))
    th, th1, th2 = angulo_muneca(r["q"], r["q1"], r["q2"], persona["L1"], persona["La"])
    a, b = giro
    r |= {"th": th, "g": a * th + b * th**2, "g1": (a + 2 * b * th) * th1, "g2": (a + 2 * b * th) * th2 + 2 * b * th1**2}
    return r


def comprobar(r: dict, alcance: float) -> float:
    """Comprueba la referencia. Devuelve la diferencia relativa máxima entre derivadas analíticas y numéricas."""
    h, error = r["t"][1] - r["t"][0], 0.0
    for x, dx in ((r["p"], r["v"]), (r["v"], r["a"]), (r["g"], r["g1"]), (r["g1"], r["g2"])):
        num = (x[2:] - x[:-2]) / (2 * h)
        error = max(error, float(np.abs(num - dx[1:-1]).max() / np.abs(dx).max()))
    if error > 1e-2:
        raise RuntimeError(f"las derivadas de la referencia no cuadran ({error:.1e})")
    if max(np.abs(r[k][i]).max() for k in ("v", "a", "th", "g", "g1", "g2") for i in (0, -1)) > 1e-9:
        raise RuntimeError("la referencia no empieza o no acaba en reposo, con la muñeca bajo el hombro y q3 = 0")
    if np.linalg.norm(r["p"], axis=1).max() > alcance + 1e-9:
        raise RuntimeError("la referencia excede el alcance del brazo")
    return error


def maximo(v: np.ndarray) -> float:
    return float(np.linalg.norm(v, axis=1).max())


def pendulo(p: np.ndarray) -> np.ndarray:
    return np.rad2deg(np.arctan2(p[:, 0], -p[:, 1]))


def agarre_capturado(persona: dict) -> list[np.ndarray]:
    """Agarre en los ciclos usados de cada toma, respecto al hombro de cada instante."""
    salida = []
    for tm in persona["tomas"]:
        for a, b in tm["tramos"]:
            q = np.deg2rad([tm["d"][c][a:b + 1] for c in ("angulo_brazo_deg", "angulo_codo_deg")])
            salida.append(empunadura(q, 0 * q, 0 * q, persona["L1"], persona["L2"])["p"])
    return salida


def volumen(puntos: np.ndarray, margen: float) -> dict:
    """Envolvente convexa en el plano sagital, ampliada con el margen, por el grosor lateral."""
    h = ConvexHull(puntos)
    area = h.volume + margen * h.area + np.pi * margen**2     # en 2D, volume es el área y area el perímetro
    ang = np.linspace(0, 2 * np.pi, 73)
    inflados = (puntos[h.vertices][:, None] + margen * np.column_stack((np.cos(ang), np.sin(ang)))).reshape(-1, 2)
    borde = inflados[ConvexHull(inflados).vertices]
    ini, fin, radio = puntos.min(axis=0) - margen, puntos.max(axis=0) + margen, np.linalg.norm(puntos, axis=1)
    return {"x": [ini[0], fin[0]], "y": [-margen, margen], "z": [ini[1], fin[1]], "area": area,
            "litros": 2000 * margen * area, "borde": borde, "r": [radio.min(), radio.max()]}


# ---------------------------------------------------------------- figuras

def figuras(personas: dict, refs: dict, nominal: str, vol: dict, media: np.ndarray, q0: np.ndarray, A: float) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    destino = DIR_MEMORIA / "figuras"
    destino.mkdir(parents=True, exist_ok=True)
    estilo = {"font.size": 9, "text.color": TINTA, "axes.labelcolor": GRIS, "xtick.color": GRIS, "ytick.color": GRIS,
              "axes.edgecolor": "#cccccc", "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True,
              "grid.color": "#ececec", "axes.axisbelow": True, "axes.titlesize": 10, "axes.titlelocation": "left",
              "legend.frameon": False, "pdf.fonttype": 42}

    def guardar(fig, nombre, columnas, ax):
        h, l = ax.get_legend_handles_labels()
        fig.legend(h, l, loc="outside lower center", ncols=columnas)
        fig.savefig(destino / nombre, metadata={"CreationDate": None})
        plt.close(fig)

    with plt.rc_context(estilo):
        # Ciclo medio
        fig, ejes = plt.subplots(1, 2, figsize=(7, 3), layout="constrained")
        fase = np.linspace(0, 100, N_FASE + 1)

        def cerrar(y):
            return np.rad2deg(np.append(y, y[0]))

        for j, (ax, nombre) in enumerate(zip(ejes, ("Brazo respecto a la vertical [°]", "Flexión del codo [°]"))):
            for s, tm in personas.items():
                m, sd = cerrar(tm["media"][j]), cerrar(tm["ciclos"][:, j].std(axis=0, ddof=1))
                ax.fill_between(fase, m - sd, m + sd, color=COLOR[s], alpha=0.18, lw=0)
                ax.plot(fase, m, color=COLOR[s], lw=2, label=s.capitalize())
            y = q0[j] + A * (fourier(media[j], 2 * np.pi * fase / 100)[0] - q0[j])
            ax.plot(fase, np.rad2deg(y), color=TINTA, lw=2, ls="--", label="Referencia")
            ax.set(title=nombre, xlabel="Ciclo [%]", xlim=(0, 100))
        guardar(fig, "t1_ciclo_medio.pdf", 3, ejes[0])

        # Volumen de trabajo
        fig, ax = plt.subplots(figsize=(6.5, 4.4), layout="constrained")
        ax.fill(*vol["borde"].T, color="#e4e4e4", lw=0, label="Zona necesaria")
        for s, tm in personas.items():
            for i, p in enumerate(tm["agarre"]):
                ax.plot(*p.T, color=COLOR[s], lw=0.6, alpha=0.45, label=None if i else f"{s.capitalize()}, captura")
            ax.plot(*refs[s]["p"].T, color=COLOR[s], lw=2.2, label=f"{s.capitalize()}, referencia")
        ax.plot(0, 0, "o", color=TINTA, ms=8)
        ax.annotate("Hombro", (0, 0), xytext=(8, -3), textcoords="offset points")
        ax.set(xlabel="X [m] (hacia delante)", ylabel="Z [m] (hacia arriba)")
        ax.set_aspect("equal", "datalim")
        guardar(fig, "t1_volumen.pdf", 3, ax)

        # Referencia en el tiempo
        r = refs[nominal]
        fig, ejes = plt.subplots(4, 1, figsize=(6.8, 6.6), sharex=True, layout="constrained")
        for ax, k, nombre in zip(ejes, "pva", ("Posición [m]", "Velocidad [m/s]", "Aceleración [m/s²]")):
            ax.plot(r["t"], r[k][:, 0], color="#257de0", lw=2, label="X")
            ax.plot(r["t"], r[k][:, 1], color="#f47230", lw=2, label="Z")
            ax.set_title(nombre)
        ejes[3].plot(r["t"], np.rad2deg(r["g"]), color=TINTA, lw=2)
        ejes[3].set(title="Giro de la empuñadura, $q_3$ [°]", yticks=np.rad2deg([r["g"].min(), 0, r["g"].max()]).round())
        ejes[-1].set(xlabel="Tiempo [s]", xlim=(0, r["t"][-1]))
        guardar(fig, "t1_referencia.pdf", 2, ejes[0])


def fotogramas(personas: dict) -> None:
    """Tres instantes de un ciclo de la primera toma de cada persona, recortados alrededor del brazo."""
    import cv2
    for s, persona in personas.items():
        tm = persona["tomas"][0]
        a, b = tm["tramos"][0]
        th, t = tm["d"]["angulo_pendulo_deg"], tm["d"]["tiempo_s"]
        atras = a + int(np.argmin(th[a:b + 1]))
        centro = a + int(np.argmin(np.abs(th[a:atras + 1])))
        with open(tm["carpeta"] / "crudo.csv", encoding="utf-8") as f:
            crudo = list(csv.DictReader(f))
        tv = np.array([float(r["tiempo_s"]) for r in crudo])
        xs = [float(r[f"{n}_x_px"]) for r in crudo for n in ("hombro", "codo", "muneca") if r[f"{n}_x_px"]]
        t0 = tm["p"]["inicio_en_video_s"]
        quiero = {int(np.argmin(np.abs(tv - t0 - t[i]))): n for i, n in ((a, "delante"), (centro, "centro"), (atras, "atras"))}
        video, k = cv2.VideoCapture(str(tm["carpeta"] / "video_dibujos.mp4")), 0
        while quiero:
            hay, img = video.read()
            if not hay:
                raise Falta(f"video_dibujos.mp4 de {s}, {tm['carpeta'].name}, está incompleto o no existe.")
            if k in quiero:
                alto, ancho = img.shape[:2]
                x0 = int(np.clip((min(xs) + max(xs)) / 2 - alto / 2, 0, max(ancho - alto, 0)))
                img = cv2.resize(img[:, x0:x0 + alto], (600, 600), interpolation=cv2.INTER_AREA)
                jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes()
                (DIR_MEMORIA / "figuras" / f"t1_{s}_{quiero.pop(k)}.jpg").write_bytes(jpg)
            k += 1
        video.release()


# ---------------------------------------------------------------- memoria

def rango(x, dec: int = 1) -> str:
    return rf"$[{np.min(x):.{dec}f},\ {np.max(x):.{dec}f}]$"


def escribir_tex(macros: dict[str, str]) -> None:
    ruta = DIR_MEMORIA / "generado" / "tarea1.tex"
    ruta.parent.mkdir(parents=True, exist_ok=True)
    lineas = ["% Generado por tarea1/tarea1.py. No editar: se sobrescribe."]
    lineas += [rf"\newcommand{{\{n}}}{{{v}}}" for n, v in macros.items()]
    ruta.write_text("\n".join(lineas) + "\n", encoding="utf-8")


def compilar() -> None:
    exe = shutil.which("pdflatex")
    if exe is None:
        miktex = Path(os.environ.get("LOCALAPPDATA", "")) / "Programs/MiKTeX/miktex/bin/x64/pdflatex.exe"
        if not miktex.exists():
            raise Falta("no encuentro pdflatex. Instala MiKTeX o TeX Live, o compila la carpeta memoria en Overleaf.")
        exe = str(miktex)
    for _ in range(3):
        r = subprocess.run([exe, "-interaction=nonstopmode", "-halt-on-error", "memoria.tex"], cwd=DIR_MEMORIA,
                           stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding="utf-8", errors="replace")
        if r.returncode:
            raise Falta("LaTeX ha fallado (detalle en memoria/memoria.log):\n" + r.stdout[-1500:])
    print(f"[+] {DIR_MEMORIA / 'memoria.pdf'}")


# ---------------------------------------------------------------- principal

def calcular() -> None:
    cfg = leer_config()
    personas = {s: leer_persona(s, cfg[f"tomas_{s}"]) for s in SUJETOS}
    for tm in personas.values():
        extraer_ciclos(tm)
        tm["agarre"] = agarre_capturado(tm)
        tm["est"] = ciclo_estacionario(tm["media"], tm["T"], tm["L1"], tm["L2"])
    nominal = max(SUJETOS, key=lambda s: personas[s]["altura"])
    n = personas[nominal]

    # Ciclo, amplitud y periodo de la referencia
    usados = SUJETOS if cfg["fuente"] == "ambos" else [cfg["fuente"]]
    media = np.mean([personas[s]["media"] for s in usados], axis=0)
    T_cap = float(np.mean([personas[s]["T"] for s in usados]))
    q0 = reposo(media, n["L1"], n["La"])

    def ancho(A: float) -> float:
        escalada = q0[:, None] + A * (media - q0[:, None])
        return float(np.ptp(ciclo_estacionario(escalada, 1.0, n["L1"], n["L2"])["p"][:, 0]))

    limite = cfg["anchura_max_m"]
    A = 1.0 if limite is None or ancho(1.0) <= limite else float(brentq(lambda a: ancho(a) - limite, 1e-3, 1.0))
    T = T_cap * cfg["factor_periodo"]
    escalada = q0[:, None] + A * (media - q0[:, None])
    th = pendulo(ciclo_estacionario(escalada, 1.0, n["L1"], n["La"])["p"])     # la muñeca, a amplitud plena
    giro = ley_giro(*np.deg2rad([th.max(), th.min(), cfg["q3_delante_deg"], cfg["q3_atras_deg"]]))
    refs = {s: referencia(media, q0, A, T, cfg["ciclos"], tm, giro) for s, tm in personas.items()}
    error = max(comprobar(refs[s], personas[s]["L1"] + personas[s]["L2"]) for s in SUJETOS)
    vol = volumen(np.vstack([r["p"] for r in refs.values()]), cfg["margen_m"])
    r = refs[nominal]
    fase = 2 * np.pi * np.arange(N_FASE) / N_FASE
    ajuste = float(np.rad2deg(max(np.sqrt(np.mean((fourier(y, fase)[0] - y)**2)) for y in media)))

    # Archivos para las demás tareas
    DIR_RESULTADOS.mkdir(parents=True, exist_ok=True)
    cab = ["tiempo_s", "x_m", "y_m", "z_m", "vx_m_s", "vz_m_s", "ax_m_s2", "az_m_s2", "brazo_rad", "codo_rad",
           "orientacion_antebrazo_rad", "angulo_muneca_rad", "q3_rad", "q3_vel_rad_s", "q3_acel_rad_s2"]
    for s, x in refs.items():
        tabla = np.column_stack((x["t"], x["p"][:, 0], 0 * x["t"], x["p"][:, 1], x["v"], x["a"], *x["q"],
                                 x["q"].sum(axis=0), x["th"], x["g"], x["g1"], x["g2"]))
        np.savetxt(DIR_RESULTADOS / f"referencia_{s}.csv", tabla, delimiter=",", fmt="%.6f", header=",".join(cab), comments="")
    # De cada extremo de la muñeca, la primera vez que se alcanza
    x, tol = r["th"], 1e-4
    posturas = {"inicial": 0, "delante": int(np.argmax(x >= x.max() - tol)), "atras": int(np.argmax(x <= x.min() + tol)),
                "final": len(r["t"]) - 1}
    variantes = []
    for f in FACTORES_TABLA:
        x = referencia(media, q0, A, T_cap * f, cfg["ciclos"], n, giro)
        variantes.append((f, maximo(x["v"]), maximo(x["a"]), np.abs(x["g1"]).max(), np.abs(x["g2"]).max()))
    resumen = {
        "config": cfg, "sujeto_dimensionante": nominal,
        "factor_amplitud": round(A, 4), "periodo_capturado_s": round(T_cap, 4), "periodo_s": round(T, 4),
        "duracion_s": round(float(r["t"][-1]), 4),
        "alcance_brazo_m": {s: round(tm["L1"] + tm["L2"], 4) for s, tm in personas.items()},
        "ciclos_usados": {s: {t["carpeta"].name: len(t["tramos"]) for t in tm["tomas"]} for s, tm in personas.items()},
        "ley_q3": {"formula": "q3 = a*th + b*th^2, th = angulo_muneca_rad", "a": giro[0], "b_rad_1": giro[1]},
        "posturas": {k: {"t_s": round(float(r["t"][i]), 3), "x_m": round(float(r["p"][i, 0]), 4),
                         "z_m": round(float(r["p"][i, 1]), 4),
                         "q3_deg": round(float(np.rad2deg(r["g"][i])), 1)} for k, i in posturas.items()},
        "requisitos": {s: {"velocidad_max_m_s": round(maximo(x["v"]), 4), "aceleracion_max_m_s2": round(maximo(x["a"]), 4),
                           "q3_velocidad_max_rad_s": round(float(np.abs(x["g1"]).max()), 4),
                           "q3_aceleracion_max_rad_s2": round(float(np.abs(x["g2"]).max()), 4)}
                       for s, x in refs.items()},
        "volumen_necesario": {**{f"{e}_m": [round(float(v), 4) for v in vol[e]] for e in "xyz"},
                              "area_sagital_m2": round(vol["area"], 5), "volumen_litros": round(vol["litros"], 2)},
        "error_derivadas": error, "error_ajuste_fourier_deg": round(ajuste, 4),
    }
    (DIR_RESULTADOS / "resumen.json").write_text(json.dumps(resumen, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    figuras(personas, refs, nominal, vol, media, q0, A)
    fotogramas(personas)

    # Cifras y frases de la memoria
    m = {}
    for s, tm in personas.items():
        S, e, x = s.capitalize(), tm["est"], refs[s]
        muneca = pendulo(ciclo_estacionario(tm["media"], 1.0, tm["L1"], tm["La"])["p"])
        escalas = [t["p"]["diferencia_escala_brazo_antebrazo_pct"] for t in tm["tomas"]]
        m |= {f"Altura{S}": f"{tm['altura']:.2f}", f"Brazo{S}": f"{tm['L1']:.3f}", f"Antebrazo{S}": f"{tm['La']:.3f}",
              f"Agarre{S}": f"{tm['agarre_m']:.3f}", f"NumTomas{S}": str(len(tm["tomas"])),
              f"Ciclos{S}": str(len(tm["ciclos"])), f"Duracion{S}": f"{sum(t['p']['duracion_s'] for t in tm['tomas']):.1f}",
              f"Fiable{S}": f"{min(t['p']['fotogramas_validos_pct'] for t in tm['tomas']):.0f}",
              f"Escala{S}": f"{max(escalas):.0f}", f"Periodo{S}": f"{tm['T']:.2f}",
              f"Pendulo{S}": rango(muneca), f"Codo{S}": rango(np.rad2deg(tm["media"][1])),
              f"Ancho{S}": f"{np.ptp(e['p'][:, 0]):.2f}", f"Vel{S}": f"{maximo(e['v']):.2f}", f"Acel{S}": f"{maximo(e['a']):.2f}",
              f"RefAncho{S}": f"{np.ptp(x['p'][:, 0]):.2f}", f"RefVel{S}": f"{maximo(x['v']):.2f}",
              f"RefAcel{S}": f"{maximo(x['a']):.2f}"}
    for k, i in posturas.items():
        valores = (r["t"][i], *r["p"][i], np.rad2deg(r["th"][i]), *np.rad2deg(r["q"][:, i]), np.rad2deg(r["g"][i]))
        textos = [f"{v:.{dec}f}" for v, dec in zip(valores, (2, 3, 3, 1, 1, 1, 0))]
        m[f"Fila{k.capitalize()}"] = " & ".join("$" + (v.lstrip("-") if float(v) == 0 else v) + "$" for v in textos)
    de = {"hombre": "del hombre", "mujer": "de la mujer"}
    captura = rf"El ciclo medio produciría un barrido horizontal de \SI{{{ancho(1.0):.2f}}}{{\meter}} en la empuñadura"
    if A < 1:
        amplitud = captura + rf". Para respetar el límite de \SI{{{limite:.2f}}}{{\meter}}, la amplitud se reduce con $A={A:.2f}$."
    elif limite is not None:
        amplitud = captura + rf", dentro del límite de \SI{{{limite:.2f}}}{{\meter}}, así que se conserva la amplitud ($A=1$)."
    else:
        amplitud = captura + " y se conserva la amplitud ($A=1$)."
    m |= {
        "DeDimensionante": de[nominal],
        "TextoFuente": "la media de los ciclos del hombre y de la mujer, con el mismo peso" if len(usados) == 2
                       else f"el ciclo medio {de[usados[0]]}",
        "TextoAmplitud": amplitud,
        "GiroDelante": f"{cfg['q3_delante_deg']:g}", "GiroAtras": f"{cfg['q3_atras_deg']:+g}",
        "GiroA": f"{giro[0]:.2f}", "GiroB": f"{giro[1]:+.2f}", "MunecaRef": rango(th),
        "GiroVel": f"{np.abs(r['g1']).max():.2f}", "GiroAcel": f"{np.abs(r['g2']).max():.2f}",
        "FactorPeriodo": f"{cfg['factor_periodo']:g}", "PeriodoCapturado": f"{T_cap:.2f}", "PeriodoRef": f"{T:.2f}",
        "NumCiclos": str(cfg["ciclos"]), "DuracionRef": f"{r['t'][-1]:.1f}", "Armonicos": str(ARMONICOS),
        "ErrorFourier": f"{ajuste:.2f}", "PasoMs": f"{1000 * DT:g}",
        "FilasVariantes": " ".join(rf"{f:g} & {T_cap * f:.2f} & {v:.2f} & {a:.2f} & {g1:.2f} & {g2:.2f} \\" for f, v, a, g1, g2 in variantes),
        "MargenCm": f"{100 * cfg['margen_m']:g}", "VolX": rango(vol["x"], 2), "VolY": rango(vol["y"], 2),
        "VolZ": rango(vol["z"], 2), "VolRadio": rango(vol["r"], 2), "VolArea": f"{vol['area']:.3f}",
        "VolLitros": f"{vol['litros']:.1f}",
        "VelMax": f"{max(maximo(x['v']) for x in refs.values()):.2f}",
        "AcelMax": f"{max(maximo(x['a']) for x in refs.values()):.2f}",
    }
    escribir_tex(m)

    print(f"[+] Referencia: {r['t'][-1]:.1f} s, barrido de {np.ptp(r['p'][:, 0]):.2f} m, periodo de {T:.2f} s, "
          f"máximos de {maximo(r['v']):.2f} m/s y {maximo(r['a']):.2f} m/s²")
    print(f"[+] Volumen necesario: {vol['litros']:.1f} L")
    print(f"[+] Decisiones: fuente {cfg['fuente']}, amplitud x{A:.2f}, periodo x{cfg['factor_periodo']:g}, "
          f"q3 de {cfg['q3_delante_deg']:g}° delante a {cfg['q3_atras_deg']:g}° detrás")
    for s, tm in personas.items():
        print(f"[+] {s}: " + ", ".join(f"{t['carpeta'].name} {len(t['tramos'])} ciclo(s)" for t in tm["tomas"])
              + (f" ({tm['descartados']} descartados)" if tm["descartados"] else ""))


def main() -> None:
    p = argparse.ArgumentParser(description="Genera la Tarea 1 a partir de las tomas elegidas.")
    p.add_argument("--pdf", action="store_true", help="compila la memoria al terminar")
    args = p.parse_args()
    try:
        calcular()
        if args.pdf:
            compilar()
    except Falta as e:
        raise SystemExit(f"[-] {e}")


if __name__ == "__main__":
    main()

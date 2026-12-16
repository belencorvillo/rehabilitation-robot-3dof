"""Convierte los píxeles crudos de una toma en trayectoria en metros, ángulos y velocidades.

    python procesar.py --sujeto hombre --toma 1                        procesa una toma
    python procesar.py --sujeto hombre --toma 1 --inicio 2 --fin 12 --rehacer   recorta y repite
    python procesar.py --resumen                                       compara todas las tomas

El mismo cálculo se aplica a los dos sujetos. Nunca modifica el vídeo ni crudo.csv.

Ejes: X hacia delante de la persona, Z hacia arriba. Origen: posición mediana del hombro.
Ángulos: 0° es el brazo colgando en vertical, positivo hacia delante.
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.signal import butter, filtfilt, find_peaks

DIR_CAPTURA = Path(__file__).resolve().parent
DIR_DATOS = DIR_CAPTURA / "datos"
RUTA_SUJETOS = DIR_CAPTURA / "sujetos.json"
SUJETOS = ["hombre", "mujer"]

# Longitudes como fracción de la altura (Drillis y Contini, 1966; recogidas por Winter, 2009)
PROP_BRAZO = 0.186       # hombro-codo
PROP_ANTEBRAZO = 0.146   # codo-muñeca

FS = 100.0            # frecuencia de la trayectoria de salida [Hz]
F_CORTE = 5.0         # corte del filtro paso bajo [Hz]; el péndulo está por debajo de 1 Hz
VIS_MIN = 0.5         # visibilidad mínima de hombro, codo y muñeca
TOL_SEGMENTO = 0.25   # variación máxima de la longitud del brazo o antebrazo en la imagen
HUECO_MAX = 0.20      # hueco sin datos a partir del cual la muestra se marca como no válida [s]

CAMPOS = [
    "tiempo_s", "x_hombro_m", "z_hombro_m", "x_codo_m", "z_codo_m", "x_muneca_m", "z_muneca_m",
    "vx_muneca_m_s", "vz_muneca_m_s", "ax_muneca_m_s2", "az_muneca_m_s2",
    "angulo_pendulo_deg", "angulo_brazo_deg", "angulo_codo_deg", "angulo_mano_deg",
    "vel_pendulo_deg_s", "vel_brazo_deg_s", "vel_codo_deg_s", "valido",
]


class ErrorToma(Exception):
    """La toma no se puede procesar por un motivo que el usuario puede arreglar."""


def guardar_meta(carpeta: Path, meta: dict) -> None:
    (carpeta / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")


def estimar_longitudes(sujeto: str) -> tuple[float, float, float]:
    """Altura y longitudes hombro-codo y codo-muñeca [m], estimadas con la altura."""
    altura = json.loads(RUTA_SUJETOS.read_text(encoding="utf-8"))[sujeto].get("altura_cm")
    if not (isinstance(altura, (int, float)) and 120 < altura < 220):
        raise ErrorToma(f"rellena altura_cm de '{sujeto}' en sujetos.json (en centímetros).")
    h = altura / 100.0
    return h, PROP_BRAZO * h, PROP_ANTEBRAZO * h


def leer_crudo(ruta: Path) -> dict[str, np.ndarray]:
    with open(ruta, encoding="utf-8") as f:
        filas = list(csv.DictReader(f))
    return {c: np.array([float(r[c]) if r[c] else np.nan for r in filas]) for c in filas[0]}


def maximos_delante(pendulo: np.ndarray) -> np.ndarray:
    """Índices de los máximos hacia delante. No cuenta los que corta el principio o el final de la toma."""
    minimo = pendulo.min()
    picos, _ = find_peaks(np.concatenate(([minimo], pendulo, [minimo])),
                          prominence=max(10.0, 0.3 * np.ptp(pendulo)), distance=int(0.5 * FS))
    picos = picos - 1
    borde = int(0.1 * FS)
    return picos[(picos >= borde) & (picos < len(pendulo) - borde)]


def calcular(crudo: dict[str, np.ndarray], brazo_m: float, antebrazo_m: float, brazo: str) -> tuple[dict, dict, list[str]]:
    """Cálculo completo. Devuelve (columnas de salida, métricas, avisos)."""
    avisos = []
    t = crudo["tiempo_s"]
    P = {n: np.column_stack((crudo[f"{n}_x_px"], crudo[f"{n}_y_px"]))
         for n in ("hombro", "codo", "muneca", "indice", "menique", "cadera")}

    # 1. Descartar fotogramas poco fiables
    vis = np.nan_to_num(np.min([crudo[f"{n}_vis"] for n in ("hombro", "codo", "muneca")], axis=0))
    ok = vis >= VIS_MIN
    if ok.sum() < 10:
        raise ErrorToma("el brazo casi no se detecta. Revisa video_dibujos.mp4 y el valor de --brazo.")
    d_brazo = np.linalg.norm(P["codo"] - P["hombro"], axis=1)
    d_ante = np.linalg.norm(P["muneca"] - P["codo"], axis=1)
    for d in (d_brazo, d_ante):
        med = np.median(d[ok])
        ok = ok & (np.abs(d - med) <= TOL_SEGMENTO * med)
    if ok.sum() < 10 or t[ok][-1] - t[ok][0] < 1.0:
        raise ErrorToma("queda menos de 1 s de datos fiables. Repite la toma o cambia --inicio y --fin.")
    pct_ok = 100.0 * ok.mean()

    # 2. Escala con las longitudes estimadas
    px_brazo, px_ante = float(np.median(d_brazo[ok])), float(np.median(d_ante[ok]))
    esc_brazo, esc_ante = brazo_m / px_brazo, antebrazo_m / px_ante
    escala = (brazo_m + antebrazo_m) / (px_brazo + px_ante)
    dif_escala = 100.0 * abs(esc_brazo - esc_ante) / escala

    # 3. Hacia dónde mira la persona: en Codman el hombro queda por delante de la cadera
    esperado = 1.0 if brazo == "derecho" else -1.0
    sentido = esperado
    vis_cadera = float(np.median(np.nan_to_num(crudo["cadera_vis"][ok])))
    dx = float(np.nanmedian(P["hombro"][ok, 0] - P["cadera"][ok, 0])) if vis_cadera >= VIS_MIN else 0.0
    if vis_cadera >= VIS_MIN and abs(dx) > 0.15 * px_brazo:
        sentido = float(np.sign(dx))
        if sentido != esperado:
            avisos.append(f"la persona mira al lado contrario del esperado para el brazo {brazo}: "
                          "comprueba --brazo y si la cámara entrega la imagen en espejo (--espejo)")
    else:
        avisos.append("no se aprecia hacia dónde mira la persona; se supone por el brazo indicado")

    # 4. Remuestreo uniforme y filtro de fase cero
    tu = np.arange(t[ok][0], t[ok][-1] + 1e-9, 1.0 / FS)
    b, a = butter(2, F_CORTE / (FS / 2.0))

    def suavizar(puntos: np.ndarray, usar: np.ndarray) -> np.ndarray:
        cols = [np.interp(tu, t[usar], puntos[usar, i]) for i in (0, 1)]
        return np.column_stack([filtfilt(b, a, c) for c in cols])

    S = {n: suavizar(P[n], ok) for n in ("hombro", "codo", "muneca")}
    t_ok = t[ok]
    sig = np.clip(np.searchsorted(t_ok, tu), 1, len(t_ok) - 1)
    huecos = t_ok[sig] - t_ok[sig - 1]
    valido = huecos <= HUECO_MAX

    # 5. Metros, con origen en la posición mediana del hombro
    origen = np.median(S["hombro"], axis=0)
    M = {n: (S[n] - origen) * escala * np.array([sentido, -1.0]) for n in S}
    v = np.gradient(M["muneca"], 1.0 / FS, axis=0)
    ac = np.gradient(v, 1.0 / FS, axis=0)

    # 6. Ángulos, independientes de la escala y del desplazamiento del hombro
    def desde_vertical(u: np.ndarray) -> np.ndarray:
        return np.rad2deg(np.arctan2(u[:, 0], -u[:, 1]))

    u_brazo, u_ante = M["codo"] - M["hombro"], M["muneca"] - M["codo"]
    pendulo = desde_vertical(M["muneca"] - M["hombro"])
    ang_brazo = desde_vertical(u_brazo)
    cruz = u_brazo[:, 0] * u_ante[:, 1] - u_brazo[:, 1] * u_ante[:, 0]
    flexion = np.rad2deg(np.arctan2(cruz, np.sum(u_brazo * u_ante, axis=1)))  # 0° = extendido

    # Ángulo de la mano respecto al antebrazo en el plano de la imagen. NO es pronosupinación.
    mano_px = (P["indice"] + P["menique"]) / 2.0
    ok_mano = ok & (np.nan_to_num(np.minimum(crudo["indice_vis"], crudo["menique_vis"])) >= VIS_MIN)
    if ok_mano.sum() >= 0.8 * ok.sum():
        mano = (suavizar(mano_px, ok_mano) - origen) * escala * np.array([sentido, -1.0])
        u_mano = mano - M["muneca"]
        cruz_m = u_ante[:, 0] * u_mano[:, 1] - u_ante[:, 1] * u_mano[:, 0]
        ang_mano = np.rad2deg(np.arctan2(cruz_m, np.sum(u_ante * u_mano, axis=1)))
    else:
        ang_mano = np.full(len(tu), np.nan)
        avisos.append("la mano no se ve bien: angulo_mano_deg queda vacío")

    vel = [np.gradient(x, 1.0 / FS) for x in (pendulo, ang_brazo, flexion)]
    columnas = dict(zip(CAMPOS, [
        tu - tu[0], M["hombro"][:, 0], M["hombro"][:, 1], M["codo"][:, 0], M["codo"][:, 1],
        M["muneca"][:, 0], M["muneca"][:, 1], v[:, 0], v[:, 1], ac[:, 0], ac[:, 1],
        pendulo, ang_brazo, flexion, ang_mano, *vel, valido.astype(int),
    ]))

    # 7. Métricas y controles de calidad, solo con muestras válidas
    def rango(x: np.ndarray) -> list[float]:
        x = x[valido]
        return [round(float(x.min()), 3), round(float(x.max()), 3)]

    picos = maximos_delante(pendulo)
    fps = (len(t) - 1) / (t[-1] - t[0])
    mov_hombro = float(max(np.ptp(M["hombro"][valido, 0]), np.ptp(M["hombro"][valido, 1])))
    metricas = {
        "inicio_en_video_s": round(float(tu[0]), 4),
        "duracion_s": round(float(tu[-1] - tu[0]), 3),
        "muestras": len(tu),
        "fotogramas_validos_pct": round(float(pct_ok), 1),
        "hueco_maximo_s": round(float(np.diff(t_ok).max()), 3),
        "escala_m_por_px": round(float(escala), 7),
        "diferencia_escala_brazo_antebrazo_pct": round(float(dif_escala), 1),
        "persona_mira_a": "derecha" if sentido > 0 else "izquierda",
        "x_muneca_m": rango(M["muneca"][:, 0]),
        "z_muneca_m": rango(M["muneca"][:, 1]),
        "angulo_pendulo_deg": rango(pendulo),
        "angulo_brazo_deg": rango(ang_brazo),
        "angulo_codo_deg": rango(flexion),
        "velocidad_muneca_max_m_s": round(float(np.linalg.norm(v, axis=1)[valido].max()), 3),
        "aceleracion_muneca_max_m_s2": round(float(np.linalg.norm(ac, axis=1)[valido].max()), 3),
        "desplazamiento_hombro_m": round(mov_hombro, 3),
        "oscilaciones": len(picos),
        "periodo_medio_s": round(float(np.mean(np.diff(picos)) / FS), 3) if len(picos) > 1 else None,
    }
    if fps < 20:
        avisos.append(f"solo {fps:.0f} fps: repite la toma con más luz")
    if pct_ok < 90:
        avisos.append(f"solo el {pct_ok:.0f} % de los fotogramas es fiable: revisa video_dibujos.mp4")
    if not valido.all():
        avisos.append("hay huecos sin datos (valido = 0): recorta con --inicio y --fin o repite la toma")
    if dif_escala > 10:
        avisos.append(f"brazo y antebrazo dan escalas distintas ({dif_escala:.0f} %): comprueba "
                      "que el brazo se mueva paralelo a la cámara y que la detección siga al brazo")
    if mov_hombro > 0.08:
        avisos.append(f"el hombro se desplaza {100 * mov_hombro:.0f} cm durante la toma")
    if len(picos) < 2:
        avisos.append("se reconocen menos de 2 oscilaciones")
    return columnas, metricas, avisos


def graficar(c: dict, m: dict, titulo: str, ruta: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    azul, naranja, tinta, gris = "#257de0", "#f47230", "#191919", "#666666"
    t, ok = c["tiempo_s"], c["valido"] == 1
    val = lambda n: np.where(ok, c[n], np.nan)
    with plt.rc_context({"font.size": 10, "text.color": tinta, "axes.labelcolor": gris, "xtick.color": gris,
                         "ytick.color": gris, "axes.edgecolor": "#cccccc", "axes.spines.top": False,
                         "axes.spines.right": False, "axes.grid": True, "grid.color": "#ececec",
                         "axes.axisbelow": True, "lines.linewidth": 2}):
        fig = plt.figure(figsize=(13, 7.5), layout="constrained")
        g = fig.add_gridspec(3, 2, width_ratios=[1, 1.15])
        fig.suptitle(titulo, fontsize=14, fontweight="bold", x=0.01, ha="left")

        ax = fig.add_subplot(g[:, 0])
        ax.plot(val("x_codo_m"), val("z_codo_m"), color=naranja, label="Codo")
        ax.plot(val("x_muneca_m"), val("z_muneca_m"), color=azul, label="Muñeca")
        ax.plot(val("x_hombro_m"), val("z_hombro_m"), color=gris, label="Hombro")
        ax.set(title="Trayectoria en el plano sagital", xlabel="X [m] (hacia delante)", ylabel="Z [m] (hacia arriba)")
        ax.set_aspect("equal", "datalim")
        ax.legend(frameon=False, loc="center right")

        ejes = [fig.add_subplot(g[i, 1]) for i in range(3)]
        ejes[0].plot(t, val("angulo_pendulo_deg"), color=azul)
        ejes[0].set(title="Ángulo del péndulo (hombro-muñeca)", ylabel="[°]")
        ejes[1].plot(t, val("angulo_codo_deg"), color=azul)
        ejes[1].set(title="Flexión del codo (0° = extendido)", ylabel="[°]")
        ejes[2].plot(t, np.hypot(val("vx_muneca_m_s"), val("vz_muneca_m_s")), color=azul)
        ejes[2].set(title="Velocidad de la muñeca", ylabel="[m/s]", xlabel="Tiempo [s]")
        for e in ejes[1:]:
            e.sharex(ejes[0])
        for e in fig.axes:
            e.title.set(fontsize=11, ha="left", position=(0, 1))
        fig.savefig(ruta, dpi=200)
        plt.close(fig)


def procesar_toma(carpeta: Path, inicio: float | None = None, fin: float | None = None, rehacer: bool = False) -> None:
    ruta_meta, ruta_crudo, ruta_csv = carpeta / "meta.json", carpeta / "crudo.csv", carpeta / "procesado.csv"
    if not ruta_meta.exists() or not ruta_crudo.exists():
        raise ErrorToma(f"no hay datos crudos en {carpeta}")
    if ruta_csv.exists() and not rehacer:
        raise ErrorToma(f"{carpeta.name} ya está procesada. Añade --rehacer para repetir el cálculo.")
    meta = json.loads(ruta_meta.read_text(encoding="utf-8"))
    sujeto = meta["captura"]["sujeto"]
    altura_m, brazo_m, antebrazo_m = estimar_longitudes(sujeto)

    crudo = leer_crudo(ruta_crudo)
    t = crudo["tiempo_s"]
    dentro = (t >= (inicio if inicio is not None else t[0])) & (t <= (fin if fin is not None else t[-1]))
    if dentro.sum() < 10:
        raise ErrorToma("el recorte deja menos de 10 fotogramas. Revisa --inicio y --fin.")
    columnas, metricas, avisos = calcular(
        {k: x[dentro] for k, x in crudo.items()}, brazo_m, antebrazo_m, meta["captura"]["brazo"])

    with open(ruta_csv, "w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(CAMPOS)
        for fila in zip(*(columnas[c] for c in CAMPOS)):
            w.writerow([("" if np.isnan(x) else f"{x:.5f}") for x in fila[:-1]] + [int(fila[-1])])
    meta["procesado"] = {
        "recorte_s": [inicio, fin],
        "altura_m": altura_m,
        "hombro_codo_estimado_m": round(brazo_m, 4),
        "codo_muneca_estimado_m": round(antebrazo_m, 4),
        "frecuencia_hz": FS,
        "filtro": f"Butterworth paso bajo {F_CORTE:g} Hz, fase cero",
        **metricas,
        "avisos": avisos,
    }
    guardar_meta(carpeta, meta)
    graficar(columnas, metricas, f"{sujeto.capitalize()}, {carpeta.name.replace('_', ' ')}", carpeta / "grafica.png")

    p = metricas["angulo_pendulo_deg"]
    print(f"[+] {sujeto} {carpeta.name}: {metricas['duracion_s']:.1f} s, péndulo de {p[0]:.0f}° a {p[1]:.0f}°, "
          f"{metricas['oscilaciones']} oscilaciones, {metricas['fotogramas_validos_pct']:.0f} % de fotogramas fiables")
    for a in avisos:
        print(f"[!] {a}")
    if not avisos:
        print("[+] Sin avisos de calidad.")


def resumen() -> None:
    """Tabla con todas las tomas procesadas."""
    print(f"{'sujeto':8}{'toma':9}{'dur [s]':>8}{'fps':>6}{'fiable':>8}{'péndulo [°]':>16}{'codo [°]':>14}{'v máx':>7}{'osc':>5}  avisos")
    for s in SUJETOS:
        for ruta in sorted((DIR_DATOS / s).glob("toma_*/meta.json")):
            m = json.loads(ruta.read_text(encoding="utf-8"))
            q = m.get("procesado")
            if q is None:
                print(f"{s:8}{ruta.parent.name:9}  sin procesar")
                continue
            r = lambda n: f"{q[n][0]:.0f} a {q[n][1]:.0f}"
            print(f"{s:8}{ruta.parent.name:9}{q['duracion_s']:8.1f}{m['captura']['fps_real']:6.0f}"
                  f"{q['fotogramas_validos_pct']:7.0f}%{r('angulo_pendulo_deg'):>16}{r('angulo_codo_deg'):>14}"
                  f"{q['velocidad_muneca_max_m_s']:7.2f}{q['oscilaciones']:5d}  {len(q['avisos'])}")


def main() -> None:
    p = argparse.ArgumentParser(description="Procesa una toma ya grabada.")
    p.add_argument("--sujeto", choices=SUJETOS)
    p.add_argument("--toma", type=int, help="número de toma")
    p.add_argument("--inicio", type=float, help="segundo del vídeo en que empieza lo útil")
    p.add_argument("--fin", type=float, help="segundo del vídeo en que termina lo útil")
    p.add_argument("--rehacer", action="store_true", help="repite el cálculo de una toma ya procesada")
    p.add_argument("--resumen", action="store_true", help="muestra la tabla de todas las tomas")
    args = p.parse_args()
    if args.resumen:
        resumen()
        return
    if args.sujeto is None or args.toma is None:
        p.error("indica --sujeto y --toma, o bien --resumen")
    try:
        procesar_toma(DIR_DATOS / args.sujeto / f"toma_{args.toma:02d}", args.inicio, args.fin, args.rehacer)
    except ErrorToma as e:
        raise SystemExit(f"[-] {e}")


if __name__ == "__main__":
    main()

"""Script de Fusion que pone las cotas del robot y exporta sus datos.

Se ejecuta desde Utilidades > Complementos > Scripts y complementos. Trabaja sobre una
copia de Robot_3GDL.f3d. Si no encuentra interferencias, actualiza parametros.json, los
STEP, el f3d y las imágenes. El resultado queda en actualizar_robot.log.

Fusion trabaja en cm, kg y rad. El hombro y el codo tienen el signo contrario al del modelo.
"""

import csv
import json
import math
import traceback
from pathlib import Path

import adsk.core
import adsk.fusion

AQUI = Path(__file__).resolve().parent
CAD = AQUI.parent
TAREA3 = CAD.parent
REPO = TAREA3.parent

COTAS_MM = {"L1": 420, "L2": 340, "L3": 80}  # L2 + L3 es el segundo eslabón de la Tarea 2
LIMITES_DEG = ((20, 150), (-160, -20), (-60, 60))
HOMBRO_PACIENTE_M = (0.44, 0.92)  # avance y altura
MARGEN_M = 0.05
HOLGURA_MIN_MM = 10.0

COMPONENTES = ("Eslabon0_Base", "Eslabon1_Brazo", "Eslabon2_Antebrazo", "Eslabon3_Empunadura")
UNIONES = (("q1_hombro", -1.0), ("q2_codo", -1.0), ("q3_muneca", 1.0))

lineas = []


def log(texto):
    lineas.append(str(texto))
    (CAD / "actualizar_robot.log").write_text("\n".join(lineas) + "\n", encoding="utf-8")


def inversa(x, z, l1, d3, h0):
    """Codo arriba. x, z: centro de agarre en los ejes del robot [m]."""
    v = z - h0
    c = (x * x + v * v - l1 * l1 - d3 * d3) / (2 * l1 * d3)
    if abs(c) > 1:
        raise RuntimeError(f"Punto fuera de alcance: {x:.3f}, {z:.3f}")
    q2 = -math.acos(c)
    return math.atan2(v, x) - math.atan2(d3 * math.sin(q2), l1 + d3 * math.cos(q2)), q2


def leer_referencia(persona):
    ruta = REPO / "tarea1" / "resultados" / f"referencia_{persona}.csv"
    with open(ruta, encoding="utf-8-sig", newline="") as f:
        return [{k: float(v) for k, v in fila.items()} for fila in csv.DictReader(f)]


def envolvente(puntos):
    """Envolvente convexa de los puntos."""
    puntos = sorted(set(puntos))

    def media(lista):
        salida = []
        for p in lista:
            while len(salida) > 1 and ((salida[-1][0] - salida[-2][0]) * (p[1] - salida[-2][1])
                                       - (salida[-1][1] - salida[-2][1]) * (p[0] - salida[-2][0])) <= 0:
                salida.pop()
            salida.append(p)
        return salida[:-1]
    return media(puntos) + media(puntos[::-1])


def elegir_posturas(l1, d3, h0):
    """Posturas de las dos trayectorias y del borde del volumen de trabajo."""
    posturas = []
    puntos = []
    for persona in ("hombre", "mujer"):
        ref = leer_referencia(persona)
        con_x = [(HOMBRO_PACIENTE_M[0] - f["x_m"], HOMBRO_PACIENTE_M[1] + f["z_m"]) for f in ref]
        puntos += con_x
        q = [inversa(x, z, l1, d3, h0) for x, z in con_x]
        n = len(ref)
        medio = range(int(n * 0.4), int(n * 0.6), max(1, int(n * 0.2 / 12)))
        extremos = []
        for serie in ([a for a, _ in q], [b for _, b in q], [f["q3_rad"] for f in ref], [f["x_m"] for f in ref]):
            extremos += [serie.index(min(serie)), serie.index(max(serie))]
        for i in sorted(set([0, *medio, *extremos])):
            posturas.append((persona, i + 1, ref[i]["tiempo_s"], *con_x[i], *q[i], ref[i]["q3_rad"]))
    casco = envolvente([(round(x, 5), round(z, 5)) for x, z in puntos])
    # Borde dilatado: lados desplazados y arcos en los vértices cada 2 grados
    contorno = []
    for (xa, za), (xb, zb) in zip(casco, casco[1:] + casco[:1]):
        largo = math.hypot(xb - xa, zb - za)
        nx, nz = (zb - za) / largo, -(xb - xa) / largo
        pasos = max(1, int(largo / 0.005))
        contorno += [(xa + (xb - xa) * k / pasos + MARGEN_M * nx, za + (zb - za) * k / pasos + MARGEN_M * nz)
                     for k in range(pasos)]
    for grados in range(0, 360, 2):
        ux, uz = math.cos(math.radians(grados)), math.sin(math.radians(grados))
        xv, zv = max(casco, key=lambda p: p[0] * ux + p[1] * uz)
        contorno.append((xv + MARGEN_M * ux, zv + MARGEN_M * uz))
    xm = sum(p[0] for p in contorno) / len(contorno)
    zm = sum(p[1] for p in contorno) / len(contorno)
    contorno.sort(key=lambda p: math.atan2(p[1] - zm, p[0] - xm))
    qs = [inversa(x, z, l1, d3, h0) for x, z in contorno]
    elegidos = set(range(0, len(contorno), max(1, len(contorno) // 24)))
    for serie in ([a for a, _ in qs], [b for _, b in qs], [p[1] for p in contorno]):
        elegidos |= {serie.index(min(serie)), serie.index(max(serie))}
    for k, i in enumerate(sorted(elegidos)):
        q3 = math.radians(LIMITES_DEG[2][k % 2])
        posturas.append(("contorno", i + 1, 0.0, *contorno[i], *qs[i], q3))
    return posturas


def poner_postura(raiz, q):
    real = []
    for (nombre, signo), angulo in zip(UNIONES, q):
        mov = adsk.fusion.RevoluteJointMotion.cast(raiz.joints.itemByName(nombre).jointMotion)
        mov.rotationValue = signo * angulo
        real.append(signo * mov.rotationValue + 0.0)
    adsk.doEvents()
    return real


def densidad(material):
    for p in material.materialProperties:
        if p.id == "structural_Density":
            return p.value
    raise RuntimeError(f"{material.name} no tiene densidad.")


def propiedades(entidad):
    """Masa, volumen, centro de masas y tensor central en ejes locales, en SI."""
    f = entidad.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy)
    m = f.mass
    c = [f.centerOfMass.x / 100, f.centerOfMass.y / 100, f.centerOfMass.z / 100]
    _, xx, yy, zz, xy, yz, xz = f.getXYZMomentsOfInertia()
    io = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
    c2 = sum(a * a for a in c)
    ic = [[io[i][j] * 1e-4 - m * ((c2 if i == j else 0) - c[i] * c[j]) for j in range(3)] for i in range(3)]
    limpio = lambda v: 0.0 if abs(v) < 1e-10 else v
    return {"masa_kg": m, "volumen_m3": f.volume * 1e-6, "cdm_m": [limpio(a) for a in c],
            "I_cdm_kgm2": [[limpio(a) for a in fila] for fila in ic]}


def a_global(ocurrencia, p_m):
    p = adsk.core.Point3D.create(*(a * 100 for a in p_m))
    p.transformBy(ocurrencia.transform2)
    return (p.x / 100, p.y / 100, p.z / 100)


def imagen(app, destino, direccion, ancho, alto):
    vista = app.activeViewport
    camara = vista.camera
    camara.isSmoothTransition = False
    camara.cameraType = adsk.core.CameraTypes.OrthographicCameraType
    camara.target = adsk.core.Point3D.create(0, 0, 0)
    camara.eye = adsk.core.Point3D.create(*(200 * a for a in direccion))
    camara.upVector = adsk.core.Vector3D.create(0, 0, 1)
    vista.camera = camara
    vista.fit()
    adsk.doEvents()
    vista.refresh()
    op = adsk.core.SaveImageFileOptions.create(str(destino))
    op.width, op.height = ancho, alto
    op.isBackgroundTransparent = True
    op.isAntiAliased = True
    if not vista.saveAsImageFileWithOptions(op):
        raise RuntimeError(f"No se pudo guardar {destino}")


def trabajar(app):
    log(f"Fusion {app.version}")
    gestor = app.importManager
    doc = gestor.importToNewDocument(gestor.createFusionArchiveImportOptions(str(CAD / "Robot_3GDL.f3d")))
    doc.activate()
    adsk.doEvents()
    diseno = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
    raiz = diseno.rootComponent
    par = diseno.userParameters
    if par.itemByName("e3_soporte_t") is None:
        raise RuntimeError("El f3d no es el modelo con la escuadra inferior.")

    # Cotas y límites
    for nombre, mm in COTAS_MM.items():
        par.itemByName(nombre).expression = f"{mm} mm"
    diseno.computeAll()
    malas = []
    for i in range(diseno.timeline.count):
        hito = diseno.timeline.item(i)
        if hito.healthState == adsk.fusion.FeatureHealthStates.ErrorFeatureHealthState:
            malas.append(f"{hito.name}: {hito.errorOrWarningMessage}")
    if malas:
        raise RuntimeError("Operaciones con error: " + "; ".join(malas))
    for (nombre, signo), (a, b) in zip(UNIONES, LIMITES_DEG):
        lim = adsk.fusion.RevoluteJointMotion.cast(raiz.joints.itemByName(nombre).jointMotion).rotationLimits
        lim.isMinimumValueEnabled = False
        lim.isMaximumValueEnabled = False
        lim.minimumValue = math.radians(min(signo * a, signo * b))
        lim.maximumValue = math.radians(max(signo * a, signo * b))
        lim.isMinimumValueEnabled = True
        lim.isMaximumValueEnabled = True

    mm = {}
    for i in range(par.count):
        p = par.item(i)
        if p.unit == "mm":
            mm[p.name] = round(p.value * 10, 6)
    l1, d3, h0 = mm["L1"] / 1000, (mm["L2"] + mm["L3"]) / 1000, mm["h0"] / 1000
    log("Cotas: " + ", ".join(f"{k} = {mm[k]:g} mm" for k in ("h0", "L1", "L2", "L3", "a3")))

    ocu = {o.component.name: o for o in (raiz.occurrences.item(i) for i in range(raiz.occurrences.count))}
    ocu = [ocu[n] for n in COMPONENTES]

    # Masas e inercias
    datos = {}
    for k, o in enumerate(ocu):
        comp = o.component
        bloque = {"componente": comp.name, **propiedades(comp), "solidos": {}}
        for i in range(comp.bRepBodies.count):
            c = comp.bRepBodies.item(i)
            bloque["solidos"][c.name] = {**propiedades(c), "material": c.material.name,
                                         "densidad_kg_m3": densidad(c.material)}
        datos[f"E{k}"] = bloque
        log(f"{comp.name}: {bloque['masa_kg']:.4f} kg, CdM {[round(1000 * a, 3) for a in bloque['cdm_m']]} mm")

    # Posturas
    cuerpos = [[o.bRepBodies.item(i) for i in range(o.bRepBodies.count)] for o in ocu]
    todos = adsk.core.ObjectCollection.create()
    for grupo in cuerpos:
        for c in grupo:
            todos.add(c)
    log(f"Sólidos comprobados: {todos.count}")
    parejas = {"empunadura_base": (3, 0), "empunadura_brazo": (3, 1), "antebrazo_base": (2, 0)}
    holgura = {k: (1e9, None) for k in parejas}
    altura_min = (1e9, None)
    filas = []
    for origen, muestra, t, x, z, *q in elegir_posturas(l1, d3, h0):
        real = poner_postura(raiz, q)
        pe = a_global(ocu[3], (mm["L3"] / 1000, 0, 0))
        fk = (l1 * math.cos(real[0]) + d3 * math.cos(real[0] + real[1]),
              h0 + l1 * math.sin(real[0]) + d3 * math.sin(real[0] + real[1]))
        dif = 1000 * math.hypot(pe[0] - x, pe[2] - z)
        err_fk = 1000 * math.hypot(pe[0] - fk[0], pe[2] - fk[1])
        err_cdm = 0.0
        for k, o in enumerate(ocu):
            g = o.getPhysicalProperties(adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy).centerOfMass
            e = a_global(o, datos[f"E{k}"]["cdm_m"])
            err_cdm = max(err_cdm, 1000 * math.dist(e, (g.x / 100, g.y / 100, g.z / 100)))
        choques = diseno.analyzeInterference(diseno.createInterferenceInput(todos))
        grados = [round(math.degrees(a), 1) for a in real]
        for i in range(choques.count):
            c = choques.item(i)
            log(f"INTERFERENCIA {origen} {grados}: {c.entityOne.name} - {c.entityTwo.name}, "
                f"{c.interferenceBody.volume * 1000:.1f} mm3")
        for clave, (a, b) in parejas.items():
            for ca in cuerpos[a]:
                for cb in cuerpos[b]:
                    d = 10 * app.measureManager.measureMinimumDistance(ca, cb).value
                    if d < holgura[clave][0]:
                        holgura[clave] = (d, [origen, *grados])
        baja = min(10 * c.boundingBox.minPoint.z for c in cuerpos[3])
        if baja < altura_min[0]:
            altura_min = (baja, [origen, *grados])
        filas.append([origen, muestra, t, *grados, dif, err_cdm, err_fk, choques.count])
    n_choques = sum(f[-1] for f in filas)
    log(f"Posturas: {len(filas)}; con interferencias: {sum(1 for f in filas if f[-1])}")
    log("Diferencia máxima con la referencia: "
        + ", ".join(f"{o} {max(f[6] for f in filas if f[0] == o):.3f} mm" for o in ("hombre", "mujer", "contorno")))
    log(f"Error máximo: CdM {max(f[7] for f in filas):.2g} mm; cinemática directa {max(f[8] for f in filas):.2g} mm")
    for clave, (d, donde) in holgura.items():
        log(f"Holgura {clave}: {d:.1f} mm en {donde}")
    log(f"Altura mínima de la empuñadura sobre el suelo: {altura_min[0]:.1f} mm en {altura_min[1]}")

    if n_choques:
        raise RuntimeError("Hay interferencias. No se ha exportado nada.")
    if min(d for d, _ in holgura.values()) < HOLGURA_MIN_MM:
        raise RuntimeError("Holgura insuficiente. No se ha exportado nada.")
    if max(f[7] for f in filas) > 1e-3 or max(f[8] for f in filas) > 1e-3 or max(f[6] for f in filas) > 1.5:
        raise RuntimeError("La cinemática del CAD no coincide con la Tarea 2. No se ha exportado nada.")

    # Exportación, en la postura inicial
    ini = leer_referencia("hombre")[0]
    q0 = inversa(HOMBRO_PACIENTE_M[0] - ini["x_m"], HOMBRO_PACIENTE_M[1] + ini["z_m"], l1, d3, h0)
    poner_postura(raiz, (*q0, 0.0))
    exporta = diseno.exportManager
    for comp in (o.component for o in ocu):
        exporta.execute(exporta.createSTEPExportOptions(str(CAD / f"{comp.name}.step"), comp))
    exporta.execute(exporta.createSTEPExportOptions(str(CAD / "Robot_3GDL.step"), raiz))
    exporta.execute(exporta.createFusionArchiveExportOptions(str(CAD / "Robot_3GDL.f3d"), raiz))

    ruta = TAREA3 / "parametros.json"
    antes = json.loads(ruta.read_text(encoding="utf-8"))
    y1 = ocu[1].transform2.translation.y / 100
    y2 = ocu[2].transform2.translation.y / 100
    antes.update({
        "fuente": f"Autodesk Fusion {app.version}; Robot_3GDL.f3d, exportado con cad/actualizar_robot. "
                  "Precisión VeryHigh. Cotas en mm. Propiedades físicas en SI.",
        "cotas_mm": mm,
        "limites_deg": [list(map(float, par_)) for par_ in LIMITES_DEG],
        "masa_total_sin_paciente_kg": sum(b["masa_kg"] for b in datos.values()),
        "componentes": datos,
        "montaje": {"hombro_paciente_m": [HOMBRO_PACIENTE_M[0], round(y2, 9), HOMBRO_PACIENTE_M[1]],
                    "y_E1_m": round(y1, 9), "y_E2_m": round(y2, 9),
                    "nota": "El paciente mira a -X. +Z vertical. Avance y altura de la Tarea 2."},
        "comprobacion_CAD": {
            "metodo": "Fusion: interferencia entre los nueve sólidos, sin caras coincidentes. Contorno: borde del "
                      "volumen de trabajo con 50 mm de margen y la muñeca en sus topes. Muestras desde 1. "
                      "Ángulos aplicados por Fusion, redondeados a 0.1 grados.",
            "columnas": ["origen", "muestra", "t_s", "q1_deg", "q2_deg", "q3_deg", "dif_referencia_mm",
                         "error_cdm_max_mm", "error_centro_mango_mm", "interferencias"],
            "posturas": filas,
            "numero_posturas": len(filas),
            "holguras_mm": {k: {"minima": d, "postura": donde} for k, (d, donde) in holgura.items()},
            "altura_min_empunadura_mm": altura_min[0]},
    })
    ruta.write_text(json.dumps(antes, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    log("Exportados parametros.json, STEP y f3d.")

    # Imágenes
    carpeta = CAD / "imagenes"
    carpeta.mkdir(exist_ok=True)
    for comp in [raiz] + [o.component for o in ocu]:
        for carpeta_visible in ("isJointsFolderLightBulbOn", "isOriginFolderLightBulbOn",
                                "isJointOriginsFolderLightBulbOn", "isSketchFolderLightBulbOn",
                                "isConstructionFolderLightBulbOn"):
            try:
                setattr(comp, carpeta_visible, False)
            except Exception:
                pass
    app.activeViewport.visualStyle = adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
    ref = leer_referencia("hombre")
    xs = [f["x_m"] for f in ref]
    for nombre, i in (("inicial", 0), ("delante", xs.index(max(xs))), ("atras", xs.index(min(xs)))):
        f = ref[i]
        q = inversa(HOMBRO_PACIENTE_M[0] - f["x_m"], HOMBRO_PACIENTE_M[1] + f["z_m"], l1, d3, h0)
        poner_postura(raiz, (*q, f["q3_rad"]))
        imagen(app, carpeta / f"conjunto_{nombre}.png", (0.35, -1.0, 0.40), 1600, 1400)
    poner_postura(raiz, (math.radians(90), math.radians(-90), 0.0))
    vistas = ((0.35, -1.0, 0.45), (0.9, -1.0, 0.35), (0.55, -1.0, 0.45), (-0.55, -1.0, 0.30))
    for o, direccion in zip(ocu, vistas):
        for otra in ocu:
            otra.isLightBulbOn = otra == o
        imagen(app, carpeta / f"{o.component.name}.png", direccion, 1600, 1100)
    for o in ocu:
        o.isLightBulbOn = True
    poner_postura(raiz, (*q0, 0.0))
    log("Imágenes guardadas.")
    log("CORRECTO")


def run(_contexto):
    app = adsk.core.Application.get()
    lineas.clear()
    try:
        trabajar(app)
    except Exception:
        log("FALLO\n" + traceback.format_exc())
    app.userInterface.messageBox("\n".join(lineas[-14:]), "Robot de rehabilitación")

# Tarea 4 · Dimensionado de actuadores

Selección y verificación comercial de los conjuntos **motor maxon (EC flat / ECX FLAT) + reductor Harmonic Drive CSD-2UH** (bus unificado a **48 V**) a partir de las series dinámicas de la Tarea 3 ([`dinamica_hombre.csv`](../tarea3/resultados/dinamica_hombre.csv), [`dinamica_mujer.csv`](../tarea3/resultados/dinamica_mujer.csv) y [`resumen.json`](../tarea3/resultados/resumen.json)).

## Qué hay en cada sitio

| Archivo | Contenido |
|---|---|
| [`catalogo_actuadores.m`](catalogo_actuadores.m) | Criterios definitivos (`FS = 1.5`, `F_esp = 25 N`, muñeca `1.7 / 3.5 N·m`, driver `3·I_nom`) y datos oficiales de catálogo de motores y reductores |
| [`ejecutar_tarea4.m`](ejecutar_tarea4.m) | Comprueba los requisitos de diseño del Paso 1 y las series completas con inercia de rotor + generador de ondas, verifica tensiones, velocidades, encaje y masas CAD, y genera salidas y figuras |
| [`resultados/`](resultados) | Series por motor ([hombre](resultados/actuadores_hombre.csv) y [mujer](resultados/actuadores_mujer.csv)) y [resumen](resultados/resumen.json) con parámetros para Tareas 5 y 6 |

## Cómo ejecutar

En MATLAB, desde la raíz del repositorio:

```matlab
addpath('tarea4')
[resumen, series] = ejecutar_tarea4();
```

No requiere toolboxes adicionales. Genera:

- `memoria/figuras/t4_par_velocidad.pdf`: puntos de trabajo de hombre, mujer, RMS de diseño y pico con espasticidad sobre la curva par–velocidad de cada motor (todos a 48 V).
- `memoria/figuras/t4_margenes.pdf`: factores de seguridad reales (con inercia de rotor y reductor) frente al objetivo `FS = 1.5`.
- `memoria/generado/tarea4.tex`: macros LaTeX (`\Tc*`) listas para incluir en `memoria/section/tarea4.tex`.

## Conjuntos seleccionados (bus unificado a 48 V)

| Articulación | Motor (maxon, 48 V) | Reductor (Harmonic Drive) | $n$ | Masa [kg] | Estado / precio motor |
|---|---|---|---:|---:|---|
| Hombro (`q1`) | EC 90 flat 260 W (`500267`) | CSD-25-100-2UH | 100 | 2.185 | Activo — 276,73 € |
| Codo (`q2`) | EC 60 flat 150 W (`647695`*) | CSD-20-100-2UH | 100 | 1.015 | Activo — 151,78 € |
| Muñeca (`q3`) | ECX FLAT 32 S 65 W (`ECXA32SZF50E6ILACO1Y409A`**) | CSD-14-50-2UH | 50 | 0.409 | Activo (config.) — 158,94 € |

*\* Se sustituye la referencia `647694` (24 V) de la Tabla 9 de la memoria por su variante hermana `647695` (48 V): idéntica geometría, masa (365 g) e inercia de rotor (810 g·cm²), con mayor par continuo (0.441 frente a 0.405 N·m) y la mitad de corriente, permitiendo alimentar los tres ejes con una única fuente de 48 V.*

*\*\* Se sustituye la referencia `402687` (`EC 45 flat 70 W`, NRND y sobredimensionada) de la Tabla 9 por el motor activo y plano `ECX FLAT 32 S High Torque` (65 W, 48 V, `ECXA32SZF50E6ILACO1Y409A`, 59 g, 24.4 g·cm²). Se mantiene el reductor `CSD-14-50-2UH` por su momento de vuelco admisible ($M_c = 41\text{ N}\cdot\text{m}$). La masa de la muñeca baja 82 g respecto al CAD (`0.491 kg`), por lo que la dinámica de la Tarea 3 sigue siendo válida del lado de la seguridad (~1.3 % menos de par gravitatorio en hombro y codo).*

## Criterios de diseño

- Factor de seguridad nominal: `FS = 1.5` (+50 % sobre el peor caso entre hombre y mujer de la Tabla 12).
- Fuerza pico de espasticidad en plano sagital: `F_esp = 25 N` (+19.4 N·m en hombro y +10.5 N·m en codo).
- Muñeca (`q3`, criterio biomecánico): `1.7 N·m` nominal continuo y `3.5 N·m` pico.
- El **reductor** se verifica con el par de carga en su eje de **salida** (sin inercia de rotor ni generador de ondas, que están en la entrada y no atraviesan el flexspline).
- El **motor** se verifica en el eje de **entrada** con rendimiento conservador `eta = 0.75`, inercia conjunta `J_act = J_m + J_red` y corriente en vacío `I_0` (`0.278`, `0.224` y `0.0962 A`).
- Límite de corriente pico del controlador: `3.0 * I_nom`.

## Datos para las siguientes tareas

En `resultados/resumen.json`, el campo `para_simscape_control` exporta para cada eje: `n`, `eta`, `I_rotor_kgm2`, `I_red_kgm2`, `I_act_kgm2`, `Mm_art_kgm2` (`5.342`, `0.900`, `0.0113 kg·m²`), `k_T_Nm_A`, `k_E_V_s_rad`, `R_Ohm`, `L_H`, `V_nom_V` (48 V), `I_nom_A`, `I_pico_driver_A`, `tau_sat_driver_art_Nm`, `tau_sat_art_Nm` y `w_max_motor_rpm`.

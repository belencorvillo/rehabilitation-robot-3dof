# Tarea 1

Convierte las tomas elegidas de cada persona en la trayectoria de referencia, el volumen de trabajo, los requisitos y la sección de la memoria.

```powershell
& "$HOME\venvs\captura\Scripts\python.exe" tarea1\tarea1.py --pdf
```

Ejecútalo desde la raíz del repositorio. Usa el mismo entorno que `captura/` y, para el PDF, MiKTeX o TeX Live. Cierra `memoria.pdf` antes.

## Decisiones (`config.json`)

| Campo | Significado |
|---|---|
| `tomas_hombre`, `tomas_mujer` | Lista de tomas elegidas. Se promedian todos sus ciclos |
| `fuente` | `ambos` (media), `hombre` o `mujer` |
| `anchura_max_m` | Barrido horizontal máximo. 0,60 m es el límite superior de la guía de la AAOS |
| `factor_periodo` | 1 = ritmo capturado, 2 = el doble de lento |
| `ciclos` | Ciclos a amplitud plena, sin contar arranque y parada |
| `q3_delante_deg`, `q3_atras_deg` | Giro de la empuñadura en cada extremo. 0° con la palma paralela a la pierna, positivo en sentido horario mirando del hombro a la mano. La cámara no lo mide |
| `margen_m` | Margen del volumen de trabajo |

Tras cambiar algo, vuelve a ejecutar el comando. Se actualizan las cifras, las tablas y las figuras. El texto de `memoria/section/tarea1.tex` se edita a mano: **repasa que siga encajando con los números**.

## Resultados para las demás tareas

- `resultados/referencia_hombre.csv` y `referencia_mujer.csv`: posición, velocidad y aceleración de la empuñadura y giro `q3`, cada 5 ms, respecto al hombro del paciente.
- `resultados/resumen.json`: posturas, requisitos y volumen.

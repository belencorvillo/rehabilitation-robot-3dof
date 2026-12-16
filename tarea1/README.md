# Tarea 1

Convierte las dos tomas elegidas en la trayectoria de referencia, el volumen de trabajo, los requisitos y la sección de la memoria.

```powershell
& "$HOME\venvs\captura\Scripts\python.exe" tarea1\tarea1.py --pdf
```

Ejecútalo desde la raíz del repositorio. Usa el mismo entorno que `captura/` y, para el PDF, MiKTeX o TeX Live. Cierra `memoria.pdf` antes.

## Decisiones (`config.json`)

| Campo | Significado |
|---|---|
| `toma_hombre`, `toma_mujer` | Tomas elegidas |
| `fuente` | `ambos` (media), `hombre` o `mujer` |
| `anchura_max_m` | Barrido horizontal máximo. 0,60 m es el límite superior de la guía de la AAOS |
| `factor_periodo` | 1 = ritmo capturado, 2 = el doble de lento |
| `ciclos` | Ciclos a amplitud plena, sin contar arranque y parada |
| `pronosupinacion_deg` | Amplitud de giro de la empuñadura. La cámara no la mide |
| `margen_m` | Margen del volumen de trabajo |

Tras cambiar algo, vuelve a ejecutar el comando. Se actualizan las cifras, las tablas y las figuras. El texto de `memoria/section/tarea1.tex` se edita a mano: **repasa que siga encajando con los números**.

## Resultados para las demás tareas

- `resultados/referencia_hombre.csv` y `referencia_mujer.csv`: posición, velocidad y aceleración de la empuñadura cada 5 ms, respecto al hombro del paciente.
- `resultados/resumen.json`: posturas, requisitos y volumen.

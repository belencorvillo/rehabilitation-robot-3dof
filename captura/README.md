# Captura de las trayectorias

Graba el péndulo de Codman de un hombre y una mujer y obtiene la trayectoria de hombro, codo y muñeca en el plano sagital. El procesado es idéntico para los dos.

## Instalación (una vez por ordenador)

Probado con Python 3.14; el entorno antiguo con 3.10 no sirve. El entorno se crea fuera del repositorio.

Windows (PowerShell), desde la carpeta `captura`:

```powershell
python -m venv "$HOME\venvs\captura"
$py = "$HOME\venvs\captura\Scripts\python.exe"
& $py -m pip install -r requirements.txt
```

Linux: `python3 -m venv ~/venvs/captura` y usa `~/venvs/captura/bin/python` donde aquí pone `& $py`.

La primera captura descarga los modelos de MediaPipe (unos 36 MB), así que hace falta internet.

Cada vez que abras una terminal nueva, entra en `captura` y define la variable:

```powershell
$py = "$HOME\venvs\captura\Scripts\python.exe"
```

## Plan para la reunión

### 1. Preparar (15 min)

- [ ] Decidir el gesto: qué brazo, dónde empieza y acaba, y si hay flexión de codo. **Las dos personas hacen lo mismo.**
- [ ] Preguntar a cada persona su **altura y su masa**. No hay que medir el brazo: sus longitudes se estiman con la altura (hombro-codo = 0,186·altura; codo-muñeca = 0,146·altura).
- [ ] Rellenar `sujetos.json` con esos datos. Los decimales van con punto: `172.5`.
- [ ] Ropa ajustada y brazo descubierto, de un color que contraste con el fondo.

### 2. Colocar la cámara (10 min)

- [ ] Cámara fija, nivelada y a la altura del codo, a unos 2-3 m, **perpendicular al plano en que se mueve el brazo**.
- [ ] Se ve a la persona **entera, cabeza y pies incluidos**, y el brazo no se sale al balancearse. Si se corta, la detección falla.
- [ ] El brazo que se mueve es el más cercano a la cámara y nada lo tapa.
- [ ] Mucha luz. Con poca luz la cámara baja de fotogramas y el brazo sale borroso.

### 3. Toma de prueba (5 min)

- [ ] Grabar 5 segundos y abrir `video_dibujos.mp4`. Si los puntos no siguen al brazo, corregir antes de continuar.

### 4. Tomas buenas (20 min)

- [ ] Tres tomas por persona. En cada una: 2 s quieto, 5 o más oscilaciones a ritmo cómodo y 2 s quieto. El hombro se mueve lo mínimo.
- [ ] Mirar los avisos `[!]` al acabar cada toma y repetir si hace falta.

### 5. Elegir y cerrar (15 min)

- [ ] `& $py procesar.py --resumen` y mirar cada `grafica.png`.
- [ ] Recortar el principio y el final de las tomas elegidas.
- [ ] Acordar **las tomas buenas de cada persona** y anotarlo aquí:

| Sujeto | Tomas elegidas | Motivo |
|---|---|---|
| Hombre | `toma_02`, `toma_03`, `toma_05` | Detección correcta en toda la toma |
| Mujer | `toma_12`, `toma_13`, `toma_14` | Detección correcta. La 14 se recorta en el segundo 11.9 (`--fin 11.9`) |

- [ ] Subir esas tomas al repositorio.

### 6. Tarea 1

Las tomas y las decisiones van en `tarea1/config.json`. Ver [`tarea1/README.md`](../tarea1/README.md).

## Uso

Grabar. `G` empieza y termina, `Q` sale:

```powershell
& $py capturar.py --sujeto hombre
& $py capturar.py --sujeto mujer
```

| Opción | Para qué |
|---|---|
| `--video ruta.mp4` | Usa un vídeo del móvil o el vídeo limpio de otra toma, en lugar de la cámara |
| `--brazo izquierdo` | Si se mueve el izquierdo (por defecto, el derecho) |
| `--cam 1` | Si se abre la cámara equivocada |
| `--espejo` | Solo si la cámara entrega la imagen en espejo: al levantar la mano derecha se ve como la izquierda |
| `--nota "texto"` | Guarda un comentario con la toma |

Recortar una toma, del segundo 2 al 14 del vídeo:

```powershell
& $py procesar.py --sujeto hombre --toma 1 --inicio 2 --fin 14 --rehacer
```

## Qué guarda cada toma

Cada captura crea una carpeta nueva `datos/<sujeto>/toma_NN`. Ninguna toma se sobrescribe.

| Archivo | Contenido |
|---|---|
| `video_limpio.mp4` | Vídeo original, sin dibujos |
| `video_dibujos.mp4` | El mismo vídeo con el brazo y la estela, para la presentación |
| `tiempos.csv` | Instante real de cada fotograma |
| `crudo.csv` | Píxeles detectados, sin filtrar. No se modifica nunca |
| `procesado.csv` | Trayectoria en metros, ángulos, velocidades y aceleraciones a 100 Hz |
| `grafica.png` | Resumen visual |
| `meta.json` | Altura, longitudes estimadas, detector, fps, filtro, rangos y avisos de calidad |

`--rehacer` solo recalcula `procesado.csv`, `grafica.png` y su parte de `meta.json`.

## Convenio de `procesado.csv`

- X hacia delante de la persona, Z hacia arriba, en metros. El origen es la posición mediana del hombro.
- `angulo_pendulo_deg`: recta hombro-muñeca respecto a la vertical. `angulo_brazo_deg`: recta hombro-codo. 0° es colgando y positivo hacia delante.
- `angulo_codo_deg`: flexión, con 0° en extensión completa.
- `angulo_mano_deg`: mano respecto al antebrazo en el plano de la imagen, solo orientativo.
- `valido = 0`: hueco sin datos de más de 0,2 s rellenado por interpolación. No usar esas muestras.

Filtro: Butterworth paso bajo de 5 Hz con fase cero.

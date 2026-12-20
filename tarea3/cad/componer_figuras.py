"""Compone las figuras del CAD de la memoria con las imágenes que exporta Fusion.

Uso (desde la raíz del repositorio): python tarea3/cad/componer_figuras.py
"""
from pathlib import Path
from PIL import Image

AQUI = Path(__file__).resolve().parent
ORIGEN = AQUI / "imagenes"
DESTINO = AQUI.parents[1] / "memoria" / "figuras"
HUECO = 70
ANCHO_PLACA = 800


def leer(nombre):
    return Image.open(ORIGEN / nombre).convert("RGBA")


def en_blanco(imagen):
    fondo = Image.new("RGBA", imagen.size, "white")
    return Image.alpha_composite(fondo, imagen).convert("RGB")


# Fusion ajusta el zoom en cada vista. Se igualan con el ancho de la placa base
vistas = [leer(f"conjunto_{n}.png") for n in ("inicial", "delante", "atras")]
recortes = []
for vista in vistas:
    vista = vista.crop(vista.getchannel("A").getbbox())
    placa = vista.crop((0, int(0.80 * vista.height), vista.width, vista.height)).getchannel("A").getbbox()
    escala = ANCHO_PLACA / (placa[2] - placa[0])
    recortes.append(en_blanco(vista.resize((round(vista.width * escala), round(vista.height * escala)),
                                           Image.LANCZOS)))
ancho = sum(r.width for r in recortes) + HUECO * (len(recortes) - 1)
alto = max(r.height for r in recortes)
figura = Image.new("RGB", (ancho, alto), "white")
x = 0
for recorte in recortes:
    figura.paste(recorte, (x, alto - recorte.height))
    x += recorte.width + HUECO
figura.save(DESTINO / "t3_cad.png", optimize=True)

# Mismo tamaño para las cuatro piezas
piezas = {"base": "Eslabon0_Base", "brazo": "Eslabon1_Brazo",
          "antebrazo": "Eslabon2_Antebrazo", "empunadura": "Eslabon3_Empunadura"}
for nombre, archivo in piezas.items():
    pieza = leer(f"{archivo}.png")
    pieza = en_blanco(pieza.crop(pieza.getchannel("A").getbbox()))
    pieza.thumbnail((1000, 560))
    lienzo = Image.new("RGB", (1040, 600), "white")
    lienzo.paste(pieza, ((1040 - pieza.width) // 2, (600 - pieza.height) // 2))
    lienzo.save(DESTINO / f"t3_{nombre}.png", optimize=True)
print("Figuras guardadas en", DESTINO)


from pathlib import Path
import trimesh

# Carpetas del proyecto
ORIGEN = Path("STL_originales")
DESTINO = Path("data/modelos")

DESTINO.mkdir(parents=True, exist_ok=True)

# Identificar archivos STL
archivos = sorted(
    p for p in ORIGEN.iterdir()
    if p.suffix.lower() == ".stl"
)

if not archivos:
    raise RuntimeError("No se encontraron archivos STL")

# Clasificacion de componentes
def clasificar(nombre):
    n = nombre.lower()

    if "rack.stp" in n or "biro.stp" in n:
        return "eje_z"

    if "mg_996r.stp-2" in n:
        if "acople" in n or "eje.stp" in n:
            return "brazo2"
        return "brazo1"

    if "mg_996r.stp-1" in n:
        if "acople" in n or "eje.stp" in n:
            return "brazo1"
        return "base"

    if "link1.stp" in n:
        return "brazo1"

    if "link2_mg995" in n:
        return "brazo2"

    if "assieme_rack_pinion_03" in n:
        return "brazo2"

    if "m2,5" in n:
        return "brazo2"

    if "m3 x 12" in n:
        if any(
            f"x 12.stp-{i}.stl" in n
            for i in [6, 7, 8, 9]
        ):
            return "brazo1"
        return "base"

    return "base"


grupos = {
    "base": [],
    "brazo1": [],
    "brazo2": [],
    "eje_z": []
}

# Presupuesto de triangulos por grupo
limites = {
    "base": 3500,
    "brazo1": 3500,
    "brazo2": 4500,
    "eje_z": 1500
}

total_original = sum(
    p.stat().st_size for p in archivos
)

print("=" * 50)
print("OPTIMIZACION ROBOT SCARA")
print("=" * 50)
print("Archivos encontrados:", len(archivos))

# Cargar y clasificar
for archivo in archivos:
    malla = trimesh.load_mesh(
        archivo,
        process=True
    )

    grupo = clasificar(archivo.name)
    grupos[grupo].append(malla)

    print(
        grupo,
        "|",
        len(malla.faces),
        "triangulos"
    )

# Unir y optimizar cada grupo
total_final = 0

for nombre, mallas in grupos.items():

    if not mallas:
        print("Grupo vacio:", nombre)
        continue

    modelo = trimesh.util.concatenate(mallas)

    caras_originales = len(modelo.faces)

    if caras_originales > limites[nombre]:
        modelo = modelo.simplify_quadric_decimation(
            face_count=limites[nombre]
        )

    salida = DESTINO / f"{nombre}.stl"

    modelo.export(salida)

    peso = salida.stat().st_size
    total_final += peso

    print("-" * 50)
    print("Modelo:", nombre)
    print("Triangulos originales:", caras_originales)
    print("Triangulos finales:", len(modelo.faces))
    print("Tamano KB:", round(peso / 1024, 2))
    print("Guardado:", salida)

print("=" * 50)
print("RESULTADOS FINALES")
print("=" * 50)

print(
    "Tamano original MB:",
    round(total_original / 1000000, 3)
)

print(
    "Tamano optimizado MB:",
    round(total_final / 1000000, 3)
)

reduccion = (
    1 - total_final / total_original
) * 100

print("Reduccion:", round(reduccion, 2), "%")

print("PROCESO TERMINADO")

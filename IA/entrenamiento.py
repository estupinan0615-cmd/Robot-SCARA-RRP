import numpy as np
import pandas as pd
import matplotlib.pyplot as plt

from pathlib import Path
from sklearn.linear_model import LinearRegression
from sklearn.metrics import mean_absolute_error
from sklearn.metrics import mean_squared_error

# ==========================================
# CARPETA DE RESULTADOS
# ==========================================

CARPETA = Path(__file__).resolve().parent

# ==========================================
# POSICIONES REALES DEL ROBOT
# Orden: U6, U5, U7
# ==========================================

HOME = [1500, 1500, 2250]

A1 = [2250, 750, 750]
B1 = [980, 750, 750]

A2 = [2148, 751, 750]
B2 = [1899, 2250, 750]

A3 = [2032, 786, 823]
B3 = [2052, 1983, 1003]

ALTURA_SEGURA = 2250

VELOCIDADES = np.array([20, 25, 25])

PIEZAS = {
    1: (A1, B1),
    2: (A2, B2),
    3: (A3, B3)
}

# ==========================================
# MEDICIONES EXPERIMENTALES
# Tiempo en segundos
# ==========================================

MEDICIONES = {
    "Pieza 1": [
        20.47, 20.50, 20.50, 20.47, 20.50
    ],

    "Pieza 2": [
        20.71, 20.73, 20.72, 20.72, 20.72
    ],

    "Pieza 3": [
        19.39, 19.38, 19.43, 19.40, 19.38
    ],

    "Tres piezas": [
        51.19, 51.19, 51.24, 51.21, 51.17
    ]
}

RUTINAS = {
    "Pieza 1": [1],
    "Pieza 2": [2],
    "Pieza 3": [3],
    "Tres piezas": [1, 2, 3]
}

# ==========================================
# CONSTRUIR TRAYECTORIA
# ==========================================

def construir_trayectoria(piezas):

    actual = HOME.copy()

    desplazamientos = np.zeros(3)

    espera_total = 0.0

    def mover(eje, destino, espera):

        nonlocal espera_total

        desplazamientos[eje] += abs(
            destino - actual[eje]
        )

        actual[eje] = destino

        espera_total += espera

    # HOME inicial

    mover(2, ALTURA_SEGURA, 0.7)
    mover(0, HOME[0], 0.4)
    mover(1, HOME[1], 0.4)

    # Recoger y entregar cada pieza

    for numero in piezas:

        A, B = PIEZAS[numero]

        # Aproximacion a A

        mover(0, A[0], 0.4)
        mover(1, A[1], 0.4)

        # Descenso

        mover(2, A[2], 0.7)

        # Electroiman ON

        espera_total += 1.0

        # Elevacion

        mover(2, ALTURA_SEGURA, 0.7)

        # Traslado hacia B

        mover(0, B[0], 0.4)
        mover(1, B[1], 0.4)

        # Descenso en B

        mover(2, B[2], 0.7)

        # Electroiman OFF

        espera_total += 1.0

        # Elevacion segura

        mover(2, ALTURA_SEGURA, 0.7)

    # Regreso a HOME

    mover(2, ALTURA_SEGURA, 0.7)
    mover(0, HOME[0], 0.4)
    mover(1, HOME[1], 0.4)

    # Tiempo nominal de movimiento
    # Cada incremento PWM ocurre cada 20 ms

    tiempo_movimiento = np.sum(
        desplazamientos / VELOCIDADES
    ) * 0.020

    tiempo_nominal = (
        tiempo_movimiento + espera_total
    )

    return (
        desplazamientos,
        espera_total,
        tiempo_nominal
    )

# ==========================================
# CREAR BASE DE DATOS
# ==========================================

registros = []

for rutina, tiempos in MEDICIONES.items():

    piezas = RUTINAS[rutina]

    desplazamientos, espera, nominal = (
        construir_trayectoria(piezas)
    )

    for prueba, tiempo in enumerate(
        tiempos, start=1
    ):

        registros.append({

            "Rutina": rutina,

            "Prueba": prueba,

            "Piezas": len(piezas),

            "Delta_U6": desplazamientos[0],

            "Delta_U5": desplazamientos[1],

            "Delta_U7": desplazamientos[2],

            "Espera_s": espera,

            "Tiempo_nominal_s": nominal,

            "Tiempo_real_s": tiempo
        })

datos = pd.DataFrame(registros)

datos.to_csv(
    CARPETA / "datos_robot.csv",
    index=False
)

# ==========================================
# MOSTRAR DATOS
# ==========================================

print("\n======================================")
print(" INTELIGENCIA ARTIFICIAL - ROBOT SCARA")
print("======================================")

print("\nDATOS EXPERIMENTALES:\n")

print(datos.to_string(index=False))

# ==========================================
# VARIABLES DEL MODELO
# ==========================================

# Se utiliza una sola variable para evitar
# ajustar demasiados parametros con solo
# cuatro configuraciones de trayectoria.

VARIABLES = ["Tiempo_nominal_s"]

# Cuatro pruebas de cada rutina
# para entrenamiento.

entrenamiento = datos[
    datos["Prueba"] <= 4
].copy()

# Una prueba de cada rutina
# para comprobacion.

validacion = datos[
    datos["Prueba"] == 5
].copy()

X_train = entrenamiento[VARIABLES]

y_train = entrenamiento["Tiempo_real_s"]

X_test = validacion[VARIABLES]

y_test = validacion["Tiempo_real_s"]

# ==========================================
# ENTRENAR REGRESION LINEAL
# ==========================================

modelo = LinearRegression()

modelo.fit(X_train, y_train)

predicciones = modelo.predict(X_test)

# ==========================================
# EVALUAR MODELO
# ==========================================

mae = mean_absolute_error(
    y_test, predicciones
)

rmse = np.sqrt(
    mean_squared_error(
        y_test, predicciones
    )
)

error_porcentual = np.mean(
    np.abs(
        (y_test.to_numpy() - predicciones)
        / y_test.to_numpy()
    )
) * 100

print("\n======================================")
print(" RESULTADOS DEL ENTRENAMIENTO")
print("======================================")

print(
    f"Datos de entrenamiento: "
    f"{len(entrenamiento)}"
)

print(
    f"Datos de comprobacion: "
    f"{len(validacion)}"
)

print(f"MAE: {mae:.6f} s")

print(f"RMSE: {rmse:.6f} s")

print(
    f"Error porcentual medio: "
    f"{error_porcentual:.4f} %"
)

# ==========================================
# COMPARACION REAL VS PREDICCION
# ==========================================

validacion["Prediccion_s"] = predicciones

validacion["Error_s"] = np.abs(
    y_test.to_numpy() - predicciones
)

print("\nCOMPARACION DE RESULTADOS:\n")

print(
    validacion[
        [
            "Rutina",
            "Tiempo_real_s",
            "Prediccion_s",
            "Error_s"
        ]
    ].to_string(index=False)
)

validacion.to_csv(
    CARPETA / "resultados_ia.csv",
    index=False
)

# ==========================================
# EXTRAER PARAMETROS DEL MODELO
# ==========================================

coeficiente = float(modelo.coef_[0])

intercepto = float(modelo.intercept_)

print("\n======================================")
print(" PARAMETROS PARA EL ESP32-S3")
print("======================================")

print(
    f"Coeficiente: {coeficiente:.10f}"
)

print(
    f"Intercepto: {intercepto:.10f}"
)

print("\nECUACION DEL MODELO:\n")

print(
    f"Tiempo = {coeficiente:.10f}"
    f" * Tiempo_nominal"
    f" + ({intercepto:.10f})"
)

# ==========================================
# COMPROBACION ADICIONAL
# ==========================================

_, _, nominal_completo = (
    construir_trayectoria([1, 2, 3])
)

entrada = pd.DataFrame({
    "Tiempo_nominal_s": [nominal_completo]
})

prediccion_completa = float(
    modelo.predict(entrada)[0]
)

tiempo_adicional = 51.219

print("\nRUTINA COMPLETA DE TRES PIEZAS")

print(
    f"Tiempo predicho: "
    f"{prediccion_completa:.3f} s"
)

print(
    f"Tiempo registrado adicional: "
    f"{tiempo_adicional:.3f} s"
)

print(
    f"Error absoluto: "
    f"{abs(prediccion_completa - tiempo_adicional):.3f} s"
)

# ==========================================
# GENERAR MODELO PARA ESP32
# ==========================================

codigo_cpp = f"""#ifndef MODELO_IA_H
#define MODELO_IA_H

// Modelo de regresion lineal
// Entrenado con datos del robot SCARA

constexpr float IA_COEFICIENTE = {coeficiente:.10f}f;

constexpr float IA_INTERCEPTO = {intercepto:.10f}f;

inline float predecirTiempoIA(float tiempoNominal) {{

    float prediccion =
        IA_COEFICIENTE * tiempoNominal
        + IA_INTERCEPTO;

    return prediccion > 0.0f
        ? prediccion
        : 0.0f;
}}

#endif
"""

(CARPETA / "modelo_ia.h").write_text(
    codigo_cpp,
    encoding="utf-8"
)

# ==========================================
# GRAFICA 1: REAL VS PREDICCION
# ==========================================

x = np.arange(len(validacion))

ancho = 0.35

plt.figure(figsize=(10, 6))

plt.bar(
    x - ancho / 2,
    y_test.to_numpy(),
    ancho,
    label="Tiempo registrado",
    color="#202020"
)

plt.bar(
    x + ancho / 2,
    predicciones,
    ancho,
    label="Prediccion IA",
    color="#DC2626"
)

plt.xticks(
    x,
    validacion["Rutina"]
)

plt.ylabel("Tiempo (s)")

plt.title(
    "Robot SCARA - Tiempo registrado vs prediccion IA"
)

plt.legend()

plt.grid(
    axis="y",
    alpha=0.2
)

plt.tight_layout()

plt.savefig(
    CARPETA / "prediccion_vs_real.png",
    dpi=300
)

# ==========================================
# GRAFICA 2: REGRESION LINEAL
# ==========================================

plt.figure(figsize=(10, 6))

plt.scatter(
    X_train["Tiempo_nominal_s"],
    y_train,
    color="#202020",
    label="Entrenamiento"
)

plt.scatter(
    X_test["Tiempo_nominal_s"],
    y_test,
    color="#DC2626",
    marker="x",
    s=100,
    label="Comprobacion"
)

rango = np.linspace(
    datos["Tiempo_nominal_s"].min() - 1,
    datos["Tiempo_nominal_s"].max() + 1,
    100
)

rango_df = pd.DataFrame({
    "Tiempo_nominal_s": rango
})

plt.plot(
    rango,
    modelo.predict(rango_df),
    color="#DC2626",
    label="Modelo de regresion"
)

plt.xlabel("Tiempo nominal calculado (s)")

plt.ylabel("Tiempo registrado (s)")

plt.title(
    "Modelo de inteligencia artificial - SCARA"
)

plt.legend()

plt.grid(alpha=0.2)

plt.tight_layout()

plt.savefig(
    CARPETA / "regresion_lineal.png",
    dpi=300
)

# ==========================================
# FINALIZAR
# ==========================================

print("\n======================================")
print(" ENTRENAMIENTO FINALIZADO")
print("======================================")

print("\nArchivos generados:")

print("1. datos_robot.csv")
print("2. resultados_ia.csv")
print("3. modelo_ia.h")
print("4. prediccion_vs_real.png")
print("5. regresion_lineal.png")

print("\nModelo listo para integrar al ESP32-S3.")

plt.show()
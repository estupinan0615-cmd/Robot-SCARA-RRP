#ifndef MODELO_IA_H
#define MODELO_IA_H

// Modelo de regresion lineal
// Entrenado con datos del robot SCARA

constexpr float IA_COEFICIENTE = 1.1470012522f;

constexpr float IA_INTERCEPTO = 0.1189603120f;

inline float predecirTiempoIA(float tiempoNominal) {

    float prediccion =
        IA_COEFICIENTE * tiempoNominal
        + IA_INTERCEPTO;

    return prediccion > 0.0f
        ? prediccion
        : 0.0f;
}

#endif

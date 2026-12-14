# Robot SCARA RRP — Proyecto Integrador 2026

## Descripción del proyecto

Desarrollo e implementación de un robot manipulador tipo SCARA con configuración RRP de tres grados de libertad, destinado a realizar operaciones automáticas de recogida y colocación de piezas metálicas (Pick & Place).

El proyecto integra diseño mecánico, fabricación mediante impresión 3D, modelado cinemático y dinámico, electrónica personalizada, programación de sistemas embebidos, control de movimiento e inteligencia artificial.

## Información académica

- **Institución:** Instituto Tecnológico Superior de la Región de los Llanos.
- **Carrera:** Ingeniería Mecatrónica.
- **Asignaturas:** Robótica y Sistemas Embebidos.
- **Evento:** Foro de Mecatrónica 2026.
- **Proyecto:** Robot SCARA RRP de tres grados de libertad.

## Integrantes

- Cinthia García García.
- Jacqueline Estupiñán.
- Lenny Yarit Muro Pérez.
- María Fernanda Aguilar Nájera.

## Características técnicas

| Parámetro | Especificación |
|---|---|
| Configuración | RRP |
| Grados de libertad | 3 |
| Primer eslabón | 80 mm |
| Segundo eslabón | 70 mm |
| Carrera vertical | 25 mm |
| Alcance radial máximo teórico | 150 mm |
| Microcontrolador | ESP32-S3 |
| Tarjeta electrónica | PCB personalizada |
| Actuadores rotacionales | 2 servomotores MG996R |
| Actuador vertical | MG90S |
| Transmisión vertical | Piñón y cremallera |
| Efector final | Electroimán P20/15 |
| Alimentación principal | 12 V DC |
| Alimentación de servomotores | 6 V DC |
| Alimentación de control | 5 V DC |
| Material estructural | PLA |
| Relleno de impresión | 15 % |
| Comunicación | WiFi |
| Control | PWM mediante LEDC |
| Posicionamiento | Teach & Playback |
| Inteligencia artificial | Regresión lineal |

## Funcionalidades

- Control manual de las tres articulaciones.
- Comunicación inalámbrica mediante WiFi.
- Interfaz web alojada en el ESP32-S3.
- Almacenamiento de posiciones en memoria no volátil.
- Ejecución automática de operaciones Pick & Place.
- Control de activación y desactivación del electroimán.
- Perfiles progresivos de movimiento.
- Límites de movimiento configurables.
- Supervisión de comunicación.
- Cancelación de rutinas automáticas.
- Registro de tiempos de ejecución.
- Predicción de tiempos mediante inteligencia artificial embebida.

## Tecnologías utilizadas

### Diseño mecánico y electrónico

- SolidWorks.
- EasyEDA.
- Impresión 3D FDM.
- PCB personalizada.

### Programación

- Visual Studio Code.
- PlatformIO.
- Framework Arduino.
- C++.
- HTML.
- CSS.
- JavaScript.

### Inteligencia artificial

- Python.
- NumPy.
- Pandas.
- Scikit-learn.
- Matplotlib.

## Conexiones del ESP32-S3

| Componente | Identificador | GPIO |
|---|---|---|
| Primera articulación MG996R | U6 | 5 |
| Segunda articulación MG996R | U5 | 4 |
| Articulación prismática MG90S | U7 | 6 |
| Electroimán | Etapa de potencia | 7 |

## Estructura del repositorio

    Robot-SCARA-RRP/
    ├── src/
    │   └── main.cpp
    ├── include/
    │   └── modelo_ia.h
    ├── IA/
    │   ├── entrenamiento.py
    │   ├── datos_robot.csv
    │   ├── resultados_ia.csv
    │   ├── modelo_ia.h
    │   ├── prediccion_vs_real.png
    │   └── regresion_lineal.png
    ├── lib/
    ├── test/
    ├── preparar_modelos.py
    ├── platformio.ini
    ├── .gitignore
    └── README.md

## Instalación y configuración

1. Descargar o clonar el repositorio.
2. Instalar Visual Studio Code.
3. Instalar la extensión PlatformIO IDE.
4. Abrir la carpeta del proyecto.
5. Conectar el ESP32-S3 mediante USB.
6. Verificar la configuración del archivo platformio.ini.
7. Compilar el firmware.
8. Cargar el programa al microcontrolador.

Antes de energizar los actuadores, verificar las conexiones, los niveles de alimentación y los límites mecánicos del manipulador.

## Interfaz de control

El ESP32-S3 genera un punto de acceso WiFi denominado:

    SCARA_ESP32

Una vez conectado a la red del robot, ingresar desde un navegador a:

    http://192.168.4.1

La interfaz permite controlar manualmente los actuadores, almacenar posiciones y ejecutar las rutinas automáticas.

## Secuencia automática de funcionamiento

1. Posicionamiento inicial HOME.
2. Desplazamiento hacia la posición de recogida.
3. Descenso del efector final.
4. Activación del electroimán.
5. Elevación de la pieza.
6. Desplazamiento hacia la posición de destino.
7. Descenso del efector final.
8. Desactivación del electroimán.
9. Elevación y retorno.

## Inteligencia artificial embebida

Se implementó un modelo de regresión lineal para estimar el tiempo de ejecución de las rutinas automáticas.

El entrenamiento se realizó mediante Python utilizando veinte registros experimentales sin carga, de los cuales dieciséis fueron utilizados para entrenamiento y cuatro para evaluación.

El modelo obtenido se expresa mediante:

    Tiempo predicho = 1.1470012522 × Tiempo nominal
                     + 0.1189603120

Los coeficientes fueron exportados al archivo modelo_ia.h para realizar la inferencia directamente en el ESP32-S3.

La inteligencia artificial tiene una función predictiva y no modifica directamente las trayectorias del manipulador.

## Resultados experimentales

| Indicador | Resultado |
|---|---|
| Ciclos consecutivos con carga | 10 |
| Ciclos exitosos | 10 |
| Éxito funcional observado | 100 % |
| Tiempo promedio con carga | 21.528 s |
| Tiempo promedio de rutina completa sin carga | 51.20 s |
| Reducción de tiempo de ejecución | 15.52 % |
| MAE del modelo predictivo | 0.103131 s |
| RMSE del modelo predictivo | 0.119492 s |
| MAPE del modelo predictivo | 0.4869 % |
| Consumo eléctrico estimado | 19.57 W |

Los resultados corresponden a las condiciones experimentales evaluadas y no representan una caracterización completa de la capacidad de carga o precisión espacial del manipulador.

## Gráficas de inteligencia artificial

### Comparación entre predicción y tiempo experimental

![Predicción frente a valores reales](IA/prediccion_vs_real.png)

### Modelo de regresión lineal

![Regresión lineal](IA/regresion_lineal.png)

## Limitaciones actuales

- Ausencia de sensores externos de posición.
- Precisión cartesiana no cuantificada experimentalmente.
- Capacidad máxima de carga no determinada.
- Parámetros dinámicos aproximados.
- Capacidad limitada de regulación eléctrica.
- Modelo predictivo entrenado con rutinas conocidas.
- Visor tridimensional pendiente de validación.
- Modelos CAD no incluidos en esta versión pública.

## Propuestas de mejora

- Incorporación de sensores externos de posición.
- Implementación de control cartesiano en lazo cerrado.
- Calibración angular de los servomotores.
- Caracterización experimental de fuerzas e inercias.
- Optimización de la alimentación eléctrica.
- Incorporación de una parada de emergencia física.
- Ampliación del conjunto de datos de inteligencia artificial.
- Validación del visor tridimensional.

## Finalidad académica

Este repositorio constituye una evidencia digital complementaria del proyecto integrador final de Robótica y Sistemas Embebidos.

Su finalidad es documentar el desarrollo del sistema, facilitar la consulta del código fuente y respaldar los resultados presentados durante el Foro de Mecatrónica 2026.

## Estado del proyecto

Prototipo físico funcional presentado durante el Foro de Mecatrónica 2026.

---

**Ingeniería Mecatrónica | Proyecto Integrador SCARA | 2026**

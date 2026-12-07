# TwinRotor-TEC-2026

## Descripción del proyecto

Este proyecto consiste en el diseño, modelado, construcción e implementación de un sistema de control para una plataforma Twin-Rotor de un grado de libertad (1-DOF), desarrollado para el curso de Laboratorio de Control Automático del Instituto Tecnológico de Costa Rica.

La planta está compuesta por una barra pivotada con dos motores brushless ubicados en sus extremos. El movimiento angular de la barra se controla mediante la diferencia de empuje generada por ambos motores.

Se realizó la identificación experimental de la planta mediante MATLAB para obtener un modelo matemático que representara su comportamiento dinámico. Durante las pruebas se identificaron diversas asimetrías, diferencias de empuje entre los motores, efectos de fricción en el pivote y esfuerzos producidos por el cableado, cuya influencia variaba según la posición angular y el sentido de movimiento de la barra.

Debido a estas características, la sintonización del controlador PID requirió un proceso iterativo de simulación, análisis de datos experimentales y pruebas sobre la planta física, con el apoyo de herramientas de inteligencia artificial. Este proceso permitió ajustar las ganancias del controlador e incorporar mecanismos de compensación de fricción, feedforward, integración condicional y anti-windup.

El controlador fue implementado en un ESP32, utilizando un sensor MPU6050 para la medición angular y una Raspberry Pi para la interfaz gráfica, la configuración de parámetros y el registro de datos experimentales.

El funcionamiento del sistema se evaluó mediante pruebas en lazo abierto, seguimiento de referencias angulares y rechazo de perturbaciones externas.

## Características del sistema

- Plataforma Twin-Rotor de un grado de libertad.
- Control de posición angular entre -30° y +30°.
- Controlador PID discreto.
- Compensación de fricción (CF) y prealimentación (FF).
- Anti-windup e integración condicional (IC).
- Rampa de referencia configurable.
- Filtro complementario para la estimación angular.
- Frecuencia de muestreo de 100 Hz.
- Frecuencia PWM de 50 Hz.
- Interfaz gráfica mediante Raspberry Pi.
- Registro de mediciones experimentales en formato CSV.

## Controlador implementado

Las ganancias y compensaciones utilizadas durante las pruebas definitivas corresponden al perfil 204 del controlador R2.

| Parámetro | Valor |
|---|---:|
| Ganancia proporcional (Kp) | 1,45 |
| Ganancia integral (Ki) | 0,70 |
| Ganancia derivativa (Kd) | 1,00 |
| Feedforward | 0,15 µs/° |
| Compensación de fricción | 3 µs |
| Umbral de integración condicional | 2 °/s |
| Rampa de referencia | 10 °/s |
| Periodo de muestreo | 10 ms |
| Acción diferencial máxima | ±30 µs |

## Estructura del repositorio

### MATLAB

Contiene los scripts, modelos, datos experimentales y resultados obtenidos durante las distintas etapas del modelado y diseño del controlador.

| Subcarpeta | Contenido |
|---|---|
| `Identificacion_modelo/` | Identificación experimental de la planta, estimación de parámetros, obtención de funciones de transferencia y modelado de la fricción y del cableado. |
| `Diseno_controlador/` | Diseño, simulación y sintonización de los controladores R1 y R2, barridos de ganancias y evaluación de márgenes de estabilidad. |
| `Analisis_experimental/` | Procesamiento de las mediciones, seguimiento de referencias, rechazo de perturbaciones, indicadores de desempeño y gráficas experimentales. |
| `T7/` | Datos experimentales de la planta sin compensador, procesamiento de las mediciones y archivos preparados para MATLAB. |
| `TwinRotor_Simulink/` | Modelos y simulaciones de la plataforma en MATLAB y Simulink. |
| `Pruebas adicionales/` | Comparaciones entre modelos, ganancias PID, rampas de referencia y condiciones de saturación evaluadas durante el desarrollo. |

### ESP32

Contiene el código fuente del firmware P03B-ID 2.0.4, desarrollado en C++ mediante PlatformIO.

| Archivo o subcarpeta | Contenido |
|---|---|
| `src/` | Programa principal del ESP32. |
| `include/` | Implementación del PID, compensaciones, configuración, actuación de los motores y protocolo de comunicación. |
| `test_host/` | Pruebas de funcionamiento del código. |
| `documentacion_historica/` | Registro de las modificaciones realizadas durante el desarrollo del firmware. |
| `platformio.ini` | Configuración del entorno de compilación. |
| `README.md` | Descripción del firmware, parámetros y funcionamiento del controlador. |

La versión incluida conserva la estructura del controlador R2. Durante las pruebas definitivas se utilizaron versiones posteriores con modificaciones en los límites de actuación y el funcionamiento continuo.

### Raspberry_Pi

La Raspberry Pi se utiliza como interfaz gráfica para configurar el controlador, establecer referencias angulares, visualizar la respuesta de la planta y registrar los datos experimentales.

El control se ejecuta directamente en el ESP32, mientras que la Raspberry Pi se encarga de la comunicación, supervisión y adquisición de registros.

### Fotografias_y_Planos

Contiene las fotografías de la plataforma física y los planos de construcción del sistema mecánico desarrollado en Autodesk Fusion 360.

### Informe

Contiene el informe técnico final del proyecto, donde se desarrolla:

- Construcción y descripción de la planta.
- Identificación experimental y modelado matemático.
- Diseño y sintonización del controlador PID.
- Implementación del sistema de control.
- Validación experimental.
- Comparación del sistema con y sin compensador.
- Análisis de resultados.
- Conclusiones y recomendaciones.

### Inteligencia_Artificial

Contiene una selección de los prompts utilizados durante el proyecto con ChatGPT y Claude Code como apoyo para el modelado, la programación, las simulaciones, el diseño del controlador y la elaboración de la documentación técnica.

## Resultados experimentales

Durante las pruebas definitivas se obtuvieron los siguientes resultados:

| Indicador | Resultado |
|---|---|
| Rango de referencias alcanzadas | −30° a +30° |
| Error medio en régimen estacionario | 0,14° a 0,33° |
| Oscilación residual | 0,21° a 0,40° |
| Tiempo de establecimiento | 18,6 a 35,7 s |
| Margen de fase mínimo | 43,4° |
| Margen de ganancia mínimo | 8,78 dB |
| Recuperaciones completas ante perturbaciones | 19 de 34 eventos |
| Tiempo de recuperación de los eventos completos | 3,4 a 14,0 s |

Se logró regular la posición angular de la plataforma dentro del rango establecido. Sin embargo, el tiempo de establecimiento y el margen de fase mínimo no cumplieron todas las especificaciones de diseño.

Los procedimientos experimentales, las condiciones de evaluación y las limitaciones de estos resultados se detallan en el informe final.

## Herramientas utilizadas

- MATLAB y Simulink.
- Autodesk Fusion 360.
- PlatformIO.
- C/C++.
- Python.
- LaTeX y Overleaf.
- GitHub.
- Milanote.
- ChatGPT y Codex.
- Claude y Claude Code.

## Integrantes

- Valeria Santamaría Vargas.
- Josué Arce Cruz.
- Jeulin Hidalgo Soto.

## Información académica

**Institución:** Instituto Tecnológico de Costa Rica  
**Escuela:** Ingeniería Electrónica  
**Curso:** Laboratorio de Control Automático  
**Grupo:** 50  
**Profesor:** M.Eng.-Ing. Pablo César Rodríguez Vargas  
**Periodo:** II semestre de 2026.

## Enlaces del proyecto

- [Bitácora del proyecto en Milanote](https://app.milanote.com/1WZKJH1k6Srp8k/pide10?p=OuSfhqFhMAW)
- [Video demostrativo del funcionamiento del Twin-Rotor](https://youtu.be/B6hvP8yECq0)

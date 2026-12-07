# TwinRotor-TEC-2026

## Descripción del proyecto

Este proyecto consiste en el diseño, modelado, construcción e implementación de un sistema de control para una plataforma Twin-Rotor de un grado de libertad (1-DOF), desarrollado para el curso de Laboratorio de Control Automático del Instituto Tecnológico de Costa Rica.

La planta está compuesta por una barra pivotada con dos motores brushless ubicados en sus extremos. El movimiento angular de la barra se controla mediante la diferencia de empuje generada por ambos motores.

Se realizó la identificación experimental de la planta mediante MATLAB y, a partir del modelo obtenido, se diseñó y sintonizó un controlador PID. El controlador fue implementado en un ESP32, utilizando un sensor MPU6050 para la medición angular y una Raspberry Pi para la interfaz gráfica, la configuración de parámetros y el registro de datos experimentales.

El funcionamiento del sistema se evaluó mediante pruebas en lazo abierto, seguimiento de referencias angulares y rechazo de perturbaciones externas.

## Características del sistema

- Plataforma Twin-Rotor de un grado de libertad.
- Control de posición angular entre -30° y +30°.
- Controlador PID discreto.
- Compensación de fricción y feedforward.
- Anti-windup e integración condicional.
- Filtro complementario para la estimación angular.
- Frecuencia de muestreo de 100 Hz.
- Interfaz gráfica mediante Raspberry Pi.

## Estructura del repositorio

| Carpeta | Contenido |
|---|---|
| `MATLAB/` | Scripts de modelado, identificación, simulación y análisis del sistema. |
| `Informe/` | Documentación técnica del proyecto. |
| `Fotografias_y_Planos/` | Fotografías de la plataforma y planos de construcción. |
| `Scripts/` | Código del controlador ESP32 y de la interfaz de la Raspberry Pi. |

## Herramientas utilizadas

- MATLAB y Simulink.
- Fusion 360.
- PlatformIO.
- C/C++.
- Python.
- LaTeX y Overleaf.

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

## Documentación complementaria

- Video demostrativo del funcionamiento de la planta.
- Bitácora del desarrollo del proyecto en Milanote.

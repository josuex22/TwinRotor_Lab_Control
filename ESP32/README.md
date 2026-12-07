# Firmware ESP32 – Twin-Rotor

El firmware de la ESP32 se encarga de la adquisición de datos del sensor MPU6050, la estimación de la posición angular de la planta, la ejecución del controlador PID y la generación de las señales PWM para los motores.

También establece la comunicación serial con la interfaz de control, permitiendo modificar los parámetros del controlador, establecer referencias angulares y registrar el comportamiento de la planta.

## Organización del código

| Archivo | Descripción |
|---|---|
| `src/main.cpp` | Programa principal, adquisición de datos, filtro complementario, ejecución del control y supervisión del sistema. |
| `include/control_r2.h` | Implementación del controlador PID discreto y sus compensaciones. |
| `include/actuador_p03b.h` | Cálculo de las señales PWM y límites de la acción de control. |
| `include/config_p03b.h` | Constantes y parámetros de configuración del sistema. |
| `include/protocolo_p03b.h` | Definición del protocolo de comunicación serial. |
| `platformio.ini` | Configuración del entorno de compilación. |

## Configuración del sistema

| Parámetro | Valor |
|---|---|
| Microcontrolador | ESP32 |
| Sensor | MPU6050 |
| Frecuencia de muestreo | 100 Hz |
| Periodo de muestreo | 10 ms |
| Frecuencia PWM | 50 Hz |
| Resolución PWM | 16 bits |
| Comunicación con el MPU6050 | I2C a 400 kHz |
| Comunicación serial | 115200 baudios |
| Constante de tiempo del filtro complementario | 0,5 s |

### Asignación de pines

| GPIO | Función |
|---|---|
| 21 | SDA del MPU6050 |
| 22 | SCL del MPU6050 |
| 25 | PWM del motor derecho |
| 26 | PWM del motor izquierdo |

## Controlador PID

El controlador se ejecuta cada 10 ms y utiliza el error entre la referencia angular instantánea y la posición estimada mediante el filtro complementario.

La ley de control implementada es:

$$
u = K_p e + I - K_d\omega + u_{FF} + u_{CF}
$$

Donde:

- $e$: error de posición angular.
- $I$: término integral.
- $\omega$: velocidad angular medida por el giroscopio.
- $u_{FF}$: término de prealimentación.
- $u_{CF}$: compensación de fricción.

El término derivativo se calcula sobre la velocidad angular medida, evitando aplicar directamente la derivada a los cambios de referencia.

El controlador incorpora los siguientes mecanismos:

- **Anti-windup:** limita la acumulación del término integral cuando la acción de control alcanza la saturación.
- **Feedforward (FF):** introduce una acción proporcional a la referencia angular.
- **Compensación de fricción (CF):** permite compensar parcialmente los efectos de la fricción mediante una acción con histéresis.
- **Integración condicional (IC):** suspende la integración cuando la planta se acerca a la referencia con una velocidad superior al umbral establecido.
- **Rampa de referencia:** limita la velocidad de cambio de la referencia angular.

### Perfil de control 204

| Parámetro | Valor |
|---|---:|
| Kp | 1,45 µs/° |
| Ki | 0,70 µs/(°·s) |
| Kd | 1,00 µs·s/° |
| Feedforward | 0,15 µs/° |
| Compensación de fricción | 3 µs |
| Umbral de integración condicional | 2 °/s |
| Rampa de referencia | 10 °/s |
| PWM base del motor derecho | 1091 µs |
| PWM base del motor izquierdo | 1138 µs |
| PWM mínimo del motor derecho | 1071 µs |
| PWM mínimo del motor izquierdo | 1065 µs |
| PWM máximo del motor derecho | 1150 µs |
| PWM máximo del motor izquierdo | 1158 µs |
| Acción de control máxima | ±20 µs |
| Referencia angular máxima | ±30° |

Estos parámetros corresponden al perfil 204 y pueden configurarse mediante la comunicación serial.

### Acción sobre los motores

La salida del controlador se aplica de forma diferencial:

$$
PWM_1 = base_1 + u
$$

$$
PWM_2 = base_2 - u
$$

Los límites efectivos de la acción de control se calculan considerando los valores mínimos y máximos de PWM de ambos motores.

$$
u_{min}=\max(-U_{max},PWM_{min,1}-base_1,base_2-PWM_{max,2})
$$

$$
u_{max}=\min(U_{max},PWM_{max,1}-base_1,base_2-PWM_{min,2})
$$

Esto permite mantener las señales enviadas a los ESC dentro de los límites configurados.

## Protocolo de comunicación

La comunicación con la ESP32 se realiza mediante una conexión USB serial a 115200 baudios, utilizando una configuración de 8 bits de datos, sin paridad y un bit de parada (8N1).

La interfaz envía comandos en formato ASCII, mientras que la ESP32 transmite los datos mediante tramas binarias.

### Comandos principales

| Comando | Función |
|---|---|
| `C` | Calibrar el sesgo del giroscopio. |
| `ARM` | Armar los ESC. |
| `DESARMAR` | Desarmar los ESC. |
| `REF r` | Establecer la referencia angular. |
| `GAN kp ki kd` | Configurar las ganancias del PID. |
| `BASE b1 b2` | Configurar los PWM base. |
| `PMIN p1 p2` | Configurar los PWM mínimos. |
| `PMAX p1 p2` | Configurar los PWM máximos. |
| `UMAX u` | Limitar la acción diferencial del controlador. |
| `RAMPA v` | Configurar la velocidad de cambio de la referencia. |
| `FF c` | Configurar el término de prealimentación. |
| `CF F on off vmax` | Configurar la compensación de fricción. |
| `CFD 0` / `CFD 1` | Seleccionar la condición de velocidad de la compensación de fricción. |
| `IC v` | Configurar la integración condicional. |
| `CR 0` / `CR 1` | Desactivar o activar la suspensión de la integral durante la rampa. |
| `LIM min max` | Establecer los límites angulares de protección. |
| `R2 REC` | Activar las compensaciones recomendadas. |
| `R2 OFF` | Desactivar las compensaciones adicionales. |
| `F2 ctrl_s cong_s pre_ms` | Ejecutar un ensayo de control. |
| `I` | Consultar la configuración del sistema. |
| `K` | Mantener activa la comunicación. |
| `S` | Detener los motores. |
| `ACK` | Reconocer una parada de seguridad. |

### Tramas de datos

Las tramas enviadas por la ESP32 utilizan la siguiente estructura:

```text
SYNC1 | SYNC2 | TIPO | LONGITUD | DATOS | CRC16
```

Los bytes de sincronización son `0xA5` y `0x5A`. La integridad de los datos se verifica mediante CRC-16/CCITT-FALSE.

| Identificador | Trama | Longitud de datos |
|---|---|---:|
| `0x02` | Mensajes de texto | Variable |
| `0x03` | Calibración | 76 bytes |
| `0x04` | Configuración | 67 bytes |
| `0x21` | Datos experimentales | 74 bytes |
| `0x25` | Parámetros del controlador | 142 bytes |
| `0x26` | Ensayos de identificación | 91 bytes |

La trama de datos experimentales se transmite a 100 Hz e incluye las mediciones del sensor, posición angular, velocidad angular, referencia, error, acción de control, término integral, señales PWM y banderas de estado.

La estructura detallada de cada trama se encuentra en `include/protocolo_p03b.h`.

## Protecciones del sistema

El firmware incorpora mecanismos de protección para detener los motores ante las siguientes condiciones:

- Posición angular fuera de los límites establecidos.
- Pérdida de comunicación durante más de 1 segundo.
- Tres lecturas inválidas consecutivas del sensor.
- Tiempo máximo de funcionamiento de los motores de 60 segundos.
- Orden de parada manual.

Ante una parada, las señales PWM de ambos motores pasan a 1000 µs.

## Historial de desarrollo

| Versión | Modificaciones |
|---|---|
| P03B-ID 2.0 | Identificación dinámica mediante dobletes, configuración del punto de operación y adquisición de datos experimentales. |
| P03B-ID 2.0.1 | Incorporación del controlador R2, feedforward, compensación de fricción, integración condicional y modificación de referencias durante el control. |
| P03B-ID 2.0.2 | Incorporación del parámetro CFD para modificar la condición de velocidad de la compensación de fricción. |
| P03B-ID 2.0.3 | Configuración independiente de los límites máximos de PWM y de la velocidad de la rampa de referencia. |
| P03B-ID 2.0.4 | Ampliación del rango de referencias angulares hasta ±30°. |

## Compilación

El firmware fue desarrollado en C++ utilizando PlatformIO y el framework Arduino.

Configuración del entorno:

- Placa: `esp32dev`.
- Plataforma: `espressif32 @ 7.0.1`.
- Framework: Arduino.

Para compilar el proyecto, abrir esta carpeta en PlatformIO o ejecutar:

```bash
pio run
```

El puerto serial definido en `platformio.ini` debe ajustarse según la computadora utilizada.

La programación de la ESP32 debe realizarse con la alimentación de potencia de los motores desconectada.

## Nota sobre la versión

El código disponible en esta carpeta corresponde a la versión P03B-ID 2.0.4.

Durante las pruebas posteriores se realizaron modificaciones en los límites de actuación, el rango de referencias y el funcionamiento continuo del controlador. Por esta razón, algunos parámetros pueden diferir de los utilizados en los ensayos experimentales finales.

## Proyecto académico

Laboratorio de Control Automático  
Escuela de Ingeniería Electrónica  
Instituto Tecnológico de Costa Rica  
II semestre de 2026.

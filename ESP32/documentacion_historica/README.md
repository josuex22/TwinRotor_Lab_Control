# Firmware P03B-ID 2.0.1 (controlador R2)

**Estado:** compilado y verificado en el PC. **NO CARGADO** en el ESP32: requiere autorización.

Es un proyecto PlatformIO independiente, copia del 2.0 (`Prueba_03B_Identificacion_Dinamica`, que no se modifica). El README del 2.0 se conserva como `README_firmware_2_0_original.md`: sensor, filtro, calibración, montaje en NVS, tramas, protecciones y DOB son idénticos.

## Cambios respecto del 2.0

| Cambio | Detalle |
|---|---|
| Ley de control R2 | `include/control_r2.h` (cabecera pura, verificable en el PC). Se aplica **solo en el modo CONTROL de F2**; RECENTRADO y RECUPERACION (DOB) siguen con la ley del 2.0 |
| Complementos | FF (c·refInst), IC (integración suspendida si la barra se acerca a la referencia con \|Gx\| > v), CF (F·sign(e) con histéresis on/off, solo si \|Gx\| ≤ vmax) y CR (integrador congelado en la rampa) |
| Antiwindup | sobre la acción **total** uP + I + uD + uFF + uFC; I ∈ [uLo, uHi]; u ∈ [uLo, uHi] |
| Por defecto | **todo desactivado**: la ley es exactamente la del 2.0 (verificado, ver abajo) |
| REF durante F2 | se acepta en RAMPA_BASE, BASE_PRE y CONTROL. La referencia instantánea sigue en rampa desde su valor y **el integrador no se reinicia**. Se rechaza en CONGELADO y en DOB |
| F2 | control de hasta **55 s** (antes 30). Se rechaza si rampa a la base + base previa + control + congelado > 60 s − 2 s |
| Protecciones | **sin cambios:** LIM, comunicación de 1 s, sensor, **60 s totales con motores** y `S`. Las paradas siguen siendo a 1000 µs |
| Tramas | **idénticas** (mismo registrador). Bits nuevos en `seguridad`: 13 = IC, 14 = CR, 15 = CF activa. Los parámetros R2 se informan por texto («R2: …») al configurarlos, con `I` y al iniciar F2 |

## Comandos nuevos

Todos se aceptan solo con motores detenidos, salvo la consulta `R2` y `REF` en F2.

| Comando | Efecto | Rango |
|---|---|---|
| `FF c` | prealimentación c·refInst (µs/°) | \|c\| ≤ 2; 0 = no |
| `IC v` | suspende la integración si Gx·err > 0 y \|Gx\| > v | 0 = no; 0 < v ≤ 20 °/s |
| `CF F on off vmax` | compensación de fricción | 0 ≤ F ≤ 6 µs (0 = no); 0 < off < on ≤ 3°; 0 ≤ vmax ≤ 20 °/s (0 = sin condición, **no recomendado**: aviso) |
| `CR 0\|1` | integrador congelado mientras refInst ≠ refFinal | — |
| `R2 REC` | recomendado: FF 0,15; IC 2; CF 3 0,3 0,1 0,3; CR 0 | — |
| `R2 OFF` | todo desactivado (ley del 2.0) | — |
| `R2` | consulta | — |
| `REF r` en F2 | cambia la referencia final sin reiniciar el integrador | \|r\| ≤ 20 y 3° dentro de LIM |

Los parámetros son volátiles: hay que reenviarlos tras cada reinicio.

## Presupuesto temporal de F2

| Comando | Rampa a la base | Base previa | Control | Congelado | Total | Resultado |
|---|---|---|---|---|---|---|
| `F2 30 0 1000` | 1,44 s | 1,0 s | 30 s | 0 | 32,44 s | aceptado |
| `F2 55 0 1000` | 1,44 s | 1,0 s | 55 s | 0 | **57,44 s** | aceptado (≤ 58 s) |
| `F2 55 1 1000` | 1,44 s | 1,0 s | 55 s | 1 s | 58,44 s | **rechazado** |

La rampa a la base se calcula con base2 = 1134. La protección de 60 s sigue actuando de forma independiente.

## Compilación y verificación (sin energía)

```
C:\Users\jeulin\.platformio\penv\Scripts\pio.exe run -e esp32dev -d "DISENO_PID_R2\firmware\P03B_2_0_1"
```

- Resultado (27/11): **SUCCESS** con `-Wall`, sin avisos en el código del proyecto. RAM 7,3 % (24 020 B) y Flash 25,8 % (338 345 B).
- **No ejecutar `-t upload` sin autorización.**

**Prueba de la ley de control en el PC** (`test_host`):
```
cd test_host
g++ -O2 -std=c++17 -Wall -I../include test_control_r2.cpp -o test_control_r2.exe
test_control_r2.exe vectores_r2.csv resultado_r2.csv
```

Los vectores los genera `DISENO_PID_R2\scripts\R2_vectores_firmware.m`: `R2_simular`, sin ruido, 7 escenarios de 55 s con saturación, IC, CF, CR y cambios de REF (38 500 muestras por juego).

| Juego | max\|Δu\| | max\|ΔI\| | CF | Resultado |
|---|---|---|---|---|
| `vectores_r1.csv` (complementos desactivados = ley del 2.0) | 1,6·10⁻⁴ µs | 1,6·10⁻⁴ µs | — | SUPERADA |
| `vectores_r2.csv` (`R2 REC`) | 6,2·10⁻⁴ µs | 6,2·10⁻⁴ µs | idéntica | SUPERADA |
| `vectores_r2cr.csv` (R2 + CR) | 1,5·10⁻² µs | 1,5·10⁻² µs | idéntica | SUPERADA |

- La diferencia del juego R2 + CR es un único paso de integración al final de una rampa (float frente a double en la llegada de refInst). Es menor que la cuantización de 1 µs del PWM.
- **Sin verificar todavía:** el comportamiento en el ESP32 real (temporización, comandos, REF en F2 y presupuesto). Es la etapa 0 de `PROPUESTA_VALIDACION_R2.md`.

## Vuelta al 2.0

Basta con cargar de nuevo `Prueba_03B_Identificacion_Dinamica` (requiere autorización). El montaje en NVS no se ve afectado.

# Firmware P03B-ID 2.0.2: bandera CFD de la compensación de fricción

**Estado:** compilado y verificado en el PC. **NO CARGADO.** El 2.0.1 (`..\P03B_2_0_1\`) no se ha modificado.

El `README.md` de esta carpeta es el del 2.0.1 y sigue valiendo para todo lo demás.

## Único cambio respecto del 2.0.1

| Elemento | 2.0.1 | 2.0.2 |
|---|---|---|
| Condición de velocidad de la CF (`control_r2.h`) | `if (fcVmax>0 && fabs(gxc)>fcVmax) sfc=0;` | `if (fcVmax>0 && (!fcDir \|\| gxc*err>0) && fabs(gxc)>fcVmax) sfc=0;` |
| Comando | — | `CFD 0\|1`, solo con motores detenidos. `0` = regla 2.0.1 (por defecto); `1` = la CF solo se anula si la barra se acerca rápido a la referencia |
| `R2 REC` / `R2 OFF` | — | ambos dejan `CFD 0`: `R2 REC` sigue siendo el R2 validado |
| Texto `R2: ...` | termina en `CR si\|no` | añade `\| CFD si (...)\|no (regla 2.0.1)` al final. Los análisis existentes siguen leyendo la línea |
| Versión | `P03B-ID 2.0.1` | `P03B-ID 2.0.2` |

**No cambian:** límites (LIM, PWM_MAX 1150, UMAX ≤ 20, pisos), protecciones, tramas, bits de seguridad, rampa, presupuesto de F2 ni ganancias.

**Para usar la regla nueva:** `R2 REC` y después `CFD 1`. Hay que comprobar que la línea `R2:` diga «CFD si».

## Verificación (27/11)

- **Compilación** (`pio run`, sin carga): correcta, sin avisos; RAM 7,3 %, Flash 25,9 %.
- **(a) Regresión** (`test_host\test_control_r2.cpp` con la cabecera 2.0.2 y `CFD 0`, sobre los vectores del 2.0.1): R1 1,6·10⁻⁴ µs, R2 6,2·10⁻⁴ µs y R2 + CR 1,5·10⁻² µs, idéntico al 2.0.1. **Superada.**
- **(b) Tramo −8 real** (`test_host\test_cfd.cpp` con `tramo_menos8_real.csv`: θ, Gx y refInst medidos en la secuencia 5.1):
  - el estado de la CF del firmware coincide **muestra a muestra** con la réplica de MATLAB en 1878 muestras;
  - con `CFD 0` la CF está activa el 13,47 % del tiempo, igual que lo medido; con `CFD 1`, el 22,90 %.
- **(c) Tabla de verdad exhaustiva:** 180 casos, 0 discrepancias con una implementación de referencia independiente. Las reglas difieren solo en los 8 casos previstos, todos con la barra alejándose rápido.
- Resultado en `test_host\resultado_test_cfd.txt`.

**Cargar:** `pio.exe run -e esp32dev -t upload -d "DISENO_PID_R2\firmware\P03B_2_0_2"`. **Solo con autorización y con los 12 V desconectados.** Después de cargarlo, comprobar el arranque «P03B-ID 2.0.2», el montaje en NVS (180,40°) y que `CFD` aparezca en `R2`.

# Firmware P03B-ID 2.0.3: topes de PWM por motor y rampa de referencia configurable

**Estado:** compilado y verificado en el PC (27/11/2026). **NO CARGADO.** El 2.0.2 (`..\P03B_2_0_2\`) no se ha modificado y sigue siendo el que tiene el ESP32.

`README_2_0_2.md` y `README.md` (2.0.1) siguen valiendo para todo lo demás.

## 1. Cambios respecto del 2.0.2

**La ley de control no cambia:** `include/control_r2.h` es idéntico byte a byte (SHA-256) al del 2.0.2. Sin comandos nuevos, el 2.0.3 se comporta como el 2.0.2, salvo en la regla de `R2 REC` (punto 3 de la tabla).

| # | Elemento | 2.0.2 | 2.0.3 |
|---|---|---|---|
| 1 | Tope de PWM | constante común `PWM_MAX_US` = 1150 | **`PMAX m1 m2`** por motor (por defecto 1150/1150). Cotas absolutas: `PWM_MAX1_ABS_US` = 1150 (derecho, GPIO25) y `PWM_MAX2_ABS_US` = 1158 (izquierdo, GPIO26). Mínimo 1100 |
| 2 | Rampa de la referencia | constante 5 °/s | **`RAMPA v`**, de 1 a 10 °/s (por defecto 5) |
| 3 | `R2 REC` | ponía `CFD 0` | **conserva el CFD vigente**. `R2 OFF` sigue poniendo `CFD 0`. Ninguno de los dos toca GAN ni RAMPA |
| 4 | Límites de u | u_lo = max(−UMAX, pmin1 − b1, b2 − 1150); u_hi = min(UMAX, 1150 − b1, b2 − pmin2) | u_lo = max(−UMAX, pmin1 − b1, **b2 − pmax2**); u_hi = min(UMAX, **pmax1 − b1**, b2 − pmin2), en `include/actuador_p03b.h` (cabecera pura, probada en el PC) |
| 5 | PWM escrito | base ± u, acotado a 1150 y a ≥ 1000 | igual, con el tope de cada motor; **además**, con motores activos y fuera de la rampa de arranque, cada PWM se acota a [pmin_i, pmax_i] (defensa adicional: con u ∈ [u_lo, u_hi] no cambia nada) |
| 6 | `PMIN` | p ≤ 1150 | p_i ≤ pmax_i |
| 7 | Trama PARAMS | 140 bytes | **142 bytes**: `pwm_max` = tope del motor 1 y `pwm_max2` al final. El registrador acepta las dos (con 140 bytes, `pwm_max2 = pwm_max`) |
| 8 | Texto | — | `INFO: PWM max m1/m2, rampa REF v grados/s, umax u`; `ACTUADOR 2.0.3: tope PWM m1/m2`; `RAMPA REF: v`; ayuda (`H`) ampliada; arranque con tope y rampa |
| 9 | Versión | `P03B-ID 2.0.2` | `P03B-ID 2.0.3` |

**No cambian:**
- `U_MAX_ABS_US` = 20;
- pisos, `BASE_MIN/MAX` (1050–1140), LIM y `REF` (\|ref\| ≤ 20 y 3° dentro de LIM);
- protecciones (ángulo, comunicación de 1 s, sensor, 60 s con motores, presupuesto de F2, `S`, `PARADA_SEG` + `ACK`);
- antiwindup, IC, CF y su histéresis, CFD 0/1, filtro;
- calibración (`C` solo calibra el sesgo del giroscopio);
- **montaje en NVS:** solo lo escribe el comando `MONTAJE`, que no se usa.
- Todos los comandos nuevos se rechazan con los motores activos, como el resto de la configuración.

## 2. Perfiles

En ambos perfiles el orden de los comandos es válido paso a paso (`test_actuador`, prueba 4).

| Parámetro | Perfil 202 (anterior, en 2.0.3) | **Perfil 203 (propuesto)** |
|---|---|---|
| `GAN` | 1.45 0.40 1.00 | 1.45 **0.55** 1.00 |
| `RAMPA` | 5 | **8** |
| `BASE` | 1087 1134 | **1091 1138** (diferencial −47; modo común 1114,5) |
| `PMIN` | 1071 1065 | 1071 1065 |
| `PMAX` | 1150 1150 | 1150 **1158** |
| u | [−16, +20] | **[−20, +20]**: PWM1 1071–1111, PWM2 1118–1158 |
| `R2 REC` + `CFD 1` | sí | sí (FF 0,15, IC 2 °/s, CF 3 µs 0,3/0,1, \|Gx\| ≤ 0,3) |
| `LIM` | −25 25 | −25 25 |

- Orden para el 203: `PMAX 1150 1158` → `BASE 1091 1138` → `PMIN 1071 1065`.
- Para volver al 202: `BASE 1087 1134` → `PMAX 1150 1150` → `PMIN 1071 1065`. Un reinicio también vuelve a los valores por defecto (1079/1126, 1065/1065, 1150/1150, rampa 5).
- **Ojo:** las bases 1091/1138 con `PMAX 1150 1150` dan u ∈ [−12, +20]. El script comprueba que u_lo sea −20 antes del F2.
- `DISENO_PID_R2\validacion\ejecutar_corrida_r2_203.ps1 -Perfil 203|202` envía el perfil, lo **comprueba con `I`** y desarma si algo no coincide.

## 3. Verificación (27/11, en el PC; resultado en `test_host\resultado_verificacion_2_0_3.txt`)

- **Compilación** (`pio run`, sin carga): correcta, **sin avisos** (`-Wall`); RAM 7,3 %, Flash 25,9 %.
- **`control_r2.h`:** idéntico al del 2.0.2.
- **Regresión** `test_control_r2` con los vectores del 2.0.1:
  - R2: \|Δu\| máx. 6,2·10⁻⁴ µs;
  - R2 + CR: 1,5·10⁻² µs;
  - **superada.**
- **`test_cfd`:** tramo −8 real con 0 discrepancias (CFD 0: 13,47 %; CFD 1: 22,90 %); tabla de verdad de 180 casos con 0 discrepancias. **Superada.**
- **`test_actuador`** (nuevo, 0 fallos):
  1. Equivalencia exacta con la fórmula del 2.0.2 (límites y PWM) en 47,9 millones de combinaciones de bases, pisos y UMAX con tope 1150/1150.
  2. 13,1 millones de configuraciones (5,0 millones válidas) con topes por motor de 1100 a 1158. Para u en [u_lo, u_hi] (malla de 41 puntos), PWM_i ∈ [pmin_i, pmax_i]. La acotación final mantiene dentro ±10⁹, NaN e ±inf.
  3. Configuración 2.0.2 → [−16, 20]; 2.0.3 → [−20, 20] con PWM 1071/1158 (u = −20) y 1111/1118 (u = +20); bases 1091/1138 con tope 1150 → [−12, 20].
  4. Secuencia de comandos desde el arranque hasta el perfil 203 y de vuelta al 202: todos los pasos son válidos.
  5. `PMAX` (1151 en el motor 1, 1159 en el motor 2 y 1099, rechazados) y `RAMPA` (0,99, 10,01, NaN, inf y −5, rechazados).
  6. Lazo cerrado con la ley real (Ki 0,55, rampa 8, R2 REC + CFD 1, u ∈ [−20, 20]), 2·10⁶ pasos aleatorios:
     - u e I siempre en [u_lo, u_hi];
     - antiwindup: I no cambia cuando bloquea (1,64·10⁶ casos);
     - la rampa avanza ≤ v·dt por paso;
     - PWM dentro de los límites;
     - la acotación final nunca actuó.
- **Revisión del código** de todas las rutas que escriben PWM:
  - `ponerAmbos(1000 | 0)` en ARM, parada y desarme;
  - rampa de arranque (de 1000 a la base, base < pmax_i garantizado por u_lo < 0 < u_hi);
  - bloque final (BASE_PRE … CONGELADO; F2 y DOB) con `pwm1DesdeU`/`pwm2DesdeU` y `acotarPwmMotor`.
  - No queda ningún uso del tope común: `PWM_MAX_US` se eliminó, así que cualquier ruta olvidada no compilaría.
- **Comandos inválidos:**
  - `PMAX`, `RAMPA`, `BASE`, `PMIN` y `UMAX` informan del error y conservan el valor anterior;
  - si la combinación deja u_lo ≥ 0 o u_hi ≤ 0, se rechaza («no queda u<0<u») sin cambiar nada;
  - con motores activos, «rechazado con motores activos».

## 4. Motor izquierdo entre 1151 y 1158 µs: evidencia y comprobación pendiente

**Evidencia disponible [M]:**
- PWM2 **nunca ha superado 1150 µs**: era el tope del rango autorizado y del firmware.
- Con carga (hélices), PWM2 estuvo en 1150 µs durante 5,9 s seguidos (corrida 11.1, tramo −20) sin anomalías, y por momentos en −8 y −12.

**No hay** registros de empuje, corriente ni temperatura, y no se sabe cómo responden el ESC y el motor entre 1151 y 1158. La evidencia **no basta** para autorizar el nuevo tope.

**Comprobación mínima propuesta** (`DISENO_PID_R2\fw203_validacion\PLAN_VALIDACION_2_0_3.md`, paso 2): sin hélices, PWM2 a 1150 → 1154 → 1158 durante 12 s por nivel, con el operador observando arranque, continuidad, ruido y vibración, y temperatura con los 12 V desconectados. Después, la corrida A con hélices hace de verificación con carga, con el vigilante v2 y LIM ±25.

## 5. Cargar

```
pio.exe run -e esp32dev -t upload -d "DISENO_PID_R2\firmware\P03B_2_0_3"
```

**Solo con autorización y con los 12 V desconectados.** Después hay que comprobar:
- el arranque «P03B-ID 2.0.3»;
- el montaje en NVS (180,40);
- `I`: base 1079/1126, piso 1065/1065, tope 1150/1150, rampa 5, R2 sin activar.

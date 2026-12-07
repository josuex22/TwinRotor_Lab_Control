# Prueba_03B_Identificacion_Dinamica — firmware P03B-ID 2.0

Identificación dinámica con dobletes. Proyecto independiente: parte de `Prueba_03A_Punto_Operacion` (P03A-PO 1.1), que no se modifica.

**Estado (2026-11-26):**
- Programado, compilado (sin avisos con `-Wall`; RAM 7,3 %, flash 25,6 %) y revisado.
- **Cargado en el ESP32 a las 15:29.**
- **Verificación sin energía aprobada** (15:30–16:15; datos `datos/20261126_*_v1` a `v13`). Ver la sección 6.

## 5 bis. Sentido físico (confirmado por el operador el 26/11)

> **Corrección (26/11, 20:36) [C]:** con las hélices retiradas, solo PWM1 (GPIO25) a 1055 µs y PWM2 a 1000 µs, **giró el motor DERECHO**. Por tanto, **PWM1 = derecho y PWM2 = izquierdo**.
>
> Con θ > 0, el motor izquierdo (PWM2) queda abajo. u > 0 sube el lado derecho y baja el izquierdo, así que θ crece, **de forma coherente con un empuje hacia arriba**. La dirección del empuje no se ha medido de forma directa.
>
> El texto original, conservado debajo, estaba basado en la correspondencia incorrecta.

- *(Original)* **Motores:** M1/PWM1 es el izquierdo y M2/PWM2 el derecho. → **Incorrecto: es al revés.**
- **Ángulo:** con θ > 0, el motor izquierdo (entonces llamado "M1"; en realidad, PWM2) queda abajo.
- **Lo medido:** u > 0 hace crecer θ, y tras parar los motores sube el lado que tenía más PWM.
- *(Original)* **Conclusión:** subir PWM1 baja el lado de M1, incompatible con el empuje hacia arriba. → **Resuelto:** los PWM estaban cruzados respecto de lo documentado.
- **No afecta al control.** El signo de las ganancias se fijó a partir de la respuesta medida.
- La identificación preliminar está en `identificacion_preliminar/INFORME_IDENTIFICACION_PRELIMINAR.md`.

## 6. Verificación sin energía (2026-11-26, 12 V desconectados) [C]

| Prueba | Resultado |
|---|---|
| Montaje en NVS | Escrito en el primer arranque. Se guardó 180,5°, se reinició (RTS) y se leyó 180,5°; se restauró 180,4° y se mantuvo tras dos reinicios. El reinicio borra la calibración, LIM y GAN, y no hay pulsos hasta ARM |
| Ángulo inicial sin colocar la barra | Leído −9,98°, −7,9°, −13,9°, −8,84° y −2,14° según cómo quedó la barra; en el soporte de ≈ +7° (operador), +7,33° |
| `C` y cero angular | Ángulo del acelerómetro antes y después: −9,928 → −9,985° y +7,336 → +7,333°. Antes de calibrar, el filtro está desviado ≈ sesgo × τ (≈ −1,1°) |
| Secuencia y PWM | 1079/1126 → 1087/1118 → 1071/1134 → 1079/1126 → 1000/1000 (A = 8, PN). Con A = 14, NP: 1065/1140 y 1093/1112. Cambios en la misma muestra que el modo y duraciones exactas. 0 huecos en las 12 adquisiciones con datos; dt máximo 11,0 ms |
| `S` | Parada a 1000 µs, resultado MANUAL, modo LISTO |
| Comunicación | Parada enclavada 0,88 s después de suspender K (≈ 1 s sin líneas) |
| LIM | Parada en la misma muestra en que θ pasó de +3° (LIM −15 3; levantada a mano) |
| Excursión | Parada en la muestra en que \|θ − θ0\| = 8,006° (la anterior, 7,986°) |
| Recentrado imposible | OMITIDO_RECENTRADO a los 20 s y parada normal |
| Sin reposo (balanceo manual) | OMITIDO_REPOSO a los 5 s (rango 5,2°, \|Gx\| 6,2 °/s) → recuperación → parada |
| Rechazos | 22 comandos inválidos o enviados con motores activos, rechazados |

Observaciones:
- Con la barra inmóvil y sin energía, el integrador del recentrado lleva u al piso (−14 µs) en unos 16 s.
- En la muestra de la calibración, θ = NaN porque el filtro se reinicia (igual que en P03A). No tiene efecto, porque `C` solo se acepta con los motores detenidos.

### Protecciones pendientes de verificación directa

1. **Tiempo máximo con motores (60 s, `S_TIEMPO`).**
   - No se puede provocar: el firmware rechaza cualquier secuencia DOB de más de 58 s, y F2 dura como máximo 53,4 s.
   - El código es idéntico al de P03A 1.1 (`tNow − tMotoresUs > T_MAX_MOTORES_MS`).
   - Para verificarlo directamente haría falta un firmware de prueba con un límite reducido (por ejemplo 15 s) o una fase más larga, siempre sin energía.
2. **Fallo del sensor (`S_SENSOR`, 3 lecturas inválidas seguidas).**
   - Provocarlo exige desconectar SDA/SCL o la alimentación del MPU durante una fase, con riesgo para el conector y el módulo.
   - El código es idéntico al de P03A 1.1.
   - Puede verificarse sin energía en los ESC, desconectando el cable SDA durante RECENTRADO; se espera una parada enclavada por SENSOR en unos 30 ms.
- Ninguna de las dos ha intervenido en ninguna prueba.

## 1. Qué se conserva de P03A 1.1 (sin cambios)

- **Adquisición:** MPU a 100 Hz por `micros()`, DLPF 44 Hz, ±2 g / ±250 °/s, filtro complementario τ = 0,5 s con envoltura.
- **Tramas:** con CRC. TEXTO, CALIB y CONFIG son idénticas.
- **Criterios de calibración:** 500 muestras, σ del giróscopo ≤ 0,5 °/s y |a| entre 0,9 y 1,1 g.
- **ESC:** 50 Hz y 16 bits. Sin pulsos hasta `ARM`. Rampa proporcional a la base a 100 µs/s.
- **Protecciones:** límite angular (`LIM`), comunicación (1 s), sensor (3 lecturas inválidas), **60 s con motores**, `S` manual. Paradas enclavadas hasta `ACK`. **Parada = 1000 µs en ambos motores, nunca el PWM base.**
- **Controlador provisional:** `u = Kp·e + I − Kd·Gx`, con la referencia en rampa de 5 °/s desde el ángulo medido, integración condicional y saturación. Ganancias por `GAN`: 1,75 / 0,25 / 1,75.
- **`F2 ctrl_s cong_s [pre_ms]`:** igual que en P03A, ahora con la base y la referencia configurables.

## 2. Cambios del firmware 2.0

### Sensor y referencia angular

- **Ángulo respecto de la horizontal:** `θ_h = envolver180(ang_comp_X − montaje)`. Siempre se calcula con envoltura; nunca se compara `ang_X` cerca de ±180°.
- **Desfase de montaje en NVS** (`Preferences`, espacio `p03b`):
  - Si la NVS está vacía, el firmware escribe **180,4°** con fecha `20261126` y origen `REG2526NOV_N4_SOP0_CEL` (registros 25–26/11, n = 4, soporte de 0° + celular; incertidumbre ±1° a ±1,5°).
  - Después manda siempre el valor guardado.
  - `MONTAJE grados [AAAAMMDD [origen]]` lo actualiza sin recalibrar el giróscopo.
  - `MONTAJE` solo informa del valor actual.
- **`C` solo calibra el sesgo del giróscopo.**
  - Hace falta la barra quieta, **en cualquier ángulo**, con los motores detenidos (modo DESARMADO o LISTO).
  - **Ya no fija el cero angular.** No hay que colocar la barra a 0°.
  - Informa del θ_h en reposo solo a título orientativo.
- **`REF grados`:** referencia por software, con |ref| ≤ 20° y al menos 3° dentro de `LIM`. Por defecto 0°.
- **Datos crudos:** se registran todos los registros del sensor en cada muestra, como antes.

### Actuador

- **Definición:** `PWM1 = base1 + u`, `PWM2 = base2 − u`.
- **`BASE b1 b2`:** por defecto **1079/1126**.
- **`PMIN p1 p2`:** piso de PWM con motores activos, **1065/1065** por defecto.
- **`UMAX u`:** ≤ 20 µs.
- **Rango de u:** queda acotado a **[u_lo, u_hi]**, de modo que ningún PWM supere 1150 ni baje del piso. Con los valores por defecto, u ∈ **[−14, +20] µs**: PWM1 entre 1065 y 1099, PWM2 entre 1106 y 1140.
- **Motivo del piso:** el mínimo de PWM1 registrado con carga en P03A es **1067 µs** (rep. 3), y 1071 µs se sostuvo 20 s (rep. 5) [C]. **No está confirmado que M1 mantenga el giro a 1065 µs.** Por eso el plan empieza con 8 µs (PWM1 = 1071).
- **Término integral:** es siempre relativo a la base vigente.
  - Empieza en 0 en el recentrado, porque la nueva base ya incluye el trim de unos 4 µs respecto de 1075/1130.
  - Empieza en u0 en la recuperación.
  - Se descarta al pasar a lazo abierto: su valor final y la media de u del último segundo se registran en la trama DOBLETE.
  - La base solo puede cambiarse con los motores detenidos.

### Secuencia DOB: `DOB A T_ms PN|NP` (un doblete por comando; nunca los 14 seguidos)

```
rampa (≈1,3 s)
→ RECENTRADO   PID provisional hacia REF; 6–20 s; termina al cumplir |θ−ref| ≤ 2° y |Gx| ≤ 3 °/s
               durante 1,5 s, o por tiempo. Si al acabar el tiempo |θ−ref| > 3°: doblete omitido y parada
→ TRANSICION   u pasa en rampa lineal de su último valor a u0 en 0,5 s (U0 BASE → u0 = 0: PWM base;
               U0 CONG → u0 = media de u del último 1 s)
→ BASE_REPOSO  u = u0 durante 3 s; comprueba el reposo en el último 1 s: rango de θ ≤ 1,5°,
               |Gx| ≤ 3 °/s y |θ−ref| ≤ 3°; espera hasta 2 s más. Si no hay reposo: doblete omitido
               → recuperación
→ DOBLETE_1    u0 + orden·A durante T
→ DOBLETE_2    u0 − orden·A durante T
→ OBSERVACION  u = u0 durante 5 s
→ RECUPERACION PID durante 10 s, si |θ−ref| ≤ 12° y queda tiempo → parada (1000 µs)
```

- **Duración máxima:** 44,9 s con T = 1,5 s. El firmware rechaza cualquier configuración que supere 58 s.
- **Configuración:**
  - `SEQ`: duraciones.
  - `REPOSO`: criterios de reposo y de convergencia.
  - `EXC`: límite de excursión.
  - `U0`: valor de u0.
- **Límite experimental de excursión:**
  - Exige **|θ − θ0| ≤ 8°** durante DOBLETE_1, DOBLETE_2 y OBSERVACION.
  - Si se supera: por defecto, **parada enclavada** (`S_EXCURSION`, requiere `ACK`); con `EXC 8 REC`, pasa a la recuperación.
  - **Es un límite adicional:** `LIM` sigue vigente y no cambia.
  - Referencia física: el apoyo del lado negativo queda en ≈ −9,3° [C, P03A].
- **Condiciones iniciales:** **no se exigen perfectas.** Las reales se registran en la trama DOBLETE (evento 1):
  - θ0, Gx0, media y rango de θ y |Gx| máximo del último segundo;
  - I_fin, la media de u y el último u del recentrado;
  - la duración del recentrado y si convergió;
  - si hubo reposo y cuánto duró la base.
- **Resultado:** lo da el evento 2: COMPLETO, EXCURSION, OMITIDO_*, PROTECCION o MANUAL, con θ mínimo y máximo, excursión máxima, PWM1 mínimo y PWM2 máximo.

### Comandos

`K S ARM DESARMAR ACK C I H`, `LIM`, `GAN`, `UMAX`, `BASE`, `PMIN`, `REF`, `MONTAJE`, `U0`, `SEQ`, `REPOSO`, `EXC`, `DOB`, `F2`.

Toda la configuración se rechaza con los motores activos.

## 3. Registro (`herramientas/registro_p03b.py`, UDP 50670)

- **Base:** el mismo esquema que `registro_p03a.py`. Envía K cada 0,2 s, da prioridad a S e ignora el error 10054.
- **Tramas:** DATOS 0x21 (74 B), PARAMS 0x25 (140 B) y DOBLETE 0x26 (91 B).
- **Archivos por adquisición:** `datos.csv`, `eventos.csv`, **`dobletes.csv`** y `metadatos.json` (sin NaN, legible con `jsondecode`).
- **Columnas nuevas:** `ang_h_deg` (firmware), `ang_acel_h_deg` (PC, con el mismo montaje), `id_dob`, `u0_us`, `base1_us`, `base2_us`.
- **`autoprueba`:** CRC, tamaños, envoltura del montaje y decodificación. Resultado: correcta.
- **`herramientas/doblete.ps1 -A 8 -T 1000 -Orden PN -Nombre piloto1 -Salida <salida>`:** ejecuta una sola secuencia en su propia adquisición, con 2 s de registro previo y 8 s posteriores, y muestra el resumen (`resumen_doblete.py`).

## 4. Análisis en MATLAB (`analisis_matlab/`)

Son funciones; ninguna hace `clear`. Uso desde la sesión compartida:

```matlab
camino_ = path; addpath('<...>\Prueba_03B_Identificacion_Dinamica\analisis_matlab');
P03B_resultados = P03B_analisis(["<carpeta1>", "<carpeta2>"]); path(camino_); clear camino_
```

| Función | Contenido |
|---|---|
| `P03B_leer` | Lee una adquisición. No modifica nada |
| `P03B_analisis` | Métricas por doblete, agregado, figuras (`P03B_*`, quedan abiertas), `iddata` de identificación (T = 1 s) y de validación (T = 1,5 s), ajuste estructural preliminar y comparación de hipótesis |
| `P03B_datos_sinteticos` | **[S]** Datos sintéticos con parámetros conocidos, solo para comprobar el código |

**Métricas por doblete:**
- condiciones iniciales reales;
- retardo L1 (umbral y ajuste);
- aceleración aparente del primer pulso;
- pico de ω (L2) y aceleración antes y después de ω = 0;
- regresión con u constante: `α = a − b·ω − c·sign(ω) − d·Δθ`;
- frecuencia y ζ de la respuesta libre (cruces, decremento lineal frente a logarítmico, ajuste de sinusoide amortiguada);
- tiempo de parada;
- PWM individuales, excursión y desplazamiento neto.

**Agregado:**
- dependencia con la amplitud;
- simetría;
- repetibilidad por (A, T, orden);
- término sign(ω) ponderado.

**Ajuste estructural** (preliminar; no sustituye a la identificación con System Identification, que no está autorizada):
- **Modelo:** `α = k·u_ef − b·ω − kθ·Δθ − c·sign(ω) + o_j`, con `u_ef = zona_muerta_d(1.er orden_τ(retardo_L(u − u0)))`.
- **Hipótesis comparadas por BIC:** lineal, Coulomb (c), zona muerta (d) y ambas.
- **Validación:** se simula θ en los dobletes de 1,5 s.

**No se presupone que la no linealidad sea una zona muerta del actuador:**
- Desde el reposo, una zona muerta y la fricción estática dan la misma dependencia con la amplitud.
- La diferencia aparece **con u constante y la barra en movimiento**: solo un par que dependa del sentido del movimiento produce el término sign(ω).
- Ese término puede venir de la fricción del pivote o de la histéresis de los cables; estos datos no permiten separarlos.

**Comprobación del código con datos [S]** (scratchpad, no en `datos/`):

| Escenario [S] | Preferida por BIC | k (verdadero 0,55) | c | d | Validación |
|---|---|---|---|---|---|
| Coulomb 3 µs | Coulomb | 0,536 | 1,65 (verdadero 1,65) | 0 | 89 % |
| Zona muerta 3 µs | zona muerta | 0,488 | ≈ 0 | 3 (verdadero 3) | 81–82 % |

En ambos casos, la aceleración aparente del primer pulso subestima k a la mitad o menos. Por eso **la "sensibilidad 0,47–0,65 °/s² por µs" de un solo pulso de P03A debe tomarse como un valor aparente [H]**.

**Herramientas comprobadas en la sesión MCP (26/11):**
- **System Identification:** `iddata`, `tfest`, `procest` (probado), `ssest`, `oe`, `arx`, `greyest`, `idnlgrey`/`nlgreyest`, `nlarx`, `compare`, `resid`, `delayest`, `impulseest`, `idfilt` y la app.
- **Control System:** `pidtune`, `pidTuner`, `margin`, `step`, `lsim`, `damp`.
- **Simulink:** con el bloque "Coulomb & Viscous Friction".
- **Optimización:** `lsqnonlin` funciona (probado).
- **Signal Processing:** **no instalada** (`pwelch`, `filtfilt`, `butter`, `findpeaks` ausentes), aunque `license('test')` devuelva 1. `xcorr` está disponible en MATLAB base.
- **Statistics:** no instalada (por eso no se usa `range`).

## 5. Procedimiento: verificación sin energía y primer piloto

Cada paso requiere autorización.

**Paso 0. Carga del firmware** (autorización): `pio.exe run -e esp32dev -t upload`. Sustituye a P03A 1.1 en el ESP32; su código sigue intacto en `Prueba_03A_Punto_Operacion`.

**Paso 1. Verificación sin energía** (12 V desconectados, autorización):
1. Arranque: texto de versión, montaje escrito en la NVS (primera vez) y `I`.
2. Comprobación del montaje sin colocar la barra: con la barra en su apoyo negativo, θ_h debería dar ≈ −9° (en P03A la barra quedó a ≈ −9,3° en ese lado).
3. `C` en el apoyo, con cualquier ángulo. Después `LIM -15 15`, `GAN 1.75 0.25 1.75`, `ARM` y `REF` igual al ángulo actual redondeado (para que la secuencia avance con la barra quieta).
4. `DOB 8 1000 PN`. Comprobar en los datos:
   - el orden y la duración de los modos;
   - PWM ordenados y escritos de 1079/1126 → 1087/1118 → 1071/1134 → 1079/1126;
   - la parada a 1000/1000;
   - las tramas DOBLETE de los eventos 1 y 2.
5. Protecciones durante una secuencia:
   - `S` en DOBLETE_1 (resultado MANUAL);
   - pérdida de comunicación (`PRUEBA_SIN_K 2`);
   - excursión, moviendo la barra a mano más de 8° durante la observación (parada enclavada EXCURSION);
   - `LIM`.
6. Rechazos: `DOB 15 1000 PN`, `DOB 8 1000 PN` sin calibración, `BASE` con motores, y A = 14 con `PMIN 1070 1065`.
7. Reiniciar el ESP32: el montaje persiste y la calibración se pierde. Para terminar, `REF 0`, `GAN 0 0 0` y `DESARMAR`.

**Paso 2. Primer piloto con energía** (autorización):
- Un solo doblete: `DOB 8 1000 PN` con los valores por defecto. La barra parte de donde esté.
- Secuencia: `C` → `LIM -15 15` → `GAN 1.75 0.25 1.75` → `REF 0` → `ARM` → `doblete.ps1 -A 8 -T 1000 -Orden PN -Nombre piloto1`.
- Duración máxima: unos 44 s.
- Al terminar, `GAN 0 0 0`, `DESARMAR` y análisis en MATLAB antes de decidir el siguiente piloto.

# Identificación preliminar de la planta: Twin-Rotor 1 GDL

**Fecha:** 2026-11-26. **Autor:** Claude Code. **Destinatarios:** usuario, coordinador técnico (ChatGPT) y revisor independiente (Claude convencional).

**Ejecución:** todo se calculó en la sesión compartida de MATLAB R2026b, mediante MCP, con las funciones `ID_P03B.m` y `ID_resumen_tf.m`. Los resultados son reproducibles con:

```matlab
camino_ = path; addpath('<...>\Prueba_03B_Identificacion_Dinamica\identificacion_preliminar');
ID_P03B("ajuste"); ID_P03B("validacion"); ID_P03B("figuras"); ID_resumen_tf(); path(camino_); clear camino_
```

**Marcas:** [C] resultado calculado con estos datos · [H] hipótesis o interpretación.

**Restricciones respetadas:** no se tocaron los datos originales (solo lectura), no hubo pruebas físicas ni cambios de firmware o ganancias, y no se ha diseñado ningún PID.

---

## 1. Datos utilizados

| Conjunto | Uso | Contenido |
|---|---|---|
| P1: `datos/20261126_162405_piloto1_A08_T1000_PN` | ajuste y validación | doblete ±8 µs de 1 s, base 1079/1126, PWM1 ≥ 1071 |
| P2: `datos/20261126_170042_piloto2_A08_T500_PN` | ajuste y validación | doblete ±8 µs de 0,5 s, mismas condiciones |
| Tramos en lazo cerrado de P1 y P2 (RECENTRADO, RECUPERACION) | solo validación (predicción a horizonte) | u medida, PID provisional |
| P03A F1, 25/11 (`20261125_210023_prueba03A`, fases BASE_PRE, PERTURBACION y BASE_OBS) | solo validación | pulso de +5 µs durante 0,5 s, base 1075/1130 |
| P03A F2, 25/11, y las 6 repeticiones del 26/11 (CONTROL y CONGELADO) | solo validación | lazo cerrado de 20–30 s y u congelada 20 s, base 1075/1130 |

- **Entrada:** se usan los PWM **escritos** (`pwm*_env_us`):
  - **u = (PWM1 − PWM2 + 47)/2 [µs]**;
  - con la base 1079/1126 coincide con la u del firmware;
  - con la base 1075/1130 de P03A equivale a u_P03A − 4. Así ambas bases quedan en la misma escala.
- **Salida principal:** Gx corregido (`gx_dps_corr_pc`, °/s), sin derivar.
- **Comprobación de coherencia:** θ_h (filtro complementario respecto de la horizontal; en P03A, `ang_rel_deg`).
- **Ventana de ajuste en P1 y P2:**
  - empieza 1 s después de entrar en BASE_REPOSO, cuando u ya lleva al menos 1,5 s en 0 y el estado del actuador es ≈ 0;
  - termina al final de la OBSERVACION: 2 s de base + doblete + 5 s;
  - t = 0 corresponde al inicio del doblete;
  - las condiciones iniciales son las **medidas**: θ(0) y ω(0) (Gx suavizado con Savitzky–Golay de 11 muestras, solo para el estado inicial).

## 2. Modelos (θ en grados, t en s, u en µs)

| Modelo | Ecuación | Función de transferencia θ/u (parte lineal) |
|---|---|---|
| A | θ̈ = K u(t−L) + d | K e^{−Ls}/s² |
| B | θ̈ = K u(t−L) − b θ̇ + d | K e^{−Ls}/[s(s+b)] |
| Bk | θ̈ = K u(t−L) − b θ̇ − k θ + d | K e^{−Ls}/(s² + b s + k) (prueba de par restaurador) |
| C | τ ẋa = u(t−L) − xa; θ̈ = K xa − b θ̇ + d | K e^{−Ls}/[(τs+1) s (s+b)] |
| FB | B − Fc·sign(θ̇); adherencia si θ̇ = 0 y \|K u + d\| ≤ Fc | la de B (más fricción) |
| FC | C − Fc·sign(θ̇); adherencia si θ̇ = 0 y \|K xa + d\| ≤ Fc | la de C (más fricción) |

- **d** es un par constante desconocido, en °/s², propio de cada experimento. Está justificado por la deriva de +0,34 °/s del piloto 2 con u = 0 y por la H3 de RESUMEN_PILOTOS_1_2. **No forma parte de la función de transferencia.** Equivale a un desplazamiento de entrada u_off = d/K.
- **Fricción:** en FB y FC se usa un solo parámetro Fc como umbral de adherencia y como fricción en movimiento (Fs = Fc). Es una simplificación deliberada para no añadir parámetros que dos experimentos no pueden separar.
- **Variantes "sin retardo":** las mismas estructuras con L = 0.

### Método

- **Simulación:**
  - modelos lineales: discretización exacta (expm) con entrada ZOH a 10 ms y retardo como desplazamiento entero de muestras;
  - modelos con fricción: integración con subpaso de 2 ms y regla de adherencia.
- **Estimación: error de salida.** Se minimiza Σ(ω_sim − Gx)² con `lsqnonlin` en (K, b, τ, k, Fc, d_j), sin derivar Gx.
  - **L:** búsqueda en rejilla de 0 a 0,15 s cada 0,01 s (modelos lineales) o cada 0,02 s (con fricción), con continuación del óptimo entre valores.
  - **Arranques:** 3 iniciales.
  - **Con fricción:** refinamiento con Nelder–Mead (el coste no es suave), seguido de un nuevo `lsqnonlin`.
- **Incertidumbre:**
  - covarianza s²(JᵀJ)⁻¹ con el jacobiano en el óptimo;
  - **error típico inflado** por la autocorrelación del residuo, con factor √((1+ρ₁)/(1−ρ₁)), porque los residuos están muy coloreados (ρ₁ = 0,94–0,99);
  - dispersión entre los ajustes P1, P2 y P1+P2.
- **Validación cruzada P1→P2 y P2→P1:** parámetros del otro piloto. Solo se reestima d del experimento de validación, **usando únicamente t < 0** (2 s de base antes del doblete). Las métricas se calculan en t ≥ 0.
- **Predicción a horizonte de 0,5 s** en 10 registros no usados para ajustar (8 de P03A y 2 tramos en lazo cerrado de P03B):
  - se reinicia cada 0,5 s con θ y ω medidos (el estado del actuador sale de filtrar u);
  - se estima un d por registro;
  - se compara con el predictor trivial de **velocidad constante**;
  - **mejora** = 1 − RMSE_modelo/RMSE_trivial.
- **Contraste independiente con System Identification:** `procest` P1D y P2D sobre ω/u.
- **Métricas:** fit % = 100·(1 − ‖y − ŷ‖/‖y − ȳ‖) y RMSE.

## 3. Resultados del ajuste [C]

### 3.1 Ajuste conjunto P1+P2 (t ≥ 0), con retardo

| Modelo | L [s] | K [°/s²/µs] | b [s⁻¹] | τ [s] | otros | fit ω | fit θ | RMSE ω [°/s] | RMSE θ [°] | SSR |
|---|---|---|---|---|---|---|---|---|---|---|
| A | 0,00 | 1,042 | — | — | — | 46,1 % | 42,7 % | 1,03 | 0,60 | 1741 |
| B | 0,09 | 1,282 | 0,670 | — | — | 52,5 % | −2,7 % | 0,91 | 0,96 | 1353 |
| Bk | 0,09 | 1,415 | 0,695 | — | k = −0,14 | 51,9 % | −66 % | 0,91 | 1,65 | 1311 |
| C | 0,09 | 1,292 | 0,697 | **0,005 (cota)** | — | 52,6 % | −4,3 % | 0,91 | 0,98 | 1353 |
| FB | 0,14 | 1,862 | 0,497 | — | Fc = 4,56 | 65,4 % | −46 % | 0,59 | 1,10 | 534 |
| **FC** | **0,08** | **2,382** | **1,355** | **0,145** | **Fc = 4,76** | **69,9 %** | −49 % | **0,53** | 1,15 | **456** |

**Variantes sin retardo (SSR conjunto):** A 1741, B 1459, C 1384, FB 925, FC 505. El retardo mejora todos los modelos menos A, cuyo óptimo es L = 0.

**Ajustes por piloto (con retardo):**

| Modelo | P1: L; parámetros | P2: L; parámetros |
|---|---|---|
| A | 0; K 1,05 | 0,10; K 1,02 |
| B | 0,06; K 1,28, b 0,60 | 0,12; K 1,10, b 0,40 |
| C | 0,06; K 1,29, b 0,63, τ → cota | 0,12; K 1,11, b 0,42, τ → cota |
| FB | 0,14; K 2,02, b 0,27, Fc 6,47 | 0,12; K 1,24, b 0,48, Fc 0,60 |
| FC | 0,06; K 2,36, b 0,89, τ 0,136, Fc 6,17 | 0,08; K 1,91, b 1,69, τ 0,149, Fc 1,92 |

### 3.2 Funciones de transferencia y polos (ajuste conjunto; θ en °, u en µs)

- **A:** G_A(s) = 1,042 / s². Polos {0, 0}.
- **B:** G_B(s) = 1,282·e^{−0,09s} / [s (s + 0,670)]. Polos {0, −0,670}. Ganancia de velocidad K/b = 1,91 (°/s)/µs.
- **C:** G_C(s) = 1,292·e^{−0,09s} / [(0,005 s + 1) s (s + 0,697)]. Polos {0, −0,697, −200}.
  - El polo de −200 está **en la cota**: no está identificado y C degenera en B.
- **FC (parte lineal):** G_FC(s) = 2,382·e^{−0,08s} / [(0,145 s + 1) s (s + 1,355)] = 16,44·e^{−0,08s} / [s (s + 1,355)(s + 6,90)].
  - Polos {0, −1,355, −6,90}. K/b = 1,76 (°/s)/µs.
  - Fricción aparte: Fc = 4,76 °/s², equivalente a **Fc/K ≈ 2,0 µs**.
- **Bk:** k = −0,14 (conjunto), −1,41 (P1) y +0,12 (P2). **No hay evidencia de par restaurador:** su signo cambia y su valor es ≈ 0. En validación cruzada, Bk diverge (fit ω de −1091 %).

### 3.3 Incertidumbre y correlación (ajuste conjunto)

| Modelo | Parámetro | Valor | Error típico | Error típico inflado | Rango P1 – P2 |
|---|---|---|---|---|---|
| B | K | 1,282 | 0,018 | 0,23 | 1,10 – 1,28 |
| B | b | 0,670 | 0,021 | 0,28 | 0,40 – 0,60 |
| B | L | 0,09 (rejilla) | — | — | 0,06 – 0,12 |
| FC | K | 2,382 | 0,016 | 0,12 | 1,91 – 2,36 |
| FC | b | 1,355 | 0,045 | 0,34 | 0,89 – 1,69 |
| FC | τ | 0,145 | 0,003 | 0,026 | 0,136 – 0,149 |
| FC | Fc | 4,76 | 0,17 | 1,32 | 1,92 – 6,17 |
| FC | L | 0,08 (rejilla) | — | — | 0,06 – 0,08 |

- **Correlaciones:**
  - B: ρ(K, b) = 0,44.
  - C: correlaciones de 0,32 a 0,59.
  - FC: **ρ(b, Fc) = −0,985**; el resto, por debajo de 0,36. FB: **ρ(b, Fc) = −0,994**.
- **Número de condición de JᵀJ:** B 6,3; C 61; FB 3,1·10³; FC 6,0·10³.
- **Perfil de τ (FC, L = 0,08):** el SSR relativo es 1,40 con τ = 0,01; 1,10 con 0,08; 1,03 con 0,13; **1,00 con 0,20**; 1,04 con 0,30; 1,25 con 0,50.
  - **τ queda acotado de forma débil entre ≈ 0,10 y 0,30 s**: dentro de ese intervalo el coste varía menos de un 6 %.
  - En el ajuste libre τ = 0,145, también dentro del valle.
- **Perfil de τ (C lineal, L = 0,09):** es monótono con mínimo en τ → 0; con 0,30 s el SSR solo sube un 12 %.
  - **Sin fricción, el retardo puro y τ son intercambiables:** C se reduce a B.
- **Perfil de L:** véase `ID_identificabilidad`. Hay un mínimo claro entre 0,06 y 0,14 s en todos los modelos menos A.

### 3.4 Contraste con `procest`

- **Con InputOffset = 'estimate':** no converge a nada útil (P1D, fit 8 %; P2D degenerado).
- **Con el desplazamiento fijado en d/K del ajuste B:**
  - **P1D:** K = Kp/Tp1 = 1,287, b = 0,655, Td = 0,089 s, fit 55 % / 49 %. **Coincide con el modelo B estimado por error de salida** (1,282 / 0,670 / 0,09), lo que confirma de forma independiente la implementación.
  - **P2D:** Tp2 → 0. El segundo polo no es identificable con un modelo lineal, igual que τ en C.

## 4. Validación [C]

### 4.1 Validación cruzada (t ≥ 0; parámetros del otro piloto; d solo con t < 0)

| Modelo | P1 → P2: fit ω / fit θ / RMSE ω / RMSE θ | P2 → P1: fit ω / fit θ / RMSE ω / RMSE θ |
|---|---|---|
| A | −35 % / −643 % / 1,46 / 3,80 | 41 % / 20 % / 1,68 / 1,65 |
| B | **33 %** / −96 % / **0,72** / **1,00** | 45 % / −72 % / 1,55 / 3,54 |
| Bk | −1091 % / … / 12,9 / 20,0 | 37 % / −171 % / 1,78 / 5,57 |
| C | **34 %** / −89 % / **0,71** / **0,97** | 45 % / −77 % / 1,56 / 3,63 |
| FB | −14 % / −500 % / 1,24 / 3,07 | **50 %** / −68 % / **1,41** / 3,45 |
| FC | 8 % / −367 % / 1,00 / 2,39 | 46 % / −156 % / 1,52 / 5,27 |

**Lectura:**
- La predicción de ω es **mediocre** en todos los modelos (fit ≤ 50 %). La de θ es mala con un horizonte de 5–7 s.
- θ se desvía porque d, estimado con 2 s de base, y la adherencia determinan dónde se para la barra, y ningún modelo lo predice bien.
- **B y C** son los modelos más **estables entre pilotos**.
- **FC**, que es el que mejor ajusta, **valida peor** de P1 a P2. Sus parámetros de fricción no son transferibles: Fc vale 6,2 en un piloto y 1,9 en el otro.

### 4.2 Predicción a 0,5 s en datos no usados (P03A y lazo cerrado de P03B)

Mejora del RMSE frente al predictor de velocidad constante (media de los 10 registros):

| Modelo | ω | θ |
|---|---|---|
| A | −52 % | −45 % |
| B | −47 % | −47 % |
| Bk | −64 % | −62 % |
| C | −47 % | −47 % |
| FB | **+5 %** | −11 % |
| FC | −15 % | −36 % |

- **En lazo cerrado y con señales pequeñas, ningún modelo lineal predice mejor que "seguir igual".** La barra está casi siempre adherida o casi quieta, y los modelos lineales predicen un movimiento que no ocurre.
- **FB**, que incluye adherencia, es el único que no empeora frente al trivial.
- **P03A F1** (pulso de +5 µs, partiendo del apoyo a ≈ −8°): todos los modelos quedan entre −2 % y −54 %.
- **Diferencias de P03A que limitan la comparación:**
  - base 1075/1130, que el cambio de escala de u compensa;
  - cero relativo a cada calibración (≈ horizontal ±1°);
  - condiciones iniciales en el apoyo o dentro de la banda de fricción.

### 4.3 Residuos

Figura `ID_residuos`.
- **Autocorrelación:** muy alta en todos los modelos (ρ₁ de 0,94 a 0,99), muy lejos de un residuo blanco.
- **Correlación cruzada con u:** significativa (por encima del 99 %) en los modelos lineales.
- Esto indica **dinámica no modelada correlacionada con la entrada**: no linealidad del tipo adherencia o fricción.
- En FB y FC esa correlación baja, pero no desaparece.

## 5. Interpretación [H]

1. **Lo que está bien determinado.** En la banda útil para un PID (≈ 0,5–3 rad/s), todos los candidatos con retardo dan **prácticamente la misma fase**.
   - Fase: −151° a 1 rad/s, −172° a 2 rad/s y −183° a −193° a 3 rad/s.
   - **La magnitud difiere en un factor de 1,3 a 1,6** entre B y FC: \|G\| a 1 rad/s vale 1,06 (B) y 1,40 (FC); a 3 rad/s, 0,14 (B) y 0,22 (FC).
   - La ganancia de velocidad K/b es estable entre B y FC: 1,9 y 1,8 (°/s)/µs.
2. **Lo que no está determinado:**
   - **La separación entre el polo del actuador y el retardo.** Con modelo lineal, τ se va a 0 y L ≈ 0,09 s. Con fricción, τ ≈ 0,1–0,3 s y L ≈ 0,08 s.
   - **La separación entre viscosidad y fricción:** ρ(b, Fc) ≈ −0,99.
   - **La procedencia física de cada polo.** No hay base para atribuir −6,9 rad/s al motor y −1,36 rad/s a la mecánica: τ y L son intercambiables, y b y Fc también.
3. **K depende de cómo se modela la disipación.**
   - Si la fricción no se modela (B), el error de salida reparte su efecto en una K menor (≈ 1,3) y una b menor.
   - Si se modela (FC), K ≈ 2,4. Es coherente con la estimación independiente del revisor (1,9–2,9), con τ (0,15–0,30 frente a 0,145, valle de 0,10–0,30) y con b (0,7–1,8 frente a 1,36).
   - Mi Fc (4,8 °/s², como umbral único de adherencia y fricción) es mayor que su "fricción en movimiento" (1,6–2,0). Las definiciones no son iguales, y Fc está casi colineal con b.
   - **No lo he forzado hacia sus valores.** La coincidencia en K, τ y b se dio en el modelo con fricción, partiendo de tres arranques distintos.
4. **No hay par restaurador global** apreciable en ±8°: k ≈ 0, de signo variable.
5. **Comportamiento con señales pequeñas.** Está dominado por la adherencia, como muestra la predicción en lazo cerrado. Con un PID, eso favorece las oscilaciones de adherencia y deslizamiento (stick-slip) o los ciclos límite con el integrador, y deja un error estacionario de banda aproximada ±Fc/K (≈ 1–3 µs, según el piloto).

## 6. Modelo recomendado

**Modelo nominal para el diseño inicial del PID: B con retardo.**

G(s) = θ(s)/u(s) = **1,28 · e^{−0,09 s} / [s (s + 0,67)]**   [° por µs]

**Justificación:**
- es la estructura más simple que el retardo mejora y que no está sobreparametrizada (ρ(K, b) = 0,44);
- `procest` la confirma de forma independiente;
- es la más estable en la validación cruzada P1→P2 (fit ω 33 %, RMSE θ 1,0°);
- C no añade nada, porque se reduce a B.

Debe usarse con una **familia de incertidumbre** que cubra lo que los datos no distinguen:
- **Ganancia:** entre 1,0× y 1,9×. El extremo alto corresponde a la parte lineal de FC, G_FC = 2,38·e^{−0,08s}/[(0,145s+1)s(s+1,355)], que se recomienda como **segundo modelo de comprobación**.
- **Retardo total efectivo (L + τ):** 0,06 – 0,25 s.
- **Polo b:** 0,4 – 1,7 s⁻¹.
- **Fricción (perturbación no lineal):** equivalente de **1–3 µs** (Fc/K) con adherencia, más un **par de desequilibrio d de −3 a +4 °/s²** (≈ −2 a +3 µs) que depende de la posición o del ensayo. El integrador del PID tiene que compensarlo.

**No se recomienda:**
- A, porque ignora el retardo;
- Bk, porque es inestable en validación y no hay par restaurador;
- FC como modelo nominal de diseño, porque sus parámetros de fricción no son transferibles entre ensayos y la estructura lineal no cambia la fase. Sí sirve para simular y para comprobar robustez.

## 7. Qué falta para un modelo útil para el PID

1. **Repeticiones y simetría:** el modelo se apoya en dos dobletes del mismo signo.
   - Hacen falta dobletes NP y repetidos para fijar K/b y comprobar si \|u\| = 8 es representativo.
   - Lo más directo: A = 8 y 11, T = 0,5 s, PN y NP, dos repeticiones cada uno.
2. **Linealidad en amplitud:** K efectivo con 11 y 14 µs. Si crece con la amplitud, la fricción domina y el diseño debe contemplar ganancias variables.
3. **Banda de adherencia y desequilibrio d en función de la posición**, en especial en las referencias ±5° y ±10°. Es lo que determina la precisión del PID.
   - Se mide mejor con rampas lentas de u desde el reposo, que el firmware actual no tiene.
4. **Separar τ de L,** pero solo si el diseño necesita ancho de banda por encima de unos 3 rad/s. Por debajo, el retardo total de unos 0,1–0,2 s basta.
5. **Validar en lazo cerrado:** simular con el modelo y el PID provisional (1,75 / 0,25 / 1,75) las trayectorias ya registradas de P03A (7) y P03B, y compararlas con lo medido.
   - Puede hacerse ya con los datos existentes, sin ensayos nuevos.
   - Es el paso previo natural al diseño del PID.

## 8. Sentido físico (confirmación del operador)

> **Corrección (26/11, 20:36) [C]:** solo PWM1 (GPIO25) a 1055 µs, sin hélices y con PWM2 a 1000 µs, movió el **motor DERECHO**. **PWM1 = derecho y PWM2 = izquierdo**; se confirma la explicación de los "PWM cruzados".
>
> Con esa correspondencia, u > 0 sube el lado derecho y θ crece (θ > 0 = lado izquierdo abajo), y tras la parada cae el lado izquierdo, que tenía 1134 µs. Las dos cosas son coherentes con el empuje hacia arriba, que sigue sin medirse de forma directa.
>
> **Los modelos, K > 0 y los signos no cambian,** porque están definidos con los canales PWM1/PWM2. El texto siguiente es el original.

- **Motores:** M1/PWM1 es el izquierdo y M2/PWM2 el derecho.
- **Ángulo:** con θ > 0, M1 queda abajo y M2 arriba.
- **Lo medido es coherente:**
  - u > 0 (más PWM1, menos PWM2) hace crecer θ, es decir, baja M1 (P03A, P03B y la entrada de todos estos ajustes, con K > 0);
  - tras cada parada desde 1071/1134, sube el lado de M2.
- Ambas observaciones contradicen la idea de empuje hacia arriba de cada hélice.
- **Explicaciones a comprobar sin energizar [H]:**
  - el empuje va hacia abajo (sentido de giro o paso de las hélices);
  - PWM1 y PWM2 están cruzados con los motores.
- **Para el modelo y el PID no cambia nada:** K > 0 está definido con la u del firmware y el signo de las ganancias proviene de la respuesta medida.

## 9. Archivos

- **Código:**
  - `ID_P03B.m`: ajuste, validación, figuras y tablas;
  - `ID_resumen_tf.m`: funciones de transferencia, polos y diagrama de Bode.
- **Resultados (`resultados/`):** `ID_resultados.mat` (todo), `ID_ajustes.csv`, `ID_validacion_cruzada.csv`, `ID_prediccion_horizonte.csv`, `ID_funciones_transferencia.mat` y `ID_procest.mat`.
- **Figuras (`figuras/`, .fig y .png, abiertas en MATLAB):**
  - `ID_validacion_cruzada`: ω y θ de cada piloto predichos con los parámetros del otro;
  - `ID_residuos`: residuos del ajuste conjunto, su autocorrelación y su correlación con u;
  - `ID_identificabilidad`: perfiles de L y τ y matrices de correlación de C y FC;
  - `ID_prediccion_horizonte`: mejora frente al predictor trivial en los 10 registros de validación;
  - `ID_bode_candidatos`: respuesta en frecuencia de A, B, C, FB y FC (parte lineal; P1, P2 y conjunto).

## 10. Decisiones que el revisor puede cuestionar

- **Salida Gx (error de salida) en lugar de α derivada.** El R² sobre α y el fit sobre ω no son comparables. Un fit en ω del 70 % equivale a R² ≈ 0,91 en ω.
- **d como par constante por experimento:** absorbe el desequilibrio y la deriva. Sin d, ningún modelo explica la deriva de P2 en la base.
- **Fs = Fc:** una sola constante de fricción. Separarlas no está justificado con dos ensayos, porque ya hay colinealidad entre b y Fc.
- **Ventanas:** empiezan 1 s después de entrar en la base y no incluyen la parada final.
- **L en rejilla, no como parámetro continuo:** el coste es escalonado en L con un muestreo de 10 ms.
- **Errores típicos:** los "inflados" son una corrección aproximada, solo de orden 1. La dispersión entre P1 y P2 es la medida de incertidumbre más honesta.

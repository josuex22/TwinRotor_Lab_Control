# Twin Rotor de un grado de libertad

Modelo de posición angular para MATLAB y Simulink R2025b, con muestreo de 0,01 s. El archivo `TwinRotor_NoLineal.slx` contiene los parámetros nominales en su Model Workspace. Se puede abrir y simular directamente. La simulación inicial dura 30 s, ejecuta el PID con la secuencia A y tiene desactivados el filtro adicional, el adelanto, el ruido y la perturbación. Todo el proyecto funciona fuera de línea.

## Ejecutar el proyecto

Abre la carpeta del proyecto en MATLAB y ejecuta los comandos que correspondan. Las validaciones crean subcarpetas fechadas en `resultados` y `figuras` para conservar las ejecuciones anteriores.

```matlab
open_system('TwinRotor_NoLineal')
validar_planta
validar_lazo_cerrado
analisis_lineal
verificar_opciones
```

- `parametros_twin_rotor.m` devuelve la estructura nominal `q`. `simular_twin(q)` aplica esa estructura a una sola simulación y devuelve las señales con su vector de tiempo. Para las simulaciones desde el botón Run, se puede editar `q` en el Model Workspace.
- `crear_modelo(destino)` reconstruye el SLX en una carpeta nueva. Primero cierra el modelo del mismo nombre si está cargado. El generador comprueba que el destino esté libre.
- `leer_prueba.m` verifica las columnas y selecciona una sola corrida continua con la secuencia esperada. Por defecto busca los originales en Descargas. Si faltan, usa las muestras incluidas en `datos/corrida_1.mat` y `datos/corrida_2.mat`. Para usar otra ubicación, pasa la ruta a las funciones de validación.
- `comprobar_modelo.m` inspecciona las conexiones y ejecuta la configuración guardada. `explorar_robustez.m` compara escenarios definidos por el usuario. Las figuras se guardan como FIG editable y PNG de 220 ppp.
- El modelo usa Simulink y bloques MATLAB Function. `analisis_lineal.m` usa Control System Toolbox, verificado en la instalación R2025b.

## Planta, entradas y mediciones

La referencia final pasa por el límite de ±30° y una rampa de 10 °/s. El error y la velocidad medida alimentan el PID. El adelanto opcional actúa sobre la suma de P, I, D, feedforward y compensación de fricción, antes de los límites de los actuadores. El selector aplica el diferencial de los PWM calculados en el lazo o el diferencial experimental en la reproducción. Ambos pasan por un único retardo externo. La perturbación entra directamente como aceleración angular en °/s².

La planta almacena posición, velocidad e histéresis en tres bloques Unit Delay. Con velocidad actual ω, el paso calcula la fricción F tanh(ω/vf), la aceleración y la velocidad siguiente por Euler. Integra la posición con el promedio de ambas velocidades y usa ese incremento angular para actualizar el estado de Dahl. Los valores registrados corresponden al estado al comienzo de cada paso. Los parámetros iniciales proceden de la identificación suministrada y se mantuvieron durante la comparación.

| Parámetro | Valor | Parámetro | Valor |
|---|---:|---|---:|
| K | 2,01853641 | H | 13,0080014 |
| a | 0,727560471 | R | 16,0207262 |
| F | 12,1229726 | d | −2,32191778 |
| vf | 0,737939347 | L | 0,30 s |

En `Visualizacion y registro` se agrupan los scopes. En la estructura que devuelve `simular_twin`, `theta` se expresa en grados, `omega` en °/s, `acc`, `fric` y `pert` en °/s², y `z`, los PWM y las acciones de control en µs. `terminos` ordena sus columnas como P, I, D, FF, CF, bloqueo por velocidad, bloqueo por saturación y bloqueo por rampa. `u_antes` es la orden que recibe el saturador, `u_sat` es la orden limitada y `u_ef` es el diferencial después del redondeo de los dos motores. En reproducción, la señal efectivamente seleccionada se llama `u_planta`; los PWM calculados en la rama del PID se conservan para inspección.

## Corridas y condiciones iniciales

| Registro de datos | Filas totales | Muestras en modo 12 | Primer cambio desde inicio de control | Segundo cambio desde inicio de control | Muestras evaluadas |
|---|---:|---:|---:|---:|---:|
| esp32_20261201_142531_463883_datos.csv | 166649 | 5500 | 12,80 s, a −10° | 32,53 s, a +10° | 4220 |
| esp32_20261201_155545_055997_datos.csv | 16874 | 5500 | 13,88 s, a +10° | 34,28 s, a −10° | 4112 |

Los números de muestra fueron consecutivos. La separación entre marcas de tiempo varió entre 9995 y 10005 µs, con mediana de 10000 µs en ambas corridas. El instante cero de las gráficas corresponde al primer cambio de referencia. Desde ese instante se simula la corrida completa, incluida la posterior inversión, sin reiniciar estados entre tramos.

La posición y la velocidad iniciales provienen de la primera muestra evaluada. El promedio de los 5 s anteriores da u0 = −3,436 y +1,322 µs, respectivamente. Con z0 = u0 − d se obtienen −1,114 y +3,644 µs. Las primeras 30 salidas del retardo provienen de las 30 muestras reales anteriores al cambio, en orden cronológico. A partir del paso 30 sale exclusivamente el historial de la entrada elegida durante la simulación. En lazo cerrado, la rampa, la integral y el signo de la compensación arrancan con la muestra previa. El CSV aporta la referencia final y las condiciones iniciales; después, el controlador calcula los PWM.

## Resultados con los PWM experimentales

Los errores con signo se calculan como simulado menos real. Los picos positivo y negativo son el máximo y el mínimo global de velocidad de cada ventana.

| Prueba | RMSE θ (°) | RMSE ω (°/s) | MAE θ (°) | Máx. absoluto θ (°) | Error final θ (°) | Diferencia en pico positivo / negativo (°/s) |
|---|---:|---:|---:|---:|---:|---:|
| 1 | 0,563 | 0,564 | 0,469 | 1,336 | +0,167 | −0,634 / −1,168 |
| 2 | 1,187 | 0,774 | 1,017 | 2,406 | +1,982 | −1,707 / −2,981 |

Las diferencias máximas entre el SLX y la implementación independiente en MATLAB fueron cero para θ, ω y z en ambas corridas. Los valores reproducen los RMSE comunicados previamente sin volver a identificar parámetros.

## Controlador, firmware y comparación en lazo cerrado

Se revisaron `main.cpp`, `control_r2.h`, `actuador_p03b.h`, `config_p03b.h` y `protocolo_p03b.h` de la entrega P03B 2.0.4. El archivo de eventos de la prueba 2 declara P03B-ID **2.0.5**. Ese registro confirma GAN 1,45 / 0,70 / 1,00; rampa de 10 °/s; bases 1091 / 1138 µs; mínimos 1071 / 1065 µs; máximos 1150 / 1158 µs; FF de 0,15 µs/°; IC de 2 °/s; CF de 3 µs con umbrales 0,30° y 0,10° y umbral de velocidad 0,30 °/s; CFD activo y CR desactivado. Para la prueba 1 se usó la misma configuración y se contrastó contra su telemetría. El archivo disponible `Prueba1.m` identifica un modelo lineal; la recurrencia no lineal se reconstruyó a partir de la especificación.

La derivada usa −Kd·ω. El feedforward usa la referencia ya limitada por la rampa. La compensación de fricción conserva el signo entre los dos umbrales y se anula al cambiar de signo el error. Con CFD activo también se anula cuando la barra se acerca con una velocidad superior a 0,30 °/s. La integral se actualiza después de comprobar la acción total con la integral anterior. El bloqueo por saturación actúa si esa acción ya excede un límite y el incremento la empuja más hacia fuera; IC bloquea cuando ω·e > 0 y |ω| > 2 °/s. La integral queda acotada a los límites efectivos.

Con estos pisos y techos, la acción diferencial disponible sigue siendo de −20 a +20 µs. Cada PWM se redondea y limita individualmente. Con los dos motores se recupera u = (PWM1 − PWM2 + 47)/2. La suma de las bases es 2229 µs. La desviación máxima respecto de esa suma fue de 1 µs en la primera corrida y cero en la segunda. El diferencial conserva el posible medio microsegundo.

| Prueba | RMSE θ simulada–real (°) | RMSE ω simulada–real (°/s) | RMSE u efectiva (µs) | RMSE seguimiento a rampa, real / sim. (°) | Saturación real / sim. (s) |
|---|---:|---:|---:|---:|---:|
| 1 | 0,578 | 0,659 | 2,276 | 3,198 / 3,483 | 0 / 0 |
| 2 | 0,354 | 0,644 | 2,077 | 3,634 / 3,531 | 0 / 0 |

La prueba aislada del PID alimentó al controlador las mediciones reales. El RMSE de la orden limitada respecto a `output` fue de 0,032 y 0,039 µs. Ambos PWM coincidieron exactamente en el 98,72 % y el 97,64 % de las muestras. Las banderas de IC, anti-windup y compensación coincidieron en todas las muestras evaluadas. La condición de saturación no se activó en esos datos. La telemetría guarda la integral en décimas de microsegundo, el firmware usa aritmética de precisión simple y el intervalo medido, y la simulación usa doble precisión y un paso de 0,01 s. Estos resultados respaldan la reproducción de estas corridas; el fuente específico de 2.0.5 sigue pendiente de cotejo.

| Transición | Subida real / sim. (s) | Establecimiento real / sim. (s) | Sobreimpulso real / sim. (%) |
|---|---:|---:|---:|
| 1, 0 → −10° | 4,35 / 4,26 | Sin establecer / 18,19 | 14,66 / 4,27 |
| 1, −10 → +10° | 4,51 / 5,87 | 20,89 / 15,92 | 2,51 / 3,01 |
| 2, 0 → +10° | 3,36 / 3,86 | 20,18 / Sin establecer | 4,76 / 4,75 |
| 2, +10 → −10° | 6,14 / 5,87 | 19,87 / 15,21 | 4,40 / 2,77 |

La subida se mide entre los primeros cruces del 10 % y del 90 % del cambio entre consignas finales. El establecimiento parte de la orden y exige permanecer dentro de ±2 % de la amplitud hasta terminar el tramo. El CSV usa NaN si el tramo termina fuera de banda. Una entrada tardía puede tener poco tiempo de observación posterior. El sobreimpulso se mide en el sentido de avance. El error final de cada transición es la consigna final menos la posición media del último segundo. Se incluyen los tiempos de rampa en la respuesta; el RMSE de seguimiento compara la posición con la rampa. La saturación experimental usa la bandera registrada y la simulada cuenta las muestras cuya orden se recortó.

## Opciones y límites de interpretación

`q.secuencia` selecciona A, B, C, D o una serie propia (valores del 1 al 5). Las pruebas sintéticas usan `q.t1` y `q.t2`. Para una referencia personalizada, usa `q.refDatos = [tiempo, grados]` con tiempo creciente. Las validaciones cargan automáticamente los cambios de cada CSV. Las señales temporales se mantienen entre muestras. `q.pertDatos` recibe pares [s, °/s²] para pulsos positivos o negativos y escalones constantes. Un impulso finito de amplitud A y duración Δt tiene área A·Δt. `q.ruidoDatos` recibe [s, error angular en °, error de velocidad en °/s].

El filtro adicional utiliza h[k] = exp(−Ts/τ)·h[k−1] + (1−exp(−Ts/τ))·ω[k]. Es la actualización exponencial de primer orden para una entrada mantenida durante el paso, aplicada a la muestra actual. Su frecuencia de corte continua es 1/(2πτ). El adelanto usa Tustin, s = (2/Ts)(1−z⁻¹)/(1+z⁻¹), con T > 0 y 0 < α < 1. Los valores guardados sirven para ejecutar pruebas de opciones. El sensor nominal realimenta los estados del modelo directamente; el filtrado interno del MPU6050 no se modeló por separado. Durante las validaciones nominales, el filtro derivativo adicional y el adelanto estuvieron en bypass.

```matlab
q = parametros_twin_rotor();
q.secuencia = 3;
s = simular_twin(q);
plot(s.t,[s.ref_final s.ref_rampa s.theta])
legend('Referencia final','Rampa','Ángulo')
```

El adelanto se coloca después de las compensaciones y antes de los actuadores. Al habilitarlo, la lógica de anti-windup conserva la comprobación original a la salida del PID. Por ello, un recorte inducido por el adelanto puede quedar fuera de esa comprobación. Los campos `u_pid`, `u_antes`, `u_sat` y la bandera de bloqueo permiten estudiar esta diferencia antes de rediseñar la realimentación anti-windup.

`analisis_lineal.m` conserva las dos funciones de transferencia con retardo, polos, ceros, respuesta a un escalón de 1 µs y Bode. Para los márgenes usa la realimentación del PID ideal continuo y el retardo exacto de cada planta. Para el lugar de raíces aproxima el retardo con Padé de orden 3. Los márgenes obtenidos fueron 50,32° y 22,42 dB para el modelo B, y 57,13° y 17,92 dB para L. El PID digital con rampa, compensaciones, cuantización y saturación requiere la simulación no lineal para evaluar la respuesta temporal.

Se incluyen tangentes laterales en reposo para z* = −H/2, 0 y +H/2, con u* = d + z*. La pendiente de la dinámica de z respecto a la velocidad es (H − signo(ω)·z*)/R. Las dos direcciones coinciden para z* = 0. Al invertir la marcha con otro z*, cambia esa pendiente. Cada tangente corresponde a desplazamientos pequeños con la historia y el sentido indicados.

`explorar_robustez` acepta estructuras con `nombre` y `cambios`. Se probaron las cinco referencias, ruido, filtro, adelanto, un límite asimétrico, perturbaciones y un retardo diferente. En un escenario ilustrativo conjunto, K = 2,2, a = 0,8, F = 13, H = 12, R = 17, d = −2 y L = 0,25 s. En la prueba 1 el RMSE de seguimiento fue 3,362°, frente a 3,483° en el nominal. Esta variación solo comprueba el flujo de simulación. Las amplitudes admisibles de incertidumbre, una frecuencia de corte y las ganancias de un controlador futuro requieren evidencia propia.

Las dos corridas ya se habían usado para desarrollar el modelo. La diferencia de sobreimpulso en el primer descenso y el error final de +1,982° en la reproducción de la segunda corrida delimitan lo que puede predecirse con estos datos. El retardo de 300 ms alcanzó el límite de la identificación y representa un retardo equivalente. La fricción a baja velocidad, el filtrado de la medición y el retardo físico requieren ensayos independientes. Se mantuvieron las ganancias del perfil suministrado y todo el trabajo se realizó en simulación.

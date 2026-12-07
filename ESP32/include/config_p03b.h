// Configuración de Prueba_03B_Identificacion_Dinamica (firmware 2.0).
#pragma once

#include <stdint.h>

#define VERSION_FIRMWARE "P03B-ID 2.0.4"
// 2.0.4 (2026-11-27, DISENO_PID_R2): copia del 2.0.3 (que no se modifica). ÚNICO cambio: |REF| <= 30 grados
// (REF_ABS_MAX_DEG de 20 a 30) para la meta de ±30. Sin cambios: REF 3 grados dentro de LIM, LIM <= ±40, ley de
// control, actuador, protecciones, tramas y comandos.
// 2.0.3 (2026-11-27, DISENO_PID_R2): copia independiente del 2.0.2 (que no se modifica). La ley de control
// (control_r2.h) NO cambia. Nuevo, todo por comando y con valores por defecto IDÉNTICOS al 2.0.2:
//   * PMAX m1 m2: tope de PWM independiente por motor (por defecto 1150/1150; cotas absolutas 1150 y 1158).
//   * RAMPA v: rampa de la referencia en °/s (por defecto 5; 1 <= v <= 10).
//   * u en [max(-UMAX, pmin1-b1, b2-pmax2), min(UMAX, pmax1-b1, b2-pmin2)]; U_MAX_ABS_US sigue en 20.
//   * Cada PWM escrito con motores activos (fuera de la rampa de arranque) se acota también a [pmin_i, pmax_i].
//   * R2 REC ya no pone CFD 0: conserva el CFD vigente (R2 OFF sí lo pone a 0). R2 REC nunca toca Ki ni RAMPA.
//   * Trama PARAMS de 142 bytes: pwm_max (= motor 1) y, al final, pwm_max2.
// 2.0.1 (2026-11-27, DISENO_PID_R2): copia independiente del 2.0 con el controlador R2 en F2
// (control_r2.h): prealimentación FF, integración condicionada al movimiento IC, compensación de
// fricción condicionada a la velocidad CF y congelación del integrador en la rampa CR. Todo se
// configura por comando y está DESACTIVADO por defecto (sin comandos R2, la ley de control es la del
// 2.0). REF se acepta durante F2 (sin reiniciar el integrador) y el control de F2 admite hasta 55 s
// con comprobación del presupuesto total (<= 60 s - 2 s). Protecciones, tramas y DOB sin cambios
// (los complementos R2 solo actúan en el modo CONTROL de F2).
// 2.0 (2026-11-26): parte de P03A-PO 1.1. Sensor, filtro, tramas base y protecciones
// sin cambios. Nuevo: ángulo respecto de la horizontal con desfase de montaje en NVS;
// calibración del giróscopo independiente del cero angular; base, piso de PWM y
// referencia configurables; secuencia DOB (recentrado -> base -> doblete ->
// observación -> recuperación) con límite de excursión.

// ---------------- Sensor (idéntico a P01 / P03A) ----------------
constexpr int      PIN_SDA = 21;
constexpr int      PIN_SCL = 22;
constexpr uint32_t I2C_RELOJ_HZ = 400000;
constexpr uint16_t I2C_TIMEOUT_MS = 5;
constexpr uint32_t BAUDIOS_SERIAL = 115200;
constexpr size_t   SERIAL_TX_BUFFER = 4096;
constexpr uint32_t PERIODO_US = 10000;          // 100 Hz
constexpr uint32_t TOLERANCIA_DT_US = 1000;
constexpr uint8_t  MPU_DLPF_CFG = 3;            // 44/42 Hz
constexpr uint8_t  MPU_SMPLRT_DIV = 0;          // 1 kHz interno
constexpr uint8_t  MPU_GYRO_FS_SEL = 0;         // +/-250 grados/s
constexpr uint8_t  MPU_AFS_SEL = 0;             // +/-2 g
constexpr float    SENS_GIRO_LSB_DPS = 131.0f;
constexpr float    SENS_ACEL_LSB_G = 16384.0f;
constexpr uint16_t CALIB_MUESTRAS = 500;
constexpr float    CALIB_STD_GIRO_MAX_DPS = 0.5f;
constexpr float    CALIB_NORMA_ACEL_MIN_G = 0.90f;
constexpr float    CALIB_NORMA_ACEL_MAX_G = 1.10f;
constexpr float    TAU_FILTRO_S = 0.5f;

// ---------------- Desfase de montaje (NVS) ----------------
// theta_h = envolver180(ang_X - MONTAJE). Valor provisional calculado con los registros
// estáticos del 25-26/11 (n = 4, media circular, soporte de 0 grados + celular), +/-1 a 1,5 grados.
// Se escribe en NVS solo si no existe; después manda el valor guardado (comando MONTAJE).
constexpr float    MONTAJE_DEFECTO_DEG = 180.4f;
constexpr uint32_t MONTAJE_DEFECTO_FECHA = 20261126;
#define MONTAJE_DEFECTO_ORIGEN "REG2526NOV_N4_SOP0_CEL"   // <= 23 caracteres
constexpr const char *NVS_ESPACIO = "p03b";

// ---------------- ESC ----------------
constexpr uint8_t  PIN_MOTOR1 = 25;
constexpr uint8_t  PIN_MOTOR2 = 26;
constexpr uint8_t  CANAL_LEDC_MOTOR1 = 0;
constexpr uint8_t  CANAL_LEDC_MOTOR2 = 2;
constexpr uint32_t FRECUENCIA_PWM_HZ = 50;
constexpr uint8_t  RESOLUCION_PWM_BITS = 16;
constexpr uint32_t PERIODO_PWM_US = 1000000UL / FRECUENCIA_PWM_HZ;
constexpr uint32_t TIEMPO_ARMADO_MIN_MS = 3000;

// ---------------- Punto de operación ----------------
// PWM1 = base1 + u ; PWM2 = base2 - u
constexpr uint16_t PWM_PARADA_US = 1000;        // motores detenidos (confirmado)
// 2.0.3: tope por motor. Por defecto 1150/1150 (como el 2.0.2). El comando PMAX no puede superar las cotas
// absolutas: motor 1 (derecho, GPIO25) 1150; motor 2 (izquierdo, GPIO26) 1158 (pendiente de validación física
// entre 1151 y 1158 us; ver README_2_0_3.md).
constexpr uint16_t PWM_MAX_DEFECTO_US = 1150;
constexpr uint16_t PWM_MAX1_ABS_US = 1150;
constexpr uint16_t PWM_MAX2_ABS_US = 1158;
constexpr uint16_t PMAX_MIN_US = 1100;          // cota inferior del comando PMAX
constexpr uint16_t BASE1_DEFECTO_US = 1079;     // candidata de P03A (repeticiones)
constexpr uint16_t BASE2_DEFECTO_US = 1126;
constexpr uint16_t BASE_MIN_US = 1050;          // cotas del comando BASE
constexpr uint16_t BASE_MAX_US = 1140;
// Piso de PWM con motores activos (fuera de la rampa). Mínimo de M1 registrado con
// carga en P03A: 1067 us (1071 us sostenidos 20 s). 1065 us no está confirmado.
constexpr uint16_t PMIN_DEFECTO_US = 1065;
constexpr uint16_t PMIN_ABS_US = 1050;          // cota inferior del comando PMIN
constexpr float    U_MAX_ABS_US = 20.0f;        // |u| configurable (UMAX) <= 20 us
constexpr uint16_t RAMPA_US_POR_MUESTRA = 1;    // 100 us/s hacia el PWM base

// ---------------- Protecciones ----------------
constexpr uint32_t COMUNIC_TIMEOUT_MS = 1000;
constexpr uint32_t T_MAX_MOTORES_MS = 60000;
constexpr uint32_t MARGEN_TIEMPO_MS = 2000;     // la secuencia DOB debe caber en 60 s - 2 s
constexpr uint8_t  ERRORES_SENSOR_MAX = 3;
constexpr float    LIM_ABS_MAX_DEG = 40.0f;
constexpr float    REF_ABS_MAX_DEG = 30.0f;     // 2.0.4: 30 (2.0.3 y anteriores: 20)
constexpr float    REF_MARGEN_LIM_DEG = 3.0f;   // la referencia debe quedar 3 grados dentro de LIM

// ---------------- F2 (como P03A 1.1) ----------------
constexpr uint32_t F2_PRE_MS = 1000;
constexpr uint32_t F2_PRE_MAX_MS = 2000;
constexpr uint32_t F2_CTRL_MAX_MS = 55000;      // 2.0.1: 55 s (2.0: 30 s); presupuesto total comprobado
constexpr uint32_t F3_CONG_MAX_MS = 20000;
constexpr float    RAMPA_REF_DEG_S = 5.0f;      // por defecto (2.0.3: comando RAMPA); parte del ángulo medido
constexpr float    RAMPA_REF_MIN_DEG_S = 1.0f;
constexpr float    RAMPA_REF_MAX_DEG_S = 10.0f;
constexpr uint16_t MUESTRAS_VENTANA = 100;      // 1 s: media de u y comprobación de reposo
constexpr float    REF_DEFECTO_DEG = 0.0f;

// ---------------- Secuencia DOB (valores por defecto; comando SEQ / REPOSO / EXC) --------
constexpr float    DOB_AMP_MAX_US = 14.0f;      // plan P03B: 8, 11 y 14 us
constexpr uint32_t DOB_T_MIN_MS = 200;
constexpr uint32_t DOB_T_MAX_MS = 2000;         // plan: 1000 y 1500 ms
constexpr uint32_t SEQ_REC_MIN_MS = 6000;       // recentrado mínimo
constexpr uint32_t SEQ_REC_MAX_MS = 20000;      // recentrado máximo
constexpr uint32_t SEQ_TRANS_MS = 500;          // u: del control a u0 en rampa lineal
constexpr uint32_t SEQ_BASE_MS = 3000;          // en u0 (PWM base) antes del doblete
constexpr uint32_t SEQ_EXTRA_MS = 2000;         // espera adicional si no hay reposo
constexpr uint32_t SEQ_OBS_MS = 5000;           // observación tras el doblete
constexpr uint32_t SEQ_RECUP_MS = 10000;        // recuperación con el controlador (0 = sin ella)
constexpr float    REPOSO_RANGO_DEG = 1.5f;     // rango de theta en el último 1 s
constexpr float    REPOSO_GX_DPS = 3.0f;        // |Gx| máximo en el último 1 s
constexpr float    VENT_INI_DEG = 3.0f;         // |theta - ref| para iniciar el doblete
constexpr float    TOL_REC_DEG = 2.0f;          // convergencia del recentrado
constexpr uint32_t T_SOST_REC_MS = 1500;        // tiempo sostenido dentro de TOL_REC y REPOSO_GX
constexpr float    EXC_DEFECTO_DEG = 8.0f;      // |theta - theta0| máximo en doblete + observación
constexpr float    RECUP_VENT_DEG = 12.0f;      // |theta - ref| máximo para iniciar la recuperación

// ---------------- Controlador R2 (2.0.1; solo en CONTROL de F2) ----------------
// Valores por defecto: TODO DESACTIVADO (equivale a la ley del 2.0). "R2 REC" carga los recomendados
// por DISENO_PID_R2 (FF 0,15; IC 2 °/s; CF 3 µs 0,3/0,1 con |Gx| <= 0,3 °/s). CR (integrador congelado
// en la rampa) resultó redundante con IC: no forma parte de R2 REC; se activa aparte con "CR 1".
constexpr float R2_CFF_MAX = 2.0f;              // |FF| <= 2 µs/°
constexpr float R2_VCI_MAX = 20.0f;             // umbral de IC <= 20 °/s
constexpr float R2_FFC_MAX = 6.0f;              // CF <= 6 µs (la fricción identificada es de ≈ 5 µs)
constexpr float R2_FC_UMBRAL_MAX = 3.0f;        // umbrales de CF <= 3°
constexpr float R2_FC_VMAX_MAX = 20.0f;
constexpr float R2_REC_CFF = 0.15f;
constexpr float R2_REC_VCI = 2.0f;
constexpr float R2_REC_FFC = 3.0f;
constexpr float R2_REC_FC_ON = 0.3f;
constexpr float R2_REC_FC_OFF = 0.1f;
constexpr float R2_REC_FC_VMAX = 0.3f;
constexpr bool  R2_REC_CR = false;              // redundante con IC (DISENO_PID_R2, R2_sin_CR_resumen.csv)

// Cotas de las ganancias (se fijan por comando GAN)
constexpr float KP_MAX = 20.0f;
constexpr float KI_MAX = 10.0f;
constexpr float KD_MAX = 20.0f;

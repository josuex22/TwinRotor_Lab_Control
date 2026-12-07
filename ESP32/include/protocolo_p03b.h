// Protocolo serie de Prueba_03B (binario, little-endian). Debe coincidir con
// herramientas/registro_p03b.py.
// 2.0.1: tramas IDÉNTICAS al 2.0 (mismo registrador). Solo se usan los bits 13-15 de 'seguridad'
// (antes libres) y los parámetros R2 se informan por TRAMA_TEXTO ("R2: ...").
//
// Trama: 0xA5 0x5A | tipo | largo | carga | CRC-16/CCITT-FALSE (igual que P01/P03A).
// TEXTO, CALIB y CONFIG son idénticas a P01/P03A. DATOS (0x21), PARAMS (0x25) y
// DOBLETE (0x26) son nuevas, con tipos distintos para no confundir registros.
#pragma once

#include <stdint.h>

constexpr uint8_t SYNC1 = 0xA5;
constexpr uint8_t SYNC2 = 0x5A;

enum TipoTrama : uint8_t {
  TRAMA_TEXTO = 0x02,
  TRAMA_CALIB = 0x03,
  TRAMA_CONFIG = 0x04,
  TRAMA_DATOS = 0x21,
  TRAMA_PARAMS = 0x25,
  TRAMA_DOBLETE = 0x26,
};

// Banderas del sensor (como P01/P03A)
enum Bandera : uint16_t {
  B_I2C_ERROR = 1u << 0, B_REPETIDO = 1u << 1, B_RETRASO = 1u << 2, B_PERIODO_PERDIDO = 1u << 3,
  B_SAT_ACEL = 1u << 4, B_SAT_GIRO = 1u << 5, B_TX_DESCARTE = 1u << 6, B_SIN_CALIBRAR = 1u << 7,
  B_CALIBRANDO = 1u << 8, B_REINICIO_I2C = 1u << 9, B_NORMA_ACEL = 1u << 10, B_FILTRO_REINICIADO = 1u << 11,
};

// Seguridad y estado del actuador (u16). Bits 0-9 iguales que en P03A.
enum BanderaSeg : uint16_t {
  S_LIMITE = 1u << 0,        // ángulo fuera de los límites generales -> parada enclavada
  S_COMUNIC = 1u << 1,       // pérdida de comunicación -> parada enclavada
  S_SENSOR = 1u << 2,        // lecturas inválidas seguidas -> parada enclavada
  S_TIEMPO = 1u << 3,        // tiempo máximo con motores -> parada enclavada
  S_MANUAL = 1u << 4,        // parada manual (S)
  S_SAT_U = 1u << 5,         // u limitada a [u_lo, u_hi] en esta muestra
  S_RAMPA = 1u << 6,         // PWM enviado distinto del ordenado (rampa)
  S_SIN_LIMITES = 1u << 7,   // límites angulares no configurados
  S_ANTIWINDUP = 1u << 8,    // integración detenida en esta muestra
  S_FIN_FASE = 1u << 9,      // fin normal de una fase (motores a PWM de parada)
  S_EXCURSION = 1u << 10,    // |theta - theta0| > excursión máxima durante doblete/observación
  S_SIN_REPOSO = 1u << 11,   // en BASE_REPOSO: aún no se cumple el reposo razonable
  S_DOB_OMITIDO = 1u << 12,  // la secuencia terminó sin aplicar el doblete
  // 2.0.1 (bits antes libres; el registrador 2.0 no los nombra, pero guarda el valor bruto 'seguridad'):
  S_IC = 1u << 13,           // integración suspendida por movimiento hacia la referencia (IC)
  S_CR = 1u << 14,           // integración suspendida por la rampa de la referencia (CR)
  S_CF = 1u << 15,           // compensación de fricción activa en esta muestra (signo: el de err)
};

enum Modo : uint8_t {
  M_DESARMADO = 0, M_ARMANDO = 1, M_LISTO = 2, M_RAMPA_BASE = 3, M_BASE_PRE = 4,
  M_RECENTRADO = 5, M_TRANSICION = 6, M_BASE_REPOSO = 7, M_DOBLETE_1 = 8, M_DOBLETE_2 = 9,
  M_OBSERVACION = 10, M_RECUPERACION = 11, M_CONTROL = 12, M_CONGELADO = 13, M_PARADA_SEG = 14,
};

// Resultado de un doblete (TRAMA_DOBLETE)
enum ResultadoDob : uint8_t {
  R_EN_CURSO = 0, R_COMPLETO = 1, R_EXCURSION = 2, R_OMITIDO_RECENTRADO = 3, R_OMITIDO_REPOSO = 4,
  R_OMITIDO_PWM = 5, R_PROTECCION = 6, R_MANUAL = 7,
};

#pragma pack(push, 1)
struct CargaDatos {          // 74 bytes, Python '<IIH7hHHBBH6f3h6H'
  uint32_t muestra;
  uint32_t t_us;
  uint16_t dt_us;            // saturado a 65535
  int16_t  ax, ay, az, temp, gx, gy, gz;   // registros originales
  uint16_t banderas;         // sensor
  uint16_t seguridad;        // BanderaSeg
  uint8_t  id_calib;         // calibración del giróscopo (0 = sin calibrar)
  uint8_t  modo;
  uint16_t id_dob;           // número de secuencia DOB desde el arranque (0 = ninguna)
  float    ang_acel_x_deg;   // absoluto, como P01
  float    ang_comp_x_deg;   // absoluto, como P01
  float    ang_h_deg;        // filtro respecto de la horizontal: envolver180(comp - montaje)
  float    gx_corr_dps;      // Gx con el sesgo del giróscopo restado
  float    ref_deg;          // referencia instantánea
  float    err_deg;          // ref - ang_h
  int16_t  u_x10;            // u aplicada, décimas de us
  int16_t  i_x10;            // término integral, décimas de us
  int16_t  u0_x10;           // u de reposo de la secuencia DOB (0 = PWM base)
  uint16_t pwm1_ord, pwm2_ord;   // PWM ordenados
  uint16_t pwm1_env, pwm2_env;   // PWM escritos en el LEDC (equivalente en us)
  uint16_t base1, base2;         // PWM base vigentes
};

struct CargaCalib {          // 76 bytes, igual que P01/P03A
  uint8_t id_calib; uint8_t aceptada; uint16_t n_validas;
  float sesgo_giro_raw[3]; float std_giro_raw[3]; float media_acel_raw[3]; float std_acel_raw[3];
  float ang_acel_ref_deg[3]; float temp_media_c; uint32_t t_inicio_us; uint32_t t_fin_us;
};

struct CargaConfig {         // 67 bytes, igual que P01/P03A
  char version[16]; uint8_t dir_i2c; uint8_t who_am_i; uint8_t reg_pwr_mgmt_1; uint8_t reg_smplrt_div;
  uint8_t reg_config; uint8_t reg_gyro_config; uint8_t reg_accel_config; uint8_t pin_sda; uint8_t pin_scl;
  uint32_t periodo_us; uint32_t i2c_hz; uint32_t baudios; float sens_acel_lsb_g; float sens_giro_lsb_dps;
  float tau_filtro_s; uint16_t calib_muestras; float calib_std_giro_max_dps; float calib_norma_min_g;
  float calib_norma_max_g; uint8_t dlpf_cfg; uint8_t smplrt_div; uint8_t gyro_fs_sel; uint8_t afs_sel;
};

struct CargaParams {         // 2.0.3: 142 bytes, Python '<6H5fB6ffBI24sIHB7H4fHfBBfBH' (2.0.2: 140, sin pwm_max2)
  uint16_t pwm_parada, pwm_max, base1, base2, pmin1, pmin2;   // 2.0.3: pwm_max = tope del motor 1
  float    u_max, u_lo, u_hi, lim_min, lim_max;
  uint8_t  limites_ok;
  float    kp, ki, kd, ref_final, rampa_ref, tau_filtro;
  float    montaje_deg;
  uint8_t  montaje_nvs;      // 1 = leído/escrito en NVS; 0 = valor por defecto sin NVS (fallo)
  uint32_t montaje_fecha;    // AAAAMMDD
  char     montaje_origen[24];
  uint32_t t_max_motores_ms;
  uint16_t comunic_timeout_ms;
  uint8_t  rampa_us_muestra;
  uint16_t rec_min_ms, rec_max_ms, trans_ms, base_ms, extra_ms, obs_ms, recup_ms;
  float    reposo_rango_deg, reposo_gx_dps, vent_ini_deg, tol_rec_deg;
  uint16_t t_sost_rec_ms;
  float    exc_deg;
  uint8_t  exc_recuperar;    // 0 = parada enclavada, 1 = pasar a recuperación
  uint8_t  u0_congelado;     // 0 = u0 = 0 (PWM base), 1 = u0 = media de u del último 1 s de recentrado
  float    recup_vent_deg;
  uint8_t  reservado;
  uint16_t pwm_max2;         // 2.0.3: tope del motor 2 (izquierdo)
};

struct CargaDoblete {        // 91 bytes, Python '<HBBfHbBfII9fIBBH3f2HIHB'
  uint16_t id_dob;
  uint8_t  evento;           // 1 = inicio del doblete (condiciones iniciales), 2 = fin de doblete y observación
  uint8_t  resultado;        // ResultadoDob
  float    amp_us;
  uint16_t t_pulso_ms;
  int8_t   orden;            // +1: primero +A ; -1: primero -A
  uint8_t  u0_congelado;
  float    u0_us;
  uint32_t t_us;             // instante del evento (muestra del ESP32)
  uint32_t muestra;
  float    theta0_deg;       // ángulo al iniciar el doblete
  float    theta_media_1s;   // media del último 1 s en base
  float    theta_rango_1s;   // máx - mín del último 1 s en base
  float    gx0_dps;          // Gx al iniciar
  float    gx_max_1s;        // |Gx| máximo del último 1 s en base
  float    ref_deg;          // referencia del recentrado
  float    i_fin_rec_us;     // término integral al terminar el recentrado
  float    u_media_rec_us;   // media de u en el último 1 s de recentrado
  float    u_fin_rec_us;     // u aplicada en la última muestra del recentrado
  uint32_t t_rec_ms;         // duración real del recentrado
  uint8_t  convergido;       // 1 si el recentrado cumplió TOL_REC sostenido
  uint8_t  reposo_ok;        // 1 si se cumplió el reposo razonable
  uint16_t t_base_ms;        // tiempo real en u0 antes del doblete
  float    theta_min_deg;    // durante doblete + observación (evento 2)
  float    theta_max_deg;
  float    exc_max_deg;      // max |theta - theta0|
  uint16_t pwm1_min, pwm2_max;   // durante el doblete
  uint32_t t_motores_ms;     // tiempo con motores en el evento
  uint16_t muestras_dob;     // muestras en doblete + observación
  uint8_t  reservado;
};
#pragma pack(pop)

static_assert(sizeof(CargaDatos) == 74, "CargaDatos");
static_assert(sizeof(CargaCalib) == 76, "CargaCalib");
static_assert(sizeof(CargaConfig) == 67, "CargaConfig");
static_assert(sizeof(CargaParams) == 142, "CargaParams");
static_assert(sizeof(CargaDoblete) == 91, "CargaDoblete");

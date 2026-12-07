// DISENO_PID_R2 - firmware P03B-ID 2.0.4 (copia del 2.0.3; el 2.0.3 no se modifica)
// Cambio del 2.0.4: |REF| <= 30 grados (REF_ABS_MAX_DEG en config_p03b.h). Nada más cambia.
//
// ---- 2.0.3 (copia del 2.0.2; el 2.0.2 no se modifica)
// Cambios del 2.0.3 respecto del 2.0.2 (ley de control_r2.h sin cambios; valores por defecto = 2.0.2):
//   * PMAX m1 m2 (motores detenidos): tope de PWM por motor; cotas PWM_MAX1_ABS_US (1150) y PWM_MAX2_ABS_US (1158).
//   * RAMPA v (motores detenidos): rampa de la referencia, 1..10 °/s (por defecto 5).
//   * Límites de u y PWM por motor en include/actuador_p03b.h (verificado en el PC); cada PWM escrito con motores
//     activos fuera de la rampa de arranque se acota además a [pmin_i, pmax_i].
//   * R2 REC conserva el CFD vigente (en el 2.0.2 lo ponía a 0); R2 OFF lo pone a 0. Ni R2 REC ni R2 OFF tocan
//     GAN ni RAMPA.
//   * PARAMS (142 bytes): pwm_max = tope del motor 1; pwm_max2 al final. INFO añade "PWM max m1/m2, rampa v".
//
// Cambio del 2.0.2 respecto del 2.0.1 (todo lo demás es idéntico, incluidos límites, protecciones y tramas):
//   * Comando CFD 0|1 (solo con motores detenidos): regla de la condición de velocidad de la CF.
//     CFD 0 (por defecto, y tras R2 REC / R2 OFF): s = 0 si |Gx| > vmax (2.0.1).
//     CFD 1: s = 0 si |Gx| > vmax y Gx·err > 0 (propuesta de Claude convencional; ver control_r2.h).
//     El estado se informa al final de la línea "R2: ..." como "| CFD si|no".
//
// Cambios del 2.0.1 respecto del 2.0 (todo lo demás es idéntico):
//   * Controlador R2 en el modo CONTROL de F2 (include/control_r2.h): prealimentación FF,
//     integración condicionada al movimiento IC, compensación de fricción CF condicionada a la
//     velocidad y congelación del integrador en la rampa CR. Comandos FF, IC, CF, CR y R2
//     (REC | OFF | consulta). Por defecto todo desactivado: la ley es la del 2.0.
//     Antiwindup sobre la acción total; u acotada a [uLo, uHi] (límites reales de los actuadores).
//   * REF se acepta durante F2 (RAMPA_BASE, BASE_PRE y CONTROL): refInst sigue en rampa desde su
//     valor actual y el integrador NO se reinicia.
//   * F2 admite hasta 55 s de control; se rechaza si rampa + base previa + control + congelado
//     supera 60 s - 2 s. Protecciones (LIM, comunicación, sensor, 60 s, S) sin cambios.
//   * Tramas sin cambios; bits 13-15 de 'seguridad': IC, CR y CF activos. DOB sin complementos R2.
//
// ---- Descripción heredada del 2.0:
// Prueba_03B_Identificacion_Dinamica - firmware P03B-ID 2.0
//
// Parte de Prueba_03A_Punto_Operacion (P03A-PO 1.1). Sin cambios: lectura del MPU a
// 100 Hz, configuración, filtro complementario, calibración (criterios de aceptación),
// tramas con CRC, rampa a la base, protecciones y parada a 1000 us.
//
// Novedades del 2.0:
//   * Ángulo respecto de la horizontal: theta_h = envolver180(ang_comp_X - montaje),
//     con el desfase de montaje guardado en NVS (comando MONTAJE). No hace falta
//     colocar la barra a 0 grados.
//   * C calibra solo el sesgo del giróscopo (barra quieta en cualquier ángulo,
//     motores detenidos). Ya no fija el cero angular.
//   * Base (BASE), piso de PWM (PMIN) y referencia (REF) configurables por software.
//     u queda acotada a [u_lo, u_hi] para respetar 1150 us y el piso de cada motor.
//   * Secuencia DOB A T orden (un doblete por comando):
//       rampa -> RECENTRADO (PID provisional, ref en rampa de 5 grados/s)
//             -> TRANSICION (u en rampa lineal hasta u0) -> BASE_REPOSO (u0, ~3 s, reposo razonable)
//             -> DOBLETE_1 (u0 +/- A, T) -> DOBLETE_2 (u0 -/+ A, T) -> OBSERVACION (u0, 5 s)
//             -> RECUPERACION (PID, si las condiciones lo permiten) -> parada (1000 us)
//     Límite de excursión |theta - theta0| <= EXC durante doblete y observación,
//     además de los límites generales LIM (sin cambios).
//
//   PWM1 = base1 + u ; PWM2 = base2 - u
//
// Protecciones con motores activos (sin cambios respecto de P03A): límites angulares,
// comunicación (1 s), sensor (3 lecturas inválidas), 60 s con motores y S manual.
// Las paradas por protección quedan enclavadas (PARADA_SEG) hasta ACK. Sin pulsos hasta ARM.

#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>
#include <math.h>
#include "config_p03b.h"
#include "protocolo_p03b.h"
#include "control_r2.h"
#include "actuador_p03b.h"

// ===================================================================== Sensor (P01)
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_WHO_AM_I = 0x75;

static uint8_t dirMpu = 0;
static uint8_t whoAmI = 0;
static bool mpuListo = false;
static uint32_t tReintentoMs = 0;
static CargaConfig config{};

static uint32_t numMuestra = 0;
static uint32_t tProximo = 0;
static uint32_t tLecturaAnterior = 0;
static bool hayLecturaAnterior = false;
static uint8_t bufAnterior[14];
static bool hayBufAnterior = false;
static uint16_t banderasPendientes = 0;
static uint16_t erroresSeguidosI2C = 0;
static int16_t ultimoRaw[7] = {0};

static float sesgoGiro[3] = {0, 0, 0};
static uint8_t idCalib = 0;
static CargaCalib ultimaCalib{};
static bool calibrando = false;
static uint16_t calibValidas = 0, calibInvalidas = 0;
static double sumG[3], sumG2[3], sumA[3], sumA2[3], sumT;
static uint32_t tCalibInicio = 0;

static float angCompX = 0;
static bool filtroIniciado = false;
static uint32_t tFiltroAnterior = 0;
static float angH = NAN;                 // último ángulo respecto de la horizontal
static float gxUltimo = 0;

// ===================================================================== Montaje (NVS)
static Preferences prefs;
static float montaje = MONTAJE_DEFECTO_DEG;
static bool montajeNvs = false;
static uint32_t montajeFecha = MONTAJE_DEFECTO_FECHA;
static char montajeOrigen[24] = MONTAJE_DEFECTO_ORIGEN;

// ===================================================================== Actuador
static Modo modo = M_DESARMADO;
static uint16_t pwmCmd[2] = {0, 0};
static uint16_t pwmEnv[2] = {0, 0};
static uint16_t pwmOrd[2] = {0, 0};
static uint16_t base1 = BASE1_DEFECTO_US, base2 = BASE2_DEFECTO_US;
static uint16_t pmin1 = PMIN_DEFECTO_US, pmin2 = PMIN_DEFECTO_US;
static uint16_t pmax1 = PWM_MAX_DEFECTO_US, pmax2 = PWM_MAX_DEFECTO_US;   // 2.0.3: tope por motor (PMAX)
static float rampaRef = RAMPA_REF_DEG_S;                                  // 2.0.3: rampa de la referencia (RAMPA)
static float uMax = U_MAX_ABS_US, uLo = -U_MAX_ABS_US, uHi = U_MAX_ABS_US;
static float uAplicada = 0, iTerm = 0;
static float kp = 0, ki = 0, kd = 0;
static float limMin = 0, limMax = 0;
static bool limitesOk = false;
static float refFinal = REF_DEFECTO_DEG, refInst = NAN;
// Controlador R2 (2.0.1): por defecto desactivado
static float r2Cff = 0.0f, r2Vci = 0.0f, r2Ffc = 0.0f, r2FcOn = R2_REC_FC_ON, r2FcOff = R2_REC_FC_OFF, r2FcVmax = 0.0f;
static bool r2FcDir = false;   // 2.0.2: regla de velocidad de la CF (false = 2.0.1; true = solo si Gx·err > 0). CFD 0|1
static bool r2Cr = false;
static int8_t r2Sfc = 0;
static uint8_t fase = 0;                 // 2 = F2, 3 = DOB
static uint32_t tModoUs = 0, tMotoresUs = 0, tCtrlPrevUs = 0;
static uint32_t tArmadoMs = 0, tUltimaLineaMs = 0;
static uint16_t erroresSensor = 0;
static uint16_t segPendiente = 0;

// F2 (como P03A)
static uint32_t ctrlMs = 0, congMs = 0, preF2Ms = F2_PRE_MS;
static float uCongelada = 0;

// Ventana de 1 s
static float uHist[MUESTRAS_VENTANA], thHist[MUESTRAS_VENTANA], gxHist[MUESTRAS_VENTANA];
static uint16_t uHistN = 0, uHistI = 0, vHistN = 0, vHistI = 0;

// Secuencia DOB: parámetros
static uint32_t recMinMs = SEQ_REC_MIN_MS, recMaxMs = SEQ_REC_MAX_MS, transMs = SEQ_TRANS_MS;
static uint32_t baseMs = SEQ_BASE_MS, extraMs = SEQ_EXTRA_MS, obsMs = SEQ_OBS_MS, recupMs = SEQ_RECUP_MS;
static float reposoRango = REPOSO_RANGO_DEG, reposoGx = REPOSO_GX_DPS, ventIni = VENT_INI_DEG, tolRec = TOL_REC_DEG;
static uint32_t tSostRecMs = T_SOST_REC_MS;
static float excMax = EXC_DEFECTO_DEG;
static bool excRecuperar = false;
static bool u0Congelado = false;
static float recupVent = RECUP_VENT_DEG;
// Secuencia DOB: estado
static float dobA = 0, u0 = 0, uTransIni = 0, theta0 = 0;
static uint32_t dobT = 0;
static int8_t dobOrden = 1;
static uint16_t idDob = 0;
static bool dobFinPendiente = false;
static uint32_t nSost = 0;
static CargaDoblete dob{};

static char linea[128];
static uint8_t largoLinea = 0;

// ===================================================================== Tramas
static uint16_t crc16(const uint8_t *d, size_t n, uint16_t crc) {
  for (size_t i = 0; i < n; i++) {
    crc ^= (uint16_t)d[i] << 8;
    for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
  }
  return crc;
}

static bool enviarTrama(uint8_t tipo, const void *carga, uint8_t largo) {
  if ((size_t)Serial.availableForWrite() < (size_t)(6 + largo)) return false;
  uint8_t cab[4] = {SYNC1, SYNC2, tipo, largo};
  uint16_t crc = crc16(&cab[2], 2, 0xFFFF);
  crc = crc16((const uint8_t *)carga, largo, crc);
  const uint8_t pie[2] = {(uint8_t)(crc & 0xFF), (uint8_t)(crc >> 8)};
  Serial.write(cab, 4);
  Serial.write((const uint8_t *)carga, largo);
  Serial.write(pie, 2);
  return true;
}

static void enviarTramaEspera(uint8_t tipo, const void *carga, uint8_t largo, uint32_t esperaMs) {
  const uint32_t t0 = millis();
  while (!enviarTrama(tipo, carga, largo) && millis() - t0 < esperaMs) delay(1);
}

static void texto(const char *fmt, ...) {
  char buf[200];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (n < 0) return;
  if (n > (int)sizeof(buf) - 1) n = sizeof(buf) - 1;
  if (!enviarTrama(TRAMA_TEXTO, buf, (uint8_t)n)) banderasPendientes |= B_TX_DESCARTE;
}

static void enviarParams() {
  CargaParams p{};
  p.pwm_parada = PWM_PARADA_US; p.pwm_max = pmax1; p.pwm_max2 = pmax2; p.base1 = base1; p.base2 = base2;
  p.pmin1 = pmin1; p.pmin2 = pmin2;
  p.u_max = uMax; p.u_lo = uLo; p.u_hi = uHi; p.lim_min = limMin; p.lim_max = limMax;
  p.limites_ok = limitesOk ? 1 : 0;
  p.kp = kp; p.ki = ki; p.kd = kd; p.ref_final = refFinal; p.rampa_ref = rampaRef; p.tau_filtro = TAU_FILTRO_S;
  p.montaje_deg = montaje; p.montaje_nvs = montajeNvs ? 1 : 0; p.montaje_fecha = montajeFecha;
  strncpy(p.montaje_origen, montajeOrigen, sizeof(p.montaje_origen));
  p.t_max_motores_ms = T_MAX_MOTORES_MS; p.comunic_timeout_ms = COMUNIC_TIMEOUT_MS;
  p.rampa_us_muestra = RAMPA_US_POR_MUESTRA;
  p.rec_min_ms = recMinMs; p.rec_max_ms = recMaxMs; p.trans_ms = transMs; p.base_ms = baseMs;
  p.extra_ms = extraMs; p.obs_ms = obsMs; p.recup_ms = recupMs;
  p.reposo_rango_deg = reposoRango; p.reposo_gx_dps = reposoGx; p.vent_ini_deg = ventIni; p.tol_rec_deg = tolRec;
  p.t_sost_rec_ms = tSostRecMs; p.exc_deg = excMax; p.exc_recuperar = excRecuperar ? 1 : 0;
  p.u0_congelado = u0Congelado ? 1 : 0; p.recup_vent_deg = recupVent;
  enviarTramaEspera(TRAMA_PARAMS, &p, sizeof(p), 20);
}

// ===================================================================== I2C y MPU (P01)
static bool escribirReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(dirMpu);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool leerRegs(uint8_t dir, uint8_t reg, uint8_t *dst, uint8_t n) {
  Wire.beginTransmission(dir);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(dir, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) dst[i] = (uint8_t)Wire.read();
  return true;
}

static void iniciarBus() {
  Wire.begin(PIN_SDA, PIN_SCL, I2C_RELOJ_HZ);
  Wire.setTimeOut(I2C_TIMEOUT_MS);
}

static bool detectarMpu() {
  const uint8_t dirs[2] = {0x68, 0x69};
  for (uint8_t d : dirs) {
    uint8_t w = 0;
    if (leerRegs(d, REG_WHO_AM_I, &w, 1)) { dirMpu = d; whoAmI = w; return true; }
  }
  dirMpu = 0;
  return false;
}

static bool configurarMpu() {
  if (!escribirReg(REG_PWR_MGMT_1, 0x80)) return false;
  delay(100);
  bool ok = escribirReg(REG_PWR_MGMT_1, 0x01);
  delay(10);
  ok &= escribirReg(REG_SMPLRT_DIV, MPU_SMPLRT_DIV);
  ok &= escribirReg(REG_CONFIG, MPU_DLPF_CFG & 0x07);
  ok &= escribirReg(REG_GYRO_CONFIG, (uint8_t)(MPU_GYRO_FS_SEL << 3));
  ok &= escribirReg(REG_ACCEL_CONFIG, (uint8_t)(MPU_AFS_SEL << 3));
  delay(100);
  return ok;
}

static void llenarConfig() {
  memset(&config, 0, sizeof(config));
  strncpy(config.version, VERSION_FIRMWARE, sizeof(config.version));
  config.dir_i2c = dirMpu; config.who_am_i = whoAmI;
  leerRegs(dirMpu, REG_PWR_MGMT_1, &config.reg_pwr_mgmt_1, 1);
  uint8_t r[4] = {0};
  leerRegs(dirMpu, REG_SMPLRT_DIV, r, 4);
  config.reg_smplrt_div = r[0]; config.reg_config = r[1]; config.reg_gyro_config = r[2]; config.reg_accel_config = r[3];
  config.pin_sda = PIN_SDA; config.pin_scl = PIN_SCL; config.periodo_us = PERIODO_US; config.i2c_hz = I2C_RELOJ_HZ;
  config.baudios = BAUDIOS_SERIAL; config.sens_acel_lsb_g = SENS_ACEL_LSB_G; config.sens_giro_lsb_dps = SENS_GIRO_LSB_DPS;
  config.tau_filtro_s = TAU_FILTRO_S; config.calib_muestras = CALIB_MUESTRAS;
  config.calib_std_giro_max_dps = CALIB_STD_GIRO_MAX_DPS; config.calib_norma_min_g = CALIB_NORMA_ACEL_MIN_G;
  config.calib_norma_max_g = CALIB_NORMA_ACEL_MAX_G; config.dlpf_cfg = MPU_DLPF_CFG; config.smplrt_div = MPU_SMPLRT_DIV;
  config.gyro_fs_sel = MPU_GYRO_FS_SEL; config.afs_sel = MPU_AFS_SEL;
}

static bool iniciarMpu() {
  if (!detectarMpu()) return false;
  if (!configurarMpu()) return false;
  llenarConfig();
  if (whoAmI != 0x68) texto("AVISO: WHO_AM_I=0x%02X (MPU6050 original: 0x68)", whoAmI);
  return true;
}

static float envolver180(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a <= -180.0f) a += 360.0f;
  return a;
}

static void angulosAcel(const float a[3], float ang[3]) {
  constexpr float R2G = 57.29577951f;
  ang[0] = atan2f(a[1], a[2]) * R2G;
  ang[1] = atan2f(a[2], a[0]) * R2G;
  ang[2] = atan2f(a[0], a[1]) * R2G;
}

// ===================================================================== Montaje (NVS)
static void cargarMontaje() {
  montajeNvs = false;
  if (!prefs.begin(NVS_ESPACIO, false)) {
    texto("AVISO: NVS no disponible; montaje por defecto %.2f grados (no persistente)", montaje);
    return;
  }
  if (!prefs.isKey("mont")) {
    prefs.putFloat("mont", MONTAJE_DEFECTO_DEG);
    prefs.putUInt("mont_fec", MONTAJE_DEFECTO_FECHA);
    prefs.putString("mont_org", MONTAJE_DEFECTO_ORIGEN);
    texto("MONTAJE: NVS vacio, se guarda el valor provisional %.2f grados", MONTAJE_DEFECTO_DEG);
  }
  const float m = prefs.getFloat("mont", NAN);
  if (isfinite(m)) {
    montaje = m;
    montajeFecha = prefs.getUInt("mont_fec", 0);
    String o = prefs.getString("mont_org", "");
    strncpy(montajeOrigen, o.c_str(), sizeof(montajeOrigen) - 1);
    montajeOrigen[sizeof(montajeOrigen) - 1] = '\0';
    montajeNvs = true;
  } else {
    texto("AVISO: montaje en NVS no valido; se usa %.2f grados", montaje);
  }
  prefs.end();
}

static bool guardarMontaje(float m, uint32_t fecha, const char *origen) {
  if (!prefs.begin(NVS_ESPACIO, false)) return false;
  bool ok = prefs.putFloat("mont", m) == sizeof(float);
  ok &= prefs.putUInt("mont_fec", fecha) == sizeof(uint32_t);
  ok &= prefs.putString("mont_org", origen) > 0;
  const float leido = prefs.getFloat("mont", NAN);
  prefs.end();
  if (!ok || !(fabsf(leido - m) < 1e-4f)) return false;
  montaje = m; montajeFecha = fecha; montajeNvs = true;
  strncpy(montajeOrigen, origen, sizeof(montajeOrigen) - 1);
  montajeOrigen[sizeof(montajeOrigen) - 1] = '\0';
  return true;
}

// ===================================================================== Calibración del giróscopo
// Igual que P01/P03A (mismos criterios). Solo cambia el uso: el resultado fija el sesgo
// del giróscopo y NO el cero angular. ang_acel_ref_deg se conserva como información.
static void iniciarCalibracion() {
  if (calibrando) { texto("Calibracion ya en curso"); return; }
  for (int k = 0; k < 3; k++) sumG[k] = sumG2[k] = sumA[k] = sumA2[k] = 0;
  sumT = 0; calibValidas = calibInvalidas = 0; calibrando = true; tCalibInicio = micros();
  texto("CALIBRACION DEL GIROSCOPIO: %u muestras, barra quieta en cualquier angulo, motores detenidos", CALIB_MUESTRAS);
}

static void acumularCalibracion(const int16_t raw[7], bool valida) {
  if (!valida) {
    calibInvalidas++;
  } else {
    for (int k = 0; k < 3; k++) {
      sumA[k] += raw[k]; sumA2[k] += (double)raw[k] * raw[k];
      sumG[k] += raw[4 + k]; sumG2[k] += (double)raw[4 + k] * raw[4 + k];
    }
    sumT += raw[3]; calibValidas++;
  }
  if (calibValidas + calibInvalidas < CALIB_MUESTRAS) return;
  calibrando = false;
  CargaCalib c{};
  c.n_validas = calibValidas; c.t_inicio_us = tCalibInicio; c.t_fin_us = micros();
  bool aceptada = calibValidas >= (CALIB_MUESTRAS * 9) / 10;
  float aG[3] = {0, 0, 0};
  if (calibValidas > 1) {
    const double n = calibValidas;
    for (int k = 0; k < 3; k++) {
      const double mg = sumG[k] / n, ma = sumA[k] / n;
      c.sesgo_giro_raw[k] = (float)mg;
      c.std_giro_raw[k] = (float)sqrt(fmax(0.0, sumG2[k] / n - mg * mg));
      c.media_acel_raw[k] = (float)ma;
      c.std_acel_raw[k] = (float)sqrt(fmax(0.0, sumA2[k] / n - ma * ma));
      aG[k] = (float)(ma / SENS_ACEL_LSB_G);
      if (c.std_giro_raw[k] / SENS_GIRO_LSB_DPS > CALIB_STD_GIRO_MAX_DPS) aceptada = false;
    }
    c.temp_media_c = (float)(sumT / n / 340.0 + 36.53);
    const float norma = sqrtf(aG[0] * aG[0] + aG[1] * aG[1] + aG[2] * aG[2]);
    if (norma < CALIB_NORMA_ACEL_MIN_G || norma > CALIB_NORMA_ACEL_MAX_G) aceptada = false;
    angulosAcel(aG, c.ang_acel_ref_deg);
  } else {
    aceptada = false;
  }
  c.aceptada = aceptada ? 1 : 0;
  if (aceptada) {
    idCalib++;
    for (int k = 0; k < 3; k++) sesgoGiro[k] = c.sesgo_giro_raw[k];
    filtroIniciado = false;
  }
  c.id_calib = aceptada ? idCalib : 0;
  if (aceptada) ultimaCalib = c;
  enviarTramaEspera(TRAMA_CALIB, &c, sizeof(c), 50);
  if (aceptada)
    texto("CALIBRACION ACEPTADA id=%u; theta_h en reposo %.2f grados (informativo)", idCalib,
          envolver180(c.ang_acel_ref_deg[0] - montaje));
  else
    texto("CALIBRACION RECHAZADA (validas=%u)", calibValidas);
}

// ===================================================================== Actuador
static bool motoresActivos() { return modo >= M_RAMPA_BASE && modo <= M_CONGELADO; }
static bool enDoblete() { return modo == M_DOBLETE_1 || modo == M_DOBLETE_2 || modo == M_OBSERVACION; }
static bool enControl() { return modo == M_RECENTRADO || modo == M_RECUPERACION || modo == M_CONTROL; }

static void escribirPwm(uint8_t i, uint16_t us) {
  const uint8_t canal = i == 0 ? CANAL_LEDC_MOTOR1 : CANAL_LEDC_MOTOR2;
  uint32_t duty = 0;
  if (us > 0) duty = ((uint32_t)us * 65536UL + PERIODO_PWM_US / 2) / PERIODO_PWM_US;
  ledcWrite(canal, duty);
  pwmCmd[i] = us;
  pwmEnv[i] = us > 0 ? (uint16_t)((duty * PERIODO_PWM_US + 32768UL) >> 16) : 0;
}

static void ponerAmbos(uint16_t us) {
  escribirPwm(0, us);
  escribirPwm(1, us);
  pwmOrd[0] = pwmOrd[1] = us;
}

static const char *nombreModo(Modo m) {
  static const char *n[] = {"DESARMADO", "ARMANDO", "LISTO", "RAMPA_BASE", "BASE_PRE", "RECENTRADO", "TRANSICION",
                            "BASE_REPOSO", "DOBLETE_1", "DOBLETE_2", "OBSERVACION", "RECUPERACION", "CONTROL",
                            "CONGELADO", "PARADA_SEG"};
  return m <= M_PARADA_SEG ? n[m] : "?";
}

static const char *nombreResultado(uint8_t r) {
  static const char *n[] = {"EN_CURSO", "COMPLETO", "EXCURSION", "OMITIDO_RECENTRADO", "OMITIDO_REPOSO",
                            "OMITIDO_PWM", "PROTECCION", "MANUAL"};
  return r <= R_MANUAL ? n[r] : "?";
}

static void cambiarModo(Modo m, uint32_t tNow) {
  modo = m;
  tModoUs = tNow;
  texto("MODO %s (fase %u)", nombreModo(m), fase);
}

// u admisible: |u| <= uMax, PWM_i <= pmax_i y PWM_i >= piso de cada motor (2.0.3: actuador_p03b.h).
static bool calcularLimitesU(uint16_t b1, uint16_t b2, uint16_t p1, uint16_t p2, uint16_t m1, uint16_t m2, float um, float &lo,
                             float &hi) {
  const Actuador a{b1, b2, p1, p2, m1, m2, um};
  return limitesActuador(a, lo, hi);
}

static float limitarRango(float x, float lo, float hi) { return x > hi ? hi : (x < lo ? lo : x); }

// 2.0.3: PWM de cada motor a partir de u (motor 1: base1 + u; motor 2: base2 - u), acotado a su tope.
static uint16_t pwm1DesdeU(float u) { return pwmDesdeBase(base1, u, pmax1, PWM_PARADA_US); }
static uint16_t pwm2DesdeU(float u) { return pwmDesdeBase(base2, -u, pmax2, PWM_PARADA_US); }

static uint32_t msDesde(uint32_t tUs, uint32_t tNow) { return (tNow - tUs) / 1000; }

static void enviarDoblete(uint8_t evento, uint8_t resultado, uint32_t tNow) {
  dob.id_dob = idDob; dob.evento = evento; dob.resultado = resultado;
  dob.amp_us = dobA; dob.t_pulso_ms = (uint16_t)dobT; dob.orden = dobOrden; dob.u0_congelado = u0Congelado ? 1 : 0;
  dob.u0_us = u0; dob.t_us = tNow; dob.muestra = numMuestra; dob.ref_deg = refFinal;
  dob.t_motores_ms = msDesde(tMotoresUs, tNow);
  enviarTramaEspera(TRAMA_DOBLETE, &dob, sizeof(dob), 5);
  if (evento == 2) {
    dobFinPendiente = false;
    texto("DOBLETE %u FIN: %s; theta [%.2f, %.2f], excursion max %.2f, PWM1 min %u, PWM2 max %u", idDob,
          nombreResultado(resultado), dob.theta_min_deg, dob.theta_max_deg, dob.exc_max_deg, dob.pwm1_min, dob.pwm2_max);
  }
}

// Parada: ambos motores a PWM_PARADA_US. normal=true: fin de fase o S (vuelve a LISTO);
// normal=false: protección (PARADA_SEG enclavada hasta ACK).
static void parar(uint16_t motivo, bool normal, uint32_t tNow, const char *texto_motivo) {
  if (modo == M_DESARMADO) return;
  ponerAmbos(PWM_PARADA_US);
  if (fase == 3 && dobFinPendiente) {
    const uint8_t r = (motivo & S_MANUAL) ? R_MANUAL : (motivo & S_EXCURSION) ? R_EXCURSION : R_PROTECCION;
    enviarDoblete(2, r, tNow);
  }
  uAplicada = 0;
  iTerm = 0;
  segPendiente |= motivo;
  texto("PARADA (%s): motores a %u us", texto_motivo, PWM_PARADA_US);
  fase = 0;
  cambiarModo(normal ? M_LISTO : M_PARADA_SEG, tNow);
}

static void reiniciarVentana() { vHistN = vHistI = 0; }

static void acumularVentana(float th, float gx) {
  thHist[vHistI] = th;
  gxHist[vHistI] = gx;
  vHistI = (vHistI + 1) % MUESTRAS_VENTANA;
  if (vHistN < MUESTRAS_VENTANA) vHistN++;
}

static void estadisticaVentana(float &media, float &rango, float &gxMax) {
  media = 0; rango = NAN; gxMax = NAN;
  if (!vHistN) return;
  float mn = thHist[0], mx = thHist[0], s = 0, g = 0;
  for (uint16_t i = 0; i < vHistN; i++) {
    mn = fminf(mn, thHist[i]); mx = fmaxf(mx, thHist[i]); s += thHist[i]; g = fmaxf(g, fabsf(gxHist[i]));
  }
  media = s / vHistN; rango = mx - mn; gxMax = g;
}

static float mediaU() {
  float s = 0;
  for (uint16_t i = 0; i < uHistN; i++) s += uHist[i];
  return uHistN ? s / uHistN : 0;
}

static void iniciarControl(Modo m, float ang, float i0, uint32_t tNow) {
  refInst = ang;          // la referencia parte del ángulo medido y va en rampa hacia refFinal
  iTerm = limitarRango(i0, uLo, uHi);
  r2Sfc = 0;
  uHistN = uHistI = 0;
  nSost = 0;
  tCtrlPrevUs = tNow;
  cambiarModo(m, tNow);
}

// Un paso del controlador. 2.0.1: ley de control_r2.h. En CONTROL (F2) con los complementos R2
// configurados; en RECENTRADO/RECUPERACION (DOB), sin complementos (idéntico al 2.0).
static float pasoPid(float ang, float gxc, uint32_t tNow, uint16_t &seg) {
  float dt = (tNow - tCtrlPrevUs) * 1e-6f;
  if (dt <= 0 || dt > 0.1f) dt = PERIODO_US * 1e-6f;
  tCtrlPrevUs = tNow;
  const bool conR2 = modo == M_CONTROL;
  ParamR2 p{};
  p.kp = kp; p.ki = ki; p.kd = kd; p.rampa = rampaRef; p.uLo = uLo; p.uHi = uHi;   // 2.0.3: rampa configurable
  p.cff = conR2 ? r2Cff : 0.0f; p.vci = conR2 ? r2Vci : 0.0f; p.ffc = conR2 ? r2Ffc : 0.0f;
  p.fcOn = r2FcOn; p.fcOff = r2FcOff; p.fcVmax = r2FcVmax; p.fcDir = conR2 && r2FcDir; p.congelaRampa = conR2 && r2Cr;
  EstadoR2 s{refInst, iTerm, r2Sfc};
  const SalidaR2 o = pasoControlR2(p, s, refFinal, ang, gxc, dt);
  refInst = s.refInst; iTerm = s.iTerm; r2Sfc = s.sfc;
  if (o.bloqSat) seg |= S_ANTIWINDUP;
  if (o.bloqIC) seg |= S_IC;
  if (o.bloqCR) seg |= S_CR;
  if (r2Sfc != 0) seg |= S_CF;
  const float u = o.u;
  if (o.sat) seg |= S_SAT_U;
  uHist[uHistI] = u;
  uHistI = (uHistI + 1) % MUESTRAS_VENTANA;
  if (uHistN < MUESTRAS_VENTANA) uHistN++;
  return u;
}

// Recuperación tras el doblete, si las condiciones lo permiten; si no, parada normal.
static void recuperarOParar(float ang, bool valida, uint32_t tNow, const char *motivo) {
  const uint32_t restante = T_MAX_MOTORES_MS - msDesde(tMotoresUs, tNow);
  if (recupMs > 0 && valida && !isnan(ang) && fabsf(ang - refFinal) <= recupVent && restante > recupMs + 1000) {
    texto("RECUPERACION (%s): theta %.2f, ref %.2f, %lu ms", motivo, ang, refFinal, (unsigned long)recupMs);
    iniciarControl(M_RECUPERACION, ang, u0, tNow);
  } else {
    parar(S_FIN_FASE, true, tNow, recupMs == 0 ? "fin de la secuencia (sin recuperacion configurada)"
                                               : "fin de la secuencia (condiciones de recuperacion no cumplidas)");
  }
}

static void iniciarDoblete(float ang, float gxc, uint32_t tNow, bool reposoOk, uint32_t tBaseMs) {
  float media, rango, gxMax;
  estadisticaVentana(media, rango, gxMax);
  theta0 = ang;
  dob.theta0_deg = ang; dob.theta_media_1s = media; dob.theta_rango_1s = rango; dob.gx0_dps = gxc;
  dob.gx_max_1s = gxMax; dob.reposo_ok = reposoOk ? 1 : 0; dob.t_base_ms = (uint16_t)tBaseMs;
  dob.theta_min_deg = dob.theta_max_deg = ang; dob.exc_max_deg = 0;
  dob.pwm1_min = 0xFFFF; dob.pwm2_max = 0; dob.muestras_dob = 0;
  enviarDoblete(1, R_EN_CURSO, tNow);
  texto("DOBLETE %u: A=%.1f us, T=%lu ms, orden %s, u0=%.2f us; theta0 %.2f (media %.2f, rango %.2f, |Gx|max %.2f)%s",
        idDob, dobA, (unsigned long)dobT, dobOrden > 0 ? "+/-" : "-/+", u0, ang, media, rango, gxMax,
        reposoOk ? "" : " SIN REPOSO");
  uAplicada = u0 + dobOrden * dobA;
  cambiarModo(M_DOBLETE_1, tNow);
}

// Supervisor y control: se ejecuta en cada muestra (100 Hz) tras leer el sensor.
static uint16_t supervisar(uint32_t tNow, bool lecturaValida, float ang, float gxc) {
  uint16_t seg = segPendiente;
  segPendiente = 0;
  if (!limitesOk) seg |= S_SIN_LIMITES;

  if (modo == M_ARMANDO && millis() - tArmadoMs >= TIEMPO_ARMADO_MIN_MS) cambiarModo(M_LISTO, tNow);

  if (motoresActivos()) {
    erroresSensor = lecturaValida ? 0 : erroresSensor + 1;
    if (erroresSensor >= ERRORES_SENSOR_MAX) {
      parar(S_SENSOR, false, tNow, "sensor");
    } else if (millis() - tUltimaLineaMs > COMUNIC_TIMEOUT_MS) {
      parar(S_COMUNIC, false, tNow, "perdida de comunicacion");
    } else if (isnan(ang) || ang < limMin || ang > limMax) {
      parar(S_LIMITE, false, tNow, "limite angular");
    } else if (tNow - tMotoresUs > T_MAX_MOTORES_MS * 1000UL) {
      parar(S_TIEMPO, false, tNow, "tiempo maximo");
    }
    if (!motoresActivos()) return seg | segPendiente;
  }

  // Límite experimental de excursión (además de LIM)
  if (enDoblete()) {
    const float e = fabsf(ang - theta0);
    dob.theta_min_deg = fminf(dob.theta_min_deg, ang);
    dob.theta_max_deg = fmaxf(dob.theta_max_deg, ang);
    dob.exc_max_deg = fmaxf(dob.exc_max_deg, e);
    dob.muestras_dob++;
    if (e > excMax) {
      seg |= S_EXCURSION;
      if (excRecuperar) {
        enviarDoblete(2, R_EXCURSION, tNow);
        recuperarOParar(ang, lecturaValida, tNow, "excursion");   // si sigue activo, el PID actúa en esta muestra
      } else {
        parar(S_EXCURSION, false, tNow, "excursion del doblete");
      }
      if (!motoresActivos()) return seg | segPendiente;
    }
  }

  const uint32_t enModoMs = msDesde(tModoUs, tNow);
  switch (modo) {
    case M_RAMPA_BASE: {
      // Rampa proporcional (P03A): ambos motores llegan a su base a la vez.
      const uint16_t base[2] = {base1, base2};
      const float recorridoMax = (float)((base[0] > base[1] ? base[0] : base[1]) - PWM_PARADA_US);
      const float frac = fminf(1.0f, (enModoMs * 1000.0f / PERIODO_US + 1.0f) * RAMPA_US_POR_MUESTRA / recorridoMax);
      for (uint8_t i = 0; i < 2; i++) {
        pwmOrd[i] = base[i];
        escribirPwm(i, (uint16_t)lroundf(PWM_PARADA_US + frac * (base[i] - PWM_PARADA_US)));
      }
      uAplicada = 0;
      if (frac >= 1.0f) {
        if (fase == 3) {
          dob.t_rec_ms = 0;
          iniciarControl(M_RECENTRADO, ang, 0.0f, tNow);   // integral relativo a la base vigente
        } else {
          cambiarModo(M_BASE_PRE, tNow);
        }
      } else {
        seg |= S_RAMPA;
      }
      break;
    }
    case M_BASE_PRE:   // solo F2
      uAplicada = 0;
      if (enModoMs >= preF2Ms) iniciarControl(M_CONTROL, ang, 0.0f, tNow);
      break;

    // ------------------------------------------------------------ secuencia DOB
    case M_RECENTRADO: {
      uAplicada = pasoPid(ang, gxc, tNow, seg);
      const bool dentro = refInst == refFinal && fabsf(ang - refFinal) <= tolRec && fabsf(gxc) <= reposoGx;
      nSost = dentro ? nSost + 1 : 0;
      const bool convergido = (uint32_t)nSost * (PERIODO_US / 1000) >= tSostRecMs;
      if ((enModoMs >= recMinMs && convergido) || enModoMs >= recMaxMs) {
        dob.t_rec_ms = enModoMs; dob.convergido = convergido ? 1 : 0;
        dob.i_fin_rec_us = iTerm; dob.u_media_rec_us = mediaU(); dob.u_fin_rec_us = uAplicada;
        if (!convergido && fabsf(ang - refFinal) > ventIni) {
          texto("Recentrado sin convergencia: |theta-ref| = %.2f > %.1f; doblete omitido", fabsf(ang - refFinal), ventIni);
          seg |= S_DOB_OMITIDO;
          enviarDoblete(2, R_OMITIDO_RECENTRADO, tNow);
          parar(S_FIN_FASE, true, tNow, "doblete omitido (recentrado)");
          return seg | segPendiente;
        }
        u0 = u0Congelado ? dob.u_media_rec_us : 0.0f;
        if (u0 - dobA < uLo || u0 + dobA > uHi) {
          texto("u0 %.2f +/- A %.1f fuera de [%.1f, %.1f]; doblete omitido", u0, dobA, uLo, uHi);
          seg |= S_DOB_OMITIDO;
          enviarDoblete(2, R_OMITIDO_PWM, tNow);
          parar(S_FIN_FASE, true, tNow, "doblete omitido (PWM)");
          return seg | segPendiente;
        }
        texto("RECENTRADO %s en %lu ms: theta %.2f, I %.2f, u media 1 s %.2f -> u0 %.2f", convergido ? "convergido" : "por tiempo",
              (unsigned long)enModoMs, ang, iTerm, dob.u_media_rec_us, u0);
        uTransIni = uAplicada;
        iTerm = 0;
        cambiarModo(M_TRANSICION, tNow);
      }
      break;
    }
    case M_TRANSICION: {
      const float f = transMs ? fminf(1.0f, (float)enModoMs / transMs) : 1.0f;
      uAplicada = uTransIni + (u0 - uTransIni) * f;
      if (f >= 1.0f) {
        uAplicada = u0;
        reiniciarVentana();
        cambiarModo(M_BASE_REPOSO, tNow);
      }
      break;
    }
    case M_BASE_REPOSO: {
      uAplicada = u0;
      acumularVentana(ang, gxc);
      if (enModoMs >= baseMs && vHistN >= MUESTRAS_VENTANA) {
        float media, rango, gxMax;
        estadisticaVentana(media, rango, gxMax);
        const bool reposo = rango <= reposoRango && gxMax <= reposoGx && fabsf(ang - refFinal) <= ventIni;
        if (reposo) {
          iniciarDoblete(ang, gxc, tNow, true, enModoMs);
        } else if (enModoMs >= baseMs + extraMs) {
          texto("Sin reposo razonable tras %lu ms (rango %.2f, |Gx|max %.2f, |theta-ref| %.2f); doblete omitido",
                (unsigned long)enModoMs, rango, gxMax, fabsf(ang - refFinal));
          dob.theta0_deg = ang; dob.theta_media_1s = media; dob.theta_rango_1s = rango; dob.gx_max_1s = gxMax;
          dob.t_base_ms = (uint16_t)enModoMs; dob.reposo_ok = 0;
          seg |= S_DOB_OMITIDO;
          enviarDoblete(2, R_OMITIDO_REPOSO, tNow);
          recuperarOParar(ang, lecturaValida, tNow, "sin reposo");
          if (!motoresActivos()) return seg | segPendiente;
          uAplicada = u0;   // primera muestra de la recuperación: u0 (= término integral inicial)
        } else {
          seg |= S_SIN_REPOSO;
        }
      }
      break;
    }
    case M_DOBLETE_1:
      uAplicada = u0 + dobOrden * dobA;
      if (enModoMs >= dobT) { uAplicada = u0 - dobOrden * dobA; cambiarModo(M_DOBLETE_2, tNow); }
      break;
    case M_DOBLETE_2:
      uAplicada = u0 - dobOrden * dobA;
      if (enModoMs >= dobT) { uAplicada = u0; cambiarModo(M_OBSERVACION, tNow); }
      break;
    case M_OBSERVACION:
      uAplicada = u0;
      if (enModoMs >= obsMs) {
        enviarDoblete(2, R_COMPLETO, tNow);
        recuperarOParar(ang, lecturaValida, tNow, "fin de la observacion");
        if (!motoresActivos()) return seg | segPendiente;
        uAplicada = u0;   // primera muestra de la recuperación: u0 (= término integral inicial)
      }
      break;
    case M_RECUPERACION:
      uAplicada = pasoPid(ang, gxc, tNow, seg);
      if (enModoMs >= recupMs) { parar(S_FIN_FASE, true, tNow, "fin de la recuperacion"); return seg | segPendiente; }
      break;

    // ------------------------------------------------------------ F2 (como P03A)
    case M_CONTROL:
      uAplicada = pasoPid(ang, gxc, tNow, seg);
      if (enModoMs >= ctrlMs) {
        if (congMs > 0) {
          uCongelada = mediaU();
          texto("CONGELADO: u=%.2f us (media de %u muestras); PWM1=%u PWM2=%u", uCongelada, uHistN,
                pwm1DesdeU(uCongelada), pwm2DesdeU(uCongelada));
          uAplicada = uCongelada;
          cambiarModo(M_CONGELADO, tNow);
        } else {
          parar(S_FIN_FASE, true, tNow, "fin de F2");
          return seg | segPendiente;
        }
      }
      break;
    case M_CONGELADO:
      uAplicada = uCongelada;
      if (enModoMs >= congMs) { parar(S_FIN_FASE, true, tNow, "fin de F2 (congelado)"); return seg | segPendiente; }
      break;
    default:
      break;
  }

  if (modo >= M_BASE_PRE && modo <= M_CONGELADO) {
    pwmOrd[0] = pwm1DesdeU(uAplicada);
    pwmOrd[1] = pwm2DesdeU(uAplicada);
    // 2.0.3: acotación final por motor (defensa adicional; con u en [uLo, uHi] no cambia nada)
    escribirPwm(0, acotarPwmMotor(pwmOrd[0], pmin1, pmax1));
    escribirPwm(1, acotarPwmMotor(pwmOrd[1], pmin2, pmax2));
    if (modo == M_DOBLETE_1 || modo == M_DOBLETE_2) {
      if (pwmEnv[0] < dob.pwm1_min) dob.pwm1_min = pwmEnv[0];
      if (pwmEnv[1] > dob.pwm2_max) dob.pwm2_max = pwmEnv[1];
    }
  }
  return seg | segPendiente;
}

// ===================================================================== Muestreo
static void muestrear(uint32_t tLectura, uint16_t banderas) {
  uint8_t b[14];
  const bool ok = leerRegs(dirMpu, REG_ACCEL_XOUT_H, b, 14);
  CargaDatos d{};
  d.muestra = numMuestra++;
  d.t_us = tLectura;
  const uint32_t dt = hayLecturaAnterior ? tLectura - tLecturaAnterior : 0;
  d.dt_us = dt > 65535 ? 65535 : (uint16_t)dt;
  tLecturaAnterior = tLectura;
  hayLecturaAnterior = true;
  if (dt != 0 && (dt > PERIODO_US + TOLERANCIA_DT_US || dt < PERIODO_US - TOLERANCIA_DT_US)) banderas |= B_RETRASO;

  if (ok) {
    erroresSeguidosI2C = 0;
    if (hayBufAnterior && memcmp(b, bufAnterior, 14) == 0) banderas |= B_REPETIDO;
    memcpy(bufAnterior, b, 14);
    hayBufAnterior = true;
    for (int i = 0; i < 7; i++) ultimoRaw[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);
  } else {
    banderas |= B_I2C_ERROR;
    if (++erroresSeguidosI2C >= 10) {
      Wire.end(); iniciarBus(); configurarMpu();
      erroresSeguidosI2C = 0; banderas |= B_REINICIO_I2C; filtroIniciado = false;
    }
  }
  const int16_t *raw = ultimoRaw;
  d.ax = raw[0]; d.ay = raw[1]; d.az = raw[2]; d.temp = raw[3]; d.gx = raw[4]; d.gy = raw[5]; d.gz = raw[6];
  bool satA = false, satG = false;
  for (int k = 0; k < 3; k++) {
    satA |= raw[k] >= 32767 || raw[k] <= -32768;
    satG |= raw[4 + k] >= 32767 || raw[4 + k] <= -32768;
  }
  if (ok && satA) banderas |= B_SAT_ACEL;
  if (ok && satG) banderas |= B_SAT_GIRO;

  float a[3], angA[3];
  for (int k = 0; k < 3; k++) a[k] = raw[k] / SENS_ACEL_LSB_G;
  const float wx = (raw[4] - sesgoGiro[0]) / SENS_GIRO_LSB_DPS;
  const float norma = sqrtf(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]);
  if (ok && (norma < CALIB_NORMA_ACEL_MIN_G || norma > CALIB_NORMA_ACEL_MAX_G)) banderas |= B_NORMA_ACEL;
  angulosAcel(a, angA);

  const bool valida = ok && !(banderas & B_REPETIDO);
  if (valida) {
    if (!filtroIniciado) {
      angCompX = angA[0];
      filtroIniciado = true;
      banderas |= B_FILTRO_REINICIADO;
    } else {
      const float dts = (tLectura - tFiltroAnterior) * 1e-6f;
      const float alfa = TAU_FILTRO_S / (TAU_FILTRO_S + dts);
      const float pred = angCompX + wx * dts;
      angCompX = envolver180(pred + (1.0f - alfa) * envolver180(angA[0] - pred));
    }
    tFiltroAnterior = tLectura;
  }
  if (calibrando) {
    banderas |= B_CALIBRANDO;
    acumularCalibracion(raw, ok && !satA && !satG && !(banderas & B_REPETIDO));
  }
  if (idCalib == 0) banderas |= B_SIN_CALIBRAR;

  // Ángulo respecto de la horizontal (siempre con envoltura; nunca se compara ang_X cerca de +/-180)
  angH = filtroIniciado ? envolver180(angCompX - montaje) : NAN;
  gxUltimo = wx;
  const uint16_t seg = supervisar(tLectura, valida, angH, wx);

  d.ang_acel_x_deg = angA[0];
  d.ang_comp_x_deg = angCompX;
  d.ang_h_deg = angH;
  d.gx_corr_dps = wx;
  d.ref_deg = enControl() ? refInst : refFinal;
  d.err_deg = d.ref_deg - angH;
  d.u_x10 = (int16_t)lroundf(uAplicada * 10.0f);
  d.i_x10 = (int16_t)lroundf(iTerm * 10.0f);
  d.u0_x10 = (int16_t)lroundf(u0 * 10.0f);
  d.pwm1_ord = pwmOrd[0]; d.pwm2_ord = pwmOrd[1];
  d.pwm1_env = pwmEnv[0]; d.pwm2_env = pwmEnv[1];
  d.base1 = base1; d.base2 = base2;
  d.id_calib = idCalib;
  d.id_dob = idDob;
  d.modo = modo;
  d.seguridad = seg;
  d.banderas = banderas | banderasPendientes;
  if (enviarTrama(TRAMA_DATOS, &d, sizeof(d))) banderasPendientes = 0;
  else banderasPendientes |= B_TX_DESCARTE;
}

// ===================================================================== Comandos
static bool leerFloat(const char *s, float &v) {
  if (!s) return false;
  char *fin = nullptr;
  v = strtof(s, &fin);
  return fin != s && *fin == '\0' && isfinite(v);
}

static bool leerEntero(const char *s, uint32_t lo, uint32_t hi, uint32_t &v) {
  float f;
  if (!leerFloat(s, f) || f < lo || f > hi || f != floorf(f)) return false;
  v = (uint32_t)f;
  return true;
}

static void ayuda() {
  texto("Comandos: K | S | ARM | DESARMAR | ACK | C | I | H | LIM min max | GAN kp ki kd | UMAX u");
  texto("BASE b1 b2 | PMIN p1 p2 | REF grados | MONTAJE [grados [AAAAMMDD [origen]]] | U0 BASE|CONG");
  texto("SEQ rec_min_ms rec_max_ms trans_ms base_ms extra_ms obs_ms recup_ms | REPOSO rango gx vent_ini tol_rec [t_sost_ms]");
  texto("EXC grados PARAR|REC [recup_vent] | DOB A T_ms PN|NP (un doblete) | F2 ctrl_s cong_s [pre_ms]");
  texto("2.0.1: FF c | IC v (0=no) | CF F on off vmax (F=0 no; vmax=0 sin condicion) | CR 0|1 | R2 [REC|OFF] | REF en F2");
  texto("2.0.2: CFD 0|1 (regla de velocidad de la CF: 0 = 2.0.1; 1 = solo si Gx*err>0)");
  texto("2.0.3: PMAX m1 m2 (tope PWM por motor; m1 <= %u, m2 <= %u) | RAMPA v (%.0f..%.0f grados/s). R2 REC conserva CFD; R2 OFF lo pone a 0",
        PWM_MAX1_ABS_US, PWM_MAX2_ABS_US, RAMPA_REF_MIN_DEG_S, RAMPA_REF_MAX_DEG_S);
}

static void textoR2(const char *prefijo) {
  texto("%sR2: FF %.3f us/grado | IC %s %.2f grados/s | CF %s %.2f us (on %.2f, off %.2f, |Gx|<=%.2f) | CR %s | CFD %s", prefijo,
        r2Cff, r2Vci > 0 ? "si" : "no", r2Vci, r2Ffc > 0 ? "si" : "no", r2Ffc, r2FcOn, r2FcOff, r2FcVmax, r2Cr ? "si" : "no",
        r2FcDir ? "si (vmax solo si Gx*err>0)" : "no (regla 2.0.1)");
}

static void info() {
  enviarTramaEspera(TRAMA_CONFIG, &config, sizeof(config), 20);
  if (idCalib) enviarTramaEspera(TRAMA_CALIB, &ultimaCalib, sizeof(ultimaCalib), 20);
  enviarParams();
  texto("INFO: modo %s, id_calib %u, theta_h %.2f, Gx %.2f | montaje %.2f (%s, %lu, %s)", nombreModo(modo), idCalib, angH,
        gxUltimo, montaje, montajeNvs ? "NVS" : "SIN NVS", (unsigned long)montajeFecha, montajeOrigen);
  texto("INFO: base %u/%u, piso %u/%u, u en [%.1f, %.1f], ref %.2f, LIM [%.1f, %.1f]%s, GAN %.3f %.3f %.3f", base1, base2,
        pmin1, pmin2, uLo, uHi, refFinal, limMin, limMax, limitesOk ? "" : " (sin LIM)", kp, ki, kd);
  texto("INFO: PWM max %u/%u, rampa REF %.2f grados/s, umax %.1f", pmax1, pmax2, rampaRef, uMax);   // 2.0.3
  textoR2("INFO: ");
}

static bool refValida(float r) {
  if (fabsf(r) > REF_ABS_MAX_DEG) return false;
  return !limitesOk || (r >= limMin + REF_MARGEN_LIM_DEG && r <= limMax - REF_MARGEN_LIM_DEG);
}

static bool puedeIniciarFase(float ang) {
  if (modo != M_LISTO) { texto("Rechazado: el modo debe ser LISTO (ahora %s)", nombreModo(modo)); return false; }
  if (!idCalib) { texto("Rechazado: falta calibrar el giroscopio (C)"); return false; }
  if (!limitesOk) { texto("Rechazado: faltan los limites angulares (LIM)"); return false; }
  if (isnan(ang) || ang < limMin || ang > limMax) {
    texto("Rechazado: angulo %.2f fuera de [%.1f, %.1f]", ang, limMin, limMax);
    return false;
  }
  if (!refValida(refFinal)) {
    texto("Rechazado: ref %.2f debe quedar %.0f grados dentro de LIM", refFinal, REF_MARGEN_LIM_DEG);
    return false;
  }
  if (kp == 0 && ki == 0 && kd == 0) { texto("Rechazado: ganancias sin configurar (GAN)"); return false; }
  return true;
}

// 2.0.1: configuración del controlador R2 (solo con motores detenidos).
//   FF c                  prealimentación c·refInst, |c| <= R2_CFF_MAX (0 = no)
//   IC v                  integración suspendida si se acerca a la referencia con |Gx| > v (0 = no)
//   CF F on off vmax      compensación de fricción F·sign(err) con histéresis on/off, solo si |Gx| <= vmax
//                         (F = 0: no; vmax = 0: sin condición de velocidad, NO recomendado)
//   CR 0|1                integrador congelado mientras la referencia está en rampa
//   R2 REC | R2 OFF       valores recomendados por DISENO_PID_R2 | todo desactivado (ley del 2.0)
static void configurarR2(const char *tok, char *tk[], uint8_t nt) {
  float a, b, c, d;
  if (!strcmp(tok, "FF")) {
    if (!leerFloat(tk[1], a) || fabsf(a) > R2_CFF_MAX) { texto("FF invalido: |c| <= %.1f us/grado", R2_CFF_MAX); return; }
    r2Cff = a;
  } else if (!strcmp(tok, "IC")) {
    if (!leerFloat(tk[1], a) || a < 0 || a > R2_VCI_MAX) { texto("IC invalido: 0 (no) o 0 < v <= %.0f grados/s", R2_VCI_MAX); return; }
    r2Vci = a;
  } else if (!strcmp(tok, "CF")) {
    if (!leerFloat(tk[1], a) || a < 0 || a > R2_FFC_MAX) { texto("CF invalido: 0 <= F <= %.0f us", R2_FFC_MAX); return; }
    if (a == 0) {
      r2Ffc = 0;
    } else {
      if (!leerFloat(tk[2], b) || !leerFloat(tk[3], c) || !leerFloat(tk[4], d) || !(c > 0 && c < b && b <= R2_FC_UMBRAL_MAX) ||
          d < 0 || d > R2_FC_VMAX_MAX) {
        texto("CF invalido: CF F on off vmax con 0 < off < on <= %.0f grados y 0 <= vmax <= %.0f grados/s", R2_FC_UMBRAL_MAX,
              R2_FC_VMAX_MAX);
        return;
      }
      r2Ffc = a; r2FcOn = b; r2FcOff = c; r2FcVmax = d;
      if (d == 0) texto("AVISO: CF sin condicion de velocidad (posible ciclo limite si la friccion real es menor que F)");
    }
  } else if (!strcmp(tok, "CR")) {
    if (tk[1] && !strcmp(tk[1], "1")) r2Cr = true;
    else if (tk[1] && !strcmp(tk[1], "0")) r2Cr = false;
    else { texto("CR invalido: CR 0|1"); return; }
  } else if (!strcmp(tok, "CFD")) {   // 2.0.2
    if (tk[1] && !strcmp(tk[1], "1")) r2FcDir = true;
    else if (tk[1] && !strcmp(tk[1], "0")) r2FcDir = false;
    else { texto("CFD invalido: CFD 0 (regla 2.0.1) | CFD 1 (vmax solo si Gx*err>0)"); return; }
    if (r2FcDir && (r2Ffc <= 0 || r2FcVmax <= 0)) texto("AVISO: CFD 1 solo cambia algo con CF activa y vmax > 0");
  } else {   // R2 REC | R2 OFF. 2.0.3: R2 REC conserva CFD (y nunca toca GAN ni RAMPA); R2 OFF deja CFD 0
    if (nt >= 2 && !strcmp(tk[1], "REC")) {
      r2Cff = R2_REC_CFF; r2Vci = R2_REC_VCI; r2Ffc = R2_REC_FFC; r2FcOn = R2_REC_FC_ON; r2FcOff = R2_REC_FC_OFF;
      r2FcVmax = R2_REC_FC_VMAX; r2Cr = R2_REC_CR;
    } else if (nt >= 2 && !strcmp(tk[1], "OFF")) {
      r2Cff = 0; r2Vci = 0; r2Ffc = 0; r2Cr = false; r2FcDir = false;
    } else {
      texto("R2 invalido: R2 | R2 REC | R2 OFF");
      return;
    }
  }
  textoR2("");
}

static uint32_t tiempoRampaMs() {
  const uint16_t b = base1 > base2 ? base1 : base2;
  return (uint32_t)(b - PWM_PARADA_US) * (PERIODO_US / 1000) / RAMPA_US_POR_MUESTRA + 100;
}

static void procesarComando(char *cmd) {
  for (char *c = cmd; *c; c++) *c = toupper((unsigned char)*c);
  char *tk[9] = {nullptr};
  uint8_t nt = 0;
  for (char *t = strtok(cmd, " "); t && nt < 9; t = strtok(nullptr, " ")) tk[nt++] = t;
  if (!nt) return;
  tUltimaLineaMs = millis();
  const char *tok = tk[0];
  const uint32_t tNow = micros();
  const float ang = angH;
  const bool activos = motoresActivos();

  if (!strcmp(tok, "K")) return;
  if (!strcmp(tok, "S") || !strcmp(tok, "PARAR")) {
    if (activos) parar(S_MANUAL, true, tNow, "manual");
    else { segPendiente |= S_MANUAL; texto("S recibido (motores ya detenidos, modo %s)", nombreModo(modo)); }
    return;
  }
  if (!strcmp(tok, "ARM")) {
    if (modo != M_DESARMADO) { texto("ARM ignorado: modo %s", nombreModo(modo)); return; }
    ponerAmbos(PWM_PARADA_US);
    tArmadoMs = millis();
    cambiarModo(M_ARMANDO, tNow);
    return;
  }
  if (!strcmp(tok, "DESARMAR")) {
    ponerAmbos(0);
    if (fase == 3 && dobFinPendiente) enviarDoblete(2, R_MANUAL, tNow);
    uAplicada = 0; iTerm = 0; fase = 0;
    cambiarModo(M_DESARMADO, tNow);
    return;
  }
  if (!strcmp(tok, "ACK")) {
    if (modo == M_PARADA_SEG) cambiarModo(M_LISTO, tNow);
    else texto("ACK ignorado: modo %s", nombreModo(modo));
    return;
  }
  if (!strcmp(tok, "I")) { info(); return; }
  if (!strcmp(tok, "H")) { ayuda(); return; }
  if (!strcmp(tok, "R2") && nt == 1) { textoR2(""); return; }   // consulta en cualquier modo
  // 2.0.1: REF durante F2 (rampa a la base, base previa o control), sin reiniciar el integrador.
  if (!strcmp(tok, "REF") && fase == 2 && (modo == M_RAMPA_BASE || modo == M_BASE_PRE || modo == M_CONTROL)) {
    float r;
    if (!leerFloat(tk[1], r) || !refValida(r)) {
      texto("REF invalido en F2: |ref| <= %.0f y %.0f grados dentro de LIM; sigue %.2f", REF_ABS_MAX_DEG, REF_MARGEN_LIM_DEG,
            refFinal);
      return;
    }
    const float anterior = refFinal;
    refFinal = r;
    texto("REF EN F2: %.2f -> %.2f grados (modo %s, refInst %.2f, I %.2f; integrador sin reiniciar)", anterior, refFinal,
          nombreModo(modo), refInst, iTerm);
    return;   // sin enviarParams (bloqueante) con motores activos
  }
  if (!strcmp(tok, "C")) {
    if (modo == M_DESARMADO || modo == M_LISTO) iniciarCalibracion();
    else texto("Calibracion rechazada en modo %s", nombreModo(modo));
    return;
  }
  // A partir de aquí: configuración y fases, siempre con motores detenidos.
  if (activos) { texto("%s rechazado con motores activos", tok); return; }
  if (!strcmp(tok, "FF") || !strcmp(tok, "IC") || !strcmp(tok, "CF") || !strcmp(tok, "CR") || !strcmp(tok, "CFD") || !strcmp(tok, "R2")) {
    configurarR2(tok, tk, nt);
    return;
  }

  if (!strcmp(tok, "LIM")) {
    float mn, mx;
    if (!leerFloat(tk[1], mn) || !leerFloat(tk[2], mx) || !(mn < 0 && mx > 0) || mn < -LIM_ABS_MAX_DEG || mx > LIM_ABS_MAX_DEG) {
      texto("LIM invalido: requiere -%.0f <= min < 0 < max <= %.0f", LIM_ABS_MAX_DEG, LIM_ABS_MAX_DEG);
      return;
    }
    limMin = mn; limMax = mx; limitesOk = true;
    texto("LIMITES (respecto de la horizontal): [%.2f, %.2f] grados", limMin, limMax);
    if (!refValida(refFinal)) texto("AVISO: ref %.2f queda a menos de %.0f grados de LIM", refFinal, REF_MARGEN_LIM_DEG);
    enviarParams();
  } else if (!strcmp(tok, "GAN")) {
    float p, i, dd;
    if (!leerFloat(tk[1], p) || !leerFloat(tk[2], i) || !leerFloat(tk[3], dd) || fabsf(p) > KP_MAX || fabsf(i) > KI_MAX ||
        fabsf(dd) > KD_MAX) {
      texto("GAN invalido: |kp|<=%.0f |ki|<=%.0f |kd|<=%.0f", KP_MAX, KI_MAX, KD_MAX);
      return;
    }
    kp = p; ki = i; kd = dd;
    texto("GANANCIAS: kp=%.4f us/grado ki=%.4f us/(grado s) kd=%.4f us/(grado/s)", kp, ki, kd);
    enviarParams();
  } else if (!strcmp(tok, "RAMPA")) {   // 2.0.3: rampa de la referencia (°/s)
    float v;
    if (!leerFloat(tk[1], v) || !rampaValida(v, RAMPA_REF_MIN_DEG_S, RAMPA_REF_MAX_DEG_S)) {
      texto("RAMPA invalido: %.0f <= v <= %.0f grados/s; sigue %.2f", RAMPA_REF_MIN_DEG_S, RAMPA_REF_MAX_DEG_S, rampaRef);
      return;
    }
    rampaRef = v;
    texto("RAMPA REF: %.2f grados/s", rampaRef);
    enviarParams();
  } else if (!strcmp(tok, "UMAX") || !strcmp(tok, "BASE") || !strcmp(tok, "PMIN") || !strcmp(tok, "PMAX")) {
    uint16_t b1 = base1, b2 = base2, p1 = pmin1, p2 = pmin2, m1 = pmax1, m2 = pmax2;
    float um = uMax, lo, hi;
    uint32_t v1, v2;
    if (!strcmp(tok, "UMAX")) {
      if (!leerFloat(tk[1], um) || um <= 0 || um > U_MAX_ABS_US) { texto("UMAX invalido: 0 < u <= %.0f", U_MAX_ABS_US); return; }
    } else if (!strcmp(tok, "BASE")) {
      if (!leerEntero(tk[1], BASE_MIN_US, BASE_MAX_US, v1) || !leerEntero(tk[2], BASE_MIN_US, BASE_MAX_US, v2)) {
        texto("BASE invalido: %u <= b1, b2 <= %u (enteros)", BASE_MIN_US, BASE_MAX_US);
        return;
      }
      b1 = v1; b2 = v2;
    } else if (!strcmp(tok, "PMAX")) {   // 2.0.3
      if (!leerEntero(tk[1], 0, 65535, v1) || !leerEntero(tk[2], 0, 65535, v2) ||
          !pmaxValido(v1, v2, PMAX_MIN_US, PWM_MAX1_ABS_US, PWM_MAX2_ABS_US)) {
        texto("PMAX invalido: %u <= m1 <= %u y %u <= m2 <= %u (enteros); sigue %u/%u", PMAX_MIN_US, PWM_MAX1_ABS_US, PMAX_MIN_US,
              PWM_MAX2_ABS_US, pmax1, pmax2);
        return;
      }
      m1 = v1; m2 = v2;
    } else {
      if (!leerEntero(tk[1], PMIN_ABS_US, pmax1, v1) || !leerEntero(tk[2], PMIN_ABS_US, pmax2, v2)) {
        texto("PMIN invalido: %u <= p1 <= %u y %u <= p2 <= %u (enteros)", PMIN_ABS_US, pmax1, PMIN_ABS_US, pmax2);
        return;
      }
      p1 = v1; p2 = v2;
    }
    if (!calcularLimitesU(b1, b2, p1, p2, m1, m2, um, lo, hi)) {
      texto("%s rechazado: con base %u/%u, piso %u/%u, tope %u/%u y umax %.1f no queda u<0<u", tok, b1, b2, p1, p2, m1, m2, um);
      return;
    }
    base1 = b1; base2 = b2; pmin1 = p1; pmin2 = p2; pmax1 = m1; pmax2 = m2; uMax = um; uLo = lo; uHi = hi;
    texto("ACTUADOR: base %u/%u, piso %u/%u, umax %.1f -> u en [%.1f, %.1f] (PWM1 %u-%u, PWM2 %u-%u)", base1, base2, pmin1,
          pmin2, uMax, uLo, uHi, pwm1DesdeU(uLo), pwm1DesdeU(uHi), pwm2DesdeU(uHi), pwm2DesdeU(uLo));
    texto("ACTUADOR 2.0.3: tope PWM %u/%u", pmax1, pmax2);
    enviarParams();
  } else if (!strcmp(tok, "REF")) {
    float r;
    if (!leerFloat(tk[1], r) || !refValida(r)) {
      texto("REF invalido: |ref| <= %.0f y %.0f grados dentro de LIM", REF_ABS_MAX_DEG, REF_MARGEN_LIM_DEG);
      return;
    }
    refFinal = r;
    texto("REFERENCIA: %.2f grados respecto de la horizontal (incertidumbre del montaje +/-1 a 1,5)", refFinal);
    enviarParams();
  } else if (!strcmp(tok, "MONTAJE")) {
    if (nt == 1) { info(); return; }
    float m;
    uint32_t f = 0;
    if (!leerFloat(tk[1], m) || fabsf(m) > 360.0f || (tk[2] && !leerEntero(tk[2], 20000101, 21001231, f))) {
      texto("MONTAJE invalido: MONTAJE grados [AAAAMMDD [origen]]");
      return;
    }
    m = fmodf(m + 360.0f, 360.0f);
    const char *org = tk[3] ? tk[3] : "COMANDO";
    if (guardarMontaje(m, f, org)) texto("MONTAJE guardado en NVS: %.3f grados, fecha %lu, origen %s (sin recalibrar el giroscopio)",
                                         montaje, (unsigned long)montajeFecha, montajeOrigen);
    else texto("ERROR: no se pudo guardar el montaje en NVS; sigue %.3f", montaje);
    enviarParams();
  } else if (!strcmp(tok, "U0")) {
    if (tk[1] && !strcmp(tk[1], "BASE")) u0Congelado = false;
    else if (tk[1] && !strcmp(tk[1], "CONG")) u0Congelado = true;
    else { texto("U0 invalido: U0 BASE | U0 CONG"); return; }
    texto("U0: %s", u0Congelado ? "media de u del ultimo 1 s de recentrado" : "0 (PWM base)");
    enviarParams();
  } else if (!strcmp(tok, "SEQ")) {
    uint32_t v[7];
    const uint32_t lo[7] = {1000, 2000, 0, 1000, 0, 1000, 0};
    const uint32_t hi[7] = {30000, 30000, 2000, 10000, 10000, 10000, 20000};
    for (int i = 0; i < 7; i++)
      if (!leerEntero(tk[i + 1], lo[i], hi[i], v[i])) {
        texto("SEQ invalido: rec_min[1-30 s] rec_max[2-30 s] trans[0-2 s] base[1-10 s] extra[0-10 s] obs[1-10 s] recup[0-20 s], en ms");
        return;
      }
    if (v[0] > v[1]) { texto("SEQ invalido: rec_min > rec_max"); return; }
    recMinMs = v[0]; recMaxMs = v[1]; transMs = v[2]; baseMs = v[3]; extraMs = v[4]; obsMs = v[5]; recupMs = v[6];
    texto("SECUENCIA: recentrado %lu-%lu, transicion %lu, base %lu (+%lu), observacion %lu, recuperacion %lu ms",
          (unsigned long)recMinMs, (unsigned long)recMaxMs, (unsigned long)transMs, (unsigned long)baseMs,
          (unsigned long)extraMs, (unsigned long)obsMs, (unsigned long)recupMs);
    enviarParams();
  } else if (!strcmp(tok, "REPOSO")) {
    float r, g, v, t;
    uint32_t ts = tSostRecMs;
    if (!leerFloat(tk[1], r) || !leerFloat(tk[2], g) || !leerFloat(tk[3], v) || !leerFloat(tk[4], t) || r <= 0 || r > 5 ||
        g <= 0 || g > 20 || v <= 0 || v > 8 || t <= 0 || t > 8 || (tk[5] && !leerEntero(tk[5], 100, 10000, ts))) {
      texto("REPOSO invalido: rango(0-5] gx(0-20] vent_ini(0-8] tol_rec(0-8] [t_sost 100-10000 ms]");
      return;
    }
    reposoRango = r; reposoGx = g; ventIni = v; tolRec = t; tSostRecMs = ts;
    texto("REPOSO: rango <= %.2f grados, |Gx| <= %.2f grados/s, |theta-ref| <= %.2f; recentrado +/-%.2f sostenido %lu ms",
          reposoRango, reposoGx, ventIni, tolRec, (unsigned long)tSostRecMs);
    enviarParams();
  } else if (!strcmp(tok, "EXC")) {
    float e, rv = recupVent;
    bool rec;
    if (!leerFloat(tk[1], e) || e <= 0 || e > 15 || !tk[2] || (strcmp(tk[2], "PARAR") && strcmp(tk[2], "REC")) ||
        (tk[3] && (!leerFloat(tk[3], rv) || rv <= 0 || rv > 20))) {
      texto("EXC invalido: EXC grados(0-15] PARAR|REC [recup_vent(0-20]]");
      return;
    }
    rec = !strcmp(tk[2], "REC");
    excMax = e; excRecuperar = rec; recupVent = rv;
    texto("EXCURSION: |theta-theta0| <= %.2f grados; al superarla: %s; recuperacion si |theta-ref| <= %.1f", excMax,
          excRecuperar ? "recuperacion" : "parada enclavada", recupVent);
    enviarParams();
  } else if (!strcmp(tok, "DOB")) {
    float a;
    uint32_t t;
    int8_t orden;
    if (!leerFloat(tk[1], a) || a <= 0 || a > DOB_AMP_MAX_US || !leerEntero(tk[2], DOB_T_MIN_MS, DOB_T_MAX_MS, t) || !tk[3]) {
      texto("DOB invalido: DOB A(0-%.0f us] T(%lu-%lu ms) PN|NP", DOB_AMP_MAX_US, (unsigned long)DOB_T_MIN_MS,
            (unsigned long)DOB_T_MAX_MS);
      return;
    }
    if (!strcmp(tk[3], "PN") || !strcmp(tk[3], "+-")) orden = 1;
    else if (!strcmp(tk[3], "NP") || !strcmp(tk[3], "-+")) orden = -1;
    else { texto("DOB invalido: orden PN (+/-) o NP (-/+)"); return; }
    if (!u0Congelado && (-a < uLo || a > uHi)) {
      texto("DOB rechazado: +/-%.1f us fuera de u en [%.1f, %.1f] (PWM1 min %u, piso %u)", a, uLo, uHi,
            pwm1DesdeU(-a), pmin1);
      return;
    }
    const uint32_t total = tiempoRampaMs() + recMaxMs + transMs + baseMs + extraMs + 2 * t + obsMs + recupMs;
    if (total > T_MAX_MOTORES_MS - MARGEN_TIEMPO_MS) {
      texto("DOB rechazado: duracion maxima %lu ms > %lu ms", (unsigned long)total,
            (unsigned long)(T_MAX_MOTORES_MS - MARGEN_TIEMPO_MS));
      return;
    }
    if (!puedeIniciarFase(ang)) return;
    if (refFinal - ventIni - excMax < limMin || refFinal + ventIni + excMax > limMax)
      texto("AVISO: ref +/- (vent_ini + exc) = [%.1f, %.1f] supera LIM; manda LIM", refFinal - ventIni - excMax,
            refFinal + ventIni + excMax);
    dobA = a; dobT = t; dobOrden = orden; u0 = 0;
    idDob++;
    memset(&dob, 0, sizeof(dob));
    dob.theta_min_deg = dob.theta_max_deg = NAN;
    dob.pwm1_min = 0xFFFF;
    dobFinPendiente = true;
    fase = 3; tMotoresUs = tNow;
    texto("DOB %u: A=%.1f us, T=%lu ms, orden %s, ref %.2f, theta inicial %.2f, duracion max %lu ms", idDob, dobA,
          (unsigned long)dobT, dobOrden > 0 ? "+/-" : "-/+", refFinal, ang, (unsigned long)total);
    cambiarModo(M_RAMPA_BASE, tNow);
  } else if (!strcmp(tok, "F2")) {
    float c, g, pr = F2_PRE_MS;
    if (!leerFloat(tk[1], c) || !leerFloat(tk[2], g) || c < 1 || c * 1000 > F2_CTRL_MAX_MS || g < 0 || g * 1000 > F3_CONG_MAX_MS ||
        (tk[3] && (!leerFloat(tk[3], pr) || pr < 0 || pr > F2_PRE_MAX_MS))) {
      texto("F2 invalido: 1<=ctrl_s<=%lu, 0<=cong_s<=%lu, [0<=pre_ms<=%lu]", (unsigned long)(F2_CTRL_MAX_MS / 1000),
            (unsigned long)(F3_CONG_MAX_MS / 1000), (unsigned long)F2_PRE_MAX_MS);
      return;
    }
    // 2.0.1: presupuesto temporal (el control admite hasta 55 s): rampa + base previa + control + congelado
    const uint32_t totalF2 = tiempoRampaMs() + (uint32_t)pr + (uint32_t)(c * 1000) + (uint32_t)(g * 1000);
    if (totalF2 > T_MAX_MOTORES_MS - MARGEN_TIEMPO_MS) {
      texto("F2 rechazado: duracion %lu ms > %lu ms (rampa %lu + previa %lu + control + congelado)", (unsigned long)totalF2,
            (unsigned long)(T_MAX_MOTORES_MS - MARGEN_TIEMPO_MS), (unsigned long)tiempoRampaMs(), (unsigned long)pr);
      return;
    }
    if (!puedeIniciarFase(ang)) return;
    ctrlMs = (uint32_t)(c * 1000); congMs = (uint32_t)(g * 1000); preF2Ms = (uint32_t)pr; fase = 2; tMotoresUs = tNow;
    texto("F2: base previa %lu ms, control %lu ms, congelado %lu ms, ref %.2f, theta inicial %.2f, duracion %lu ms",
          (unsigned long)preF2Ms, (unsigned long)ctrlMs, (unsigned long)congMs, refFinal, ang, (unsigned long)totalF2);
    textoR2("F2 ");
    cambiarModo(M_RAMPA_BASE, tNow);
  } else {
    texto("Comando desconocido: %s", tok);
  }
}

static void leerComandos() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      linea[largoLinea] = '\0';
      if (largoLinea > 0) procesarComando(linea);
      largoLinea = 0;
    } else if (largoLinea < sizeof(linea) - 1) {
      linea[largoLinea++] = c;
    }
  }
}

// ===================================================================== Arduino
void setup() {
  pinMode(PIN_MOTOR1, OUTPUT);
  pinMode(PIN_MOTOR2, OUTPUT);
  digitalWrite(PIN_MOTOR1, LOW);
  digitalWrite(PIN_MOTOR2, LOW);
  ledcSetup(CANAL_LEDC_MOTOR1, FRECUENCIA_PWM_HZ, RESOLUCION_PWM_BITS);
  ledcSetup(CANAL_LEDC_MOTOR2, FRECUENCIA_PWM_HZ, RESOLUCION_PWM_BITS);
  ledcWrite(CANAL_LEDC_MOTOR1, 0);
  ledcWrite(CANAL_LEDC_MOTOR2, 0);
  ledcAttachPin(PIN_MOTOR1, CANAL_LEDC_MOTOR1);
  ledcAttachPin(PIN_MOTOR2, CANAL_LEDC_MOTOR2);

  Serial.setTxBufferSize(SERIAL_TX_BUFFER);
  Serial.begin(BAUDIOS_SERIAL);
  delay(200);
  calcularLimitesU(base1, base2, pmin1, pmin2, pmax1, pmax2, uMax, uLo, uHi);
  cargarMontaje();
  iniciarBus();
  texto("%s | sin pulsos hasta ARM | base %u/%u us, piso %u/%u, tope %u/%u, u en [%.0f, %.0f], rampa %.1f | montaje %.2f (%s)",
        VERSION_FIRMWARE, base1, base2, pmin1, pmin2, pmax1, pmax2, uLo, uHi, rampaRef, montaje, montajeNvs ? "NVS" : "sin NVS");
}

void loop() {
  leerComandos();
  if (!mpuListo) {
    if (millis() - tReintentoMs < 1000) return;
    tReintentoMs = millis();
    if (iniciarMpu()) {
      mpuListo = true;
      texto("MPU detectado en 0x%02X, WHO_AM_I=0x%02X", dirMpu, whoAmI);
      enviarTramaEspera(TRAMA_CONFIG, &config, sizeof(config), 20);
      enviarParams();
      tProximo = micros();
    } else {
      texto("ERROR: MPU6050 no responde (SDA=%d SCL=%d). Reintento en 1 s", PIN_SDA, PIN_SCL);
    }
    return;
  }
  const uint32_t ahora = micros();
  if ((int32_t)(ahora - tProximo) < 0) return;
  uint16_t banderas = 0;
  if (ahora - tProximo >= PERIODO_US) { banderas |= B_PERIODO_PERDIDO; tProximo = ahora; }
  tProximo += PERIODO_US;
  muestrear(ahora, banderas);
}

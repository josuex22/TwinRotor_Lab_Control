// Verificación en el PC (sin ESP32 ni motores) del actuador del firmware 2.0.3 (include/actuador_p03b.h) y de su
// interacción con la ley de control (include/control_r2.h, sin cambios respecto del 2.0.2).
//  (1) Equivalencia con el 2.0.2 cuando pmax1 = pmax2 = 1150 (fórmula de referencia copiada del 2.0.2), barrido
//      exhaustivo de bases, pisos y UMAX.
//  (2) Para TODA configuración válida (bases, pisos, topes, UMAX en rejilla): con u en [lo, hi] (malla fina y extremos)
//      PWM1 y PWM2 quedan en [pmin_i, pmax_i]; y la acotación final mantiene cualquier u (±1e9, NaN, inf) dentro.
//  (3) Casos concretos: configuración 2.0.2 (1087/1134, 1071/1065, 1150/1150) -> u en [-16, 20];
//      configuración 2.0.3 (1091/1138, 1071/1065, 1150/1158) -> u en [-20, 20], PWM en los extremos.
//  (4) Orden de comandos desde el arranque (defectos) hasta la configuración 2.0.3 y vuelta a la 2.0.2.
//  (5) Validación de PMAX y RAMPA (bordes, NaN, inf).
//  (6) Lazo cerrado (Ki 0,55, rampa 8, R2 REC + CFD 1) con 2e6 pasos aleatorios: u e I dentro de [lo, hi], PWM dentro
//      de los límites de cada motor, antiwindup (I no crece hacia fuera con u saturada) y rampa <= v·dt por paso.
// Compilar:  g++ -O2 -std=c++17 -Wall -I../include test_actuador.cpp -o test_actuador.exe
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <random>
#include "config_p03b.h"
#include "actuador_p03b.h"
#include "control_r2.h"

static int fallos = 0;
#define COMPROBAR(c, ...) do { if (!(c)) { if (fallos < 20) { printf("FALLO: " __VA_ARGS__); printf("\n"); } fallos++; } } while (0)

static bool ref202(uint16_t b1, uint16_t b2, uint16_t p1, uint16_t p2, float um, float &lo, float &hi) {   // 2.0.2 literal
  hi = fminf(um, fminf((float)1150 - b1, (float)b2 - p2));
  lo = fmaxf(-um, fmaxf((float)p1 - b1, (float)b2 - 1150));
  return lo < 0 && hi > 0;
}
static uint16_t pwm202(uint16_t base, float u) {   // 2.0.2 literal
  float v = base + u;
  if (v > 1150) v = 1150;
  if (v < 1000) v = 1000;
  return (uint16_t)lroundf(v);
}

int main() {
  const float umaxs[] = {5, 10, 14, 16, 20};
  // (1)
  long n1 = 0;
  for (int b1 = BASE_MIN_US; b1 <= BASE_MAX_US; b1++)
    for (int b2 = BASE_MIN_US; b2 <= BASE_MAX_US; b2++)
      for (int p1 = 1050; p1 <= 1150; p1 += 3)
        for (int p2 = 1050; p2 <= 1150; p2 += 3)
          for (float um : umaxs) {
            float lo, hi, lr, hr;
            const Actuador a{(uint16_t)b1, (uint16_t)b2, (uint16_t)p1, (uint16_t)p2, 1150, 1150, um};
            const bool v = limitesActuador(a, lo, hi), vr = ref202(b1, b2, p1, p2, um, lr, hr);
            COMPROBAR(v == vr && lo == lr && hi == hr, "(1) b %d/%d p %d/%d um %.0f", b1, b2, p1, p2, um);
            if (v) for (float u : {lo, hi, 0.0f, 0.5f * lo, 0.5f * hi}) {
              COMPROBAR(pwmDesdeBase(b1, u, 1150, 1000) == pwm202(b1, u) && pwmDesdeBase(b2, -u, 1150, 1000) == pwm202(b2, -u),
                        "(1) pwm b %d/%d u %.2f", b1, b2, u);
            }
            n1++;
          }
  printf("(1) equivalencia con 2.0.2: %ld configuraciones\n", n1);
  // (2)
  long n2 = 0, nv = 0;
  for (int b1 = BASE_MIN_US; b1 <= BASE_MAX_US; b1 += 3)
    for (int b2 = BASE_MIN_US; b2 <= BASE_MAX_US; b2 += 3)
      for (int p1 = 1050; p1 <= 1090; p1 += 5)
        for (int p2 = 1050; p2 <= 1090; p2 += 5)
          for (int m1 = PMAX_MIN_US; m1 <= PWM_MAX1_ABS_US; m1 += 10)
            for (int m2 = PMAX_MIN_US; m2 <= PWM_MAX2_ABS_US; m2 += (m2 >= 1150 ? 1 : 10))
              for (float um : {10.0f, 20.0f}) {
                float lo, hi; n2++;
                const Actuador a{(uint16_t)b1, (uint16_t)b2, (uint16_t)p1, (uint16_t)p2, (uint16_t)m1, (uint16_t)m2, um};
                if (!limitesActuador(a, lo, hi)) continue;
                nv++;
                COMPROBAR(p1 < b1 && b1 < m1 && p2 < b2 && b2 < m2 && hi <= U_MAX_ABS_US && lo >= -U_MAX_ABS_US, "(2) coherencia");
                for (int k = 0; k <= 40; k++) {
                  const float u = lo + (hi - lo) * k / 40.0f;
                  const uint16_t w1 = pwmDesdeBase(b1, u, m1, PWM_PARADA_US), w2 = pwmDesdeBase(b2, -u, m2, PWM_PARADA_US);
                  COMPROBAR(w1 >= p1 && w1 <= m1 && w2 >= p2 && w2 <= m2, "(2) b %d/%d p %d/%d m %d/%d u %.3f -> %u/%u", b1, b2, p1, p2, m1, m2, u, w1, w2);
                }
                for (float u : {-1e9f, 1e9f, (float)NAN, (float)INFINITY, -(float)INFINITY, lo - 7.0f, hi + 7.0f}) {
                  const uint16_t w1 = acotarPwmMotor(pwmDesdeBase(b1, u, m1, PWM_PARADA_US), p1, m1);
                  const uint16_t w2 = acotarPwmMotor(pwmDesdeBase(b2, -u, m2, PWM_PARADA_US), p2, m2);
                  COMPROBAR(w1 >= p1 && w1 <= m1 && w2 >= p2 && w2 <= m2, "(2) acotacion final u %g", u);
                }
              }
  printf("(2) %ld configuraciones, %ld validas: PWM dentro de [pmin_i, pmax_i]\n", n2, nv);
  // (3)
  float lo, hi;
  Actuador a202{1087, 1134, 1071, 1065, 1150, 1150, 20};
  COMPROBAR(limitesActuador(a202, lo, hi) && lo == -16 && hi == 20, "(3) 2.0.2: [%g, %g]", lo, hi);
  printf("(3) 2.0.2: u en [%g, %g]\n", lo, hi);
  Actuador a203{1091, 1138, 1071, 1065, 1150, 1158, 20};
  COMPROBAR(limitesActuador(a203, lo, hi) && lo == -20 && hi == 20, "(3) 2.0.3: [%g, %g]", lo, hi);
  printf("(3) 2.0.3: u en [%g, %g]; u=-20 -> PWM %u/%u; u=+20 -> PWM %u/%u\n", lo, hi, pwmDesdeBase(1091, -20, 1150, 1000),
         pwmDesdeBase(1138, 20, 1158, 1000), pwmDesdeBase(1091, 20, 1150, 1000), pwmDesdeBase(1138, -20, 1158, 1000));
  COMPROBAR(pwmDesdeBase(1091, -20, 1150, 1000) == 1071 && pwmDesdeBase(1138, 20, 1158, 1000) == 1158 &&
            pwmDesdeBase(1091, 20, 1150, 1000) == 1111 && pwmDesdeBase(1138, -20, 1158, 1000) == 1118, "(3) PWM extremos");
  Actuador a203b{1091, 1138, 1071, 1065, 1150, 1150, 20};   // 2.0.3 sin PMAX: el tope 1150 limita u_lo a -12
  COMPROBAR(limitesActuador(a203b, lo, hi) && lo == -12 && hi == 20, "(3) bases 2.0.3 con PMAX 1150/1150: [%g, %g]", lo, hi);
  printf("(3) bases 1091/1138 con tope 1150/1150: u en [%g, %g]\n", lo, hi);
  // (4) secuencia de comandos (cada paso debe ser válido, como exige el firmware)
  Actuador s{BASE1_DEFECTO_US, BASE2_DEFECTO_US, PMIN_DEFECTO_US, PMIN_DEFECTO_US, PWM_MAX_DEFECTO_US, PWM_MAX_DEFECTO_US, U_MAX_ABS_US};
  struct Paso { const char *n; uint16_t b1, b2, p1, p2, m1, m2; };
  const Paso pasos[] = {{"arranque", 1079, 1126, 1065, 1065, 1150, 1150}, {"PMAX 1150 1158", 1079, 1126, 1065, 1065, 1150, 1158},
                        {"BASE 1091 1138", 1091, 1138, 1065, 1065, 1150, 1158}, {"PMIN 1071 1065", 1091, 1138, 1071, 1065, 1150, 1158},
                        {"BASE 1087 1134", 1087, 1134, 1071, 1065, 1150, 1158}, {"PMAX 1150 1150", 1087, 1134, 1071, 1065, 1150, 1150}};
  for (const Paso &p : pasos) {
    s.base1 = p.b1; s.base2 = p.b2; s.pmin1 = p.p1; s.pmin2 = p.p2; s.pmax1 = p.m1; s.pmax2 = p.m2;
    const bool ok = limitesActuador(s, lo, hi);
    printf("(4) %-16s -> %s u en [%g, %g]\n", p.n, ok ? "valido," : "RECHAZADO,", lo, hi);
    COMPROBAR(ok, "(4) %s", p.n);
  }
  COMPROBAR(lo == -16 && hi == 20, "(4) vuelta a 2.0.2");
  // (5)
  COMPROBAR(pmaxValido(1150, 1158, PMAX_MIN_US, PWM_MAX1_ABS_US, PWM_MAX2_ABS_US), "(5) 1150/1158");
  COMPROBAR(!pmaxValido(1151, 1158, PMAX_MIN_US, PWM_MAX1_ABS_US, PWM_MAX2_ABS_US), "(5) 1151 motor 1");
  COMPROBAR(!pmaxValido(1150, 1159, PMAX_MIN_US, PWM_MAX1_ABS_US, PWM_MAX2_ABS_US), "(5) 1159 motor 2");
  COMPROBAR(!pmaxValido(1099, 1150, PMAX_MIN_US, PWM_MAX1_ABS_US, PWM_MAX2_ABS_US), "(5) 1099");
  COMPROBAR(rampaValida(1, RAMPA_REF_MIN_DEG_S, RAMPA_REF_MAX_DEG_S) && rampaValida(8, 1, 10) && rampaValida(10, 1, 10), "(5) rampa valida");
  COMPROBAR(!rampaValida(0.99f, 1, 10) && !rampaValida(10.01f, 1, 10) && !rampaValida(NAN, 1, 10) && !rampaValida(INFINITY, 1, 10) &&
            !rampaValida(-5, 1, 10), "(5) rampa invalida");
  printf("(5) PMAX y RAMPA: bordes comprobados\n");
  // (6) lazo cerrado aleatorio
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> U(-1, 1);
  ParamR2 p{};
  p.kp = 1.45f; p.ki = 0.55f; p.kd = 1.00f; p.rampa = 8.0f; p.cff = R2_REC_CFF; p.vci = R2_REC_VCI; p.ffc = R2_REC_FFC;
  p.fcOn = R2_REC_FC_ON; p.fcOff = R2_REC_FC_OFF; p.fcVmax = R2_REC_FC_VMAX; p.fcDir = true; p.congelaRampa = false;
  limitesActuador(a203, p.uLo, p.uHi);
  EstadoR2 e{0, 0, 0};
  float ang = 0, ref = 0; long nsat = 0, naw = 0, nic = 0;
  const float dt = 0.01f;
  for (long k = 0; k < 2000000; k++) {
    if (k % 3000 == 0) { ref = 20.0f * U(rng); }
    if (k % 50000 == 0) { e.refInst = ang = 25.0f * U(rng); e.iTerm = 0; e.sfc = 0; }
    ang += 0.05f * U(rng); if (ang > 40) ang = 40; if (ang < -40) ang = -40;
    const float gx = 40.0f * U(rng) * (U(rng) > 0.8f ? 1.0f : 0.05f);
    const float r0 = e.refInst, i0 = e.iTerm;
    const SalidaR2 o = pasoControlR2(p, e, ref, ang, gx, dt);
    COMPROBAR(o.u >= p.uLo && o.u <= p.uHi && e.iTerm >= p.uLo && e.iTerm <= p.uHi, "(6) u/I fuera k %ld", k);
    COMPROBAR(fabsf(e.refInst - r0) <= p.rampa * dt + 1e-5f, "(6) rampa k %ld", k);
    if (o.bloqSat) { naw++; COMPROBAR(e.iTerm == i0, "(6) antiwindup k %ld", k); }
    if (o.bloqIC) nic++;
    if (o.sat) nsat++;
    const uint16_t w1 = acotarPwmMotor(pwmDesdeBase(1091, o.u, 1150, PWM_PARADA_US), 1071, 1150);
    const uint16_t w2 = acotarPwmMotor(pwmDesdeBase(1138, -o.u, 1158, PWM_PARADA_US), 1065, 1158);
    COMPROBAR(w1 >= 1071 && w1 <= 1111 && w2 >= 1118 && w2 <= 1158, "(6) PWM %u/%u", w1, w2);
    COMPROBAR(pwmDesdeBase(1091, o.u, 1150, PWM_PARADA_US) == w1 && pwmDesdeBase(1138, -o.u, 1158, PWM_PARADA_US) == w2,
              "(6) la acotacion final actuo con u dentro de limites");
  }
  printf("(6) lazo cerrado 2e6 pasos: saturada %ld, antiwindup %ld, IC %ld\n", nsat, naw, nic);
  printf("%s (%d fallos)\n", fallos ? "VERIFICACION FALLIDA" : "VERIFICACION SUPERADA", fallos);
  return fallos ? 1 : 0;
}

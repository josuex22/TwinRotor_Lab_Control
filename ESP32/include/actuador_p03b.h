// Actuador del P03B-ID 2.0.3: límites de u y conversión u -> PWM por motor. Cabecera pura (sin Arduino) para
// verificarla en el PC (test_host\test_actuador.cpp). Con pmax1 = pmax2 = 1150 reproduce exactamente el 2.0.2.
//   PWM1 (derecho)   = base1 + u      PWM2 (izquierdo) = base2 - u
//   u_hi = min(uMax, pmax1 - base1, base2 - pmin2)
//   u_lo = max(-uMax, pmin1 - base1, base2 - pmax2)
//   Configuración válida solo si u_lo < 0 < u_hi (implica pmin1 < base1 < pmax1 y pmin2 < base2 < pmax2).
#pragma once

#include <math.h>
#include <stdint.h>

struct Actuador {
  uint16_t base1, base2, pmin1, pmin2, pmax1, pmax2;
  float uMax;
};

static inline bool limitesActuador(const Actuador &a, float &lo, float &hi) {
  hi = fminf(a.uMax, fminf((float)a.pmax1 - a.base1, (float)a.base2 - a.pmin2));
  lo = fmaxf(-a.uMax, fmaxf((float)a.pmin1 - a.base1, (float)a.base2 - a.pmax2));
  return lo < 0 && hi > 0;
}

// PWM ordenado a partir de base + du (du = +u para el motor 1, -u para el motor 2). Como el 2.0.2: acotado al
// tope del motor y a >= parada; además (2.0.3) un du no finito se trata como 0 (PWM = base).
static inline uint16_t pwmDesdeBase(uint16_t base, float du, uint16_t pmax, uint16_t parada) {
  float v = base + du;
  if (!isfinite(v)) v = base;
  if (v > pmax) v = pmax;
  if (v < parada) v = parada;
  return (uint16_t)lroundf(v);
}

// Acotación final (2.0.3) de cada PWM escrito con motores activos fuera de la rampa de arranque: [pmin, pmax].
static inline uint16_t acotarPwmMotor(uint16_t us, uint16_t pmin, uint16_t pmax) {
  if (us > pmax) return pmax;
  if (us < pmin) return pmin;
  return us;
}

static inline bool pmaxValido(uint32_t m1, uint32_t m2, uint16_t minimo, uint16_t abs1, uint16_t abs2) {
  return m1 >= minimo && m1 <= abs1 && m2 >= minimo && m2 <= abs2;
}

static inline bool rampaValida(float v, float mn, float mx) { return isfinite(v) && v >= mn && v <= mx; }

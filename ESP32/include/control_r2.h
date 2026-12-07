// Ley de control R2 (P03B-ID 2.0.2). Cabecera pura (sin Arduino) para poder verificarla en el PC
// (test_host) contra la simulación de MATLAB (DISENO_PID_R2\scripts\R2_simular.m).
// 2.0.2: bandera fcDir para la condición de velocidad de la CF:
//   fcDir = false (regla 2.0.1): s = 0 si |Gx| > fcVmax
//   fcDir = true  (propuesta)  : s = 0 si |Gx| > fcVmax Y Gx·err > 0 (solo si se acerca rápido a la referencia;
//                                al alejarse rápido, la CF puede activarse o mantenerse)
//
//   refInst: rampa de RAMPA °/s hacia refFinal (parte del ángulo medido al iniciar el control y, si
//            REF cambia durante el control, sigue desde su valor actual: el integrador NO se reinicia)
//   err  = refInst - theta
//   uP   = kp·err ; uD = -kd·Gx (derivada de la medición)
//   uFF  = cff·refInst                                     (prealimentación; cff = 0 la desactiva)
//   uFC  = ffc·s, s ∈ {-1, 0, +1}: s = sign(err) si |err| > fcOn; s = 0 si |err| < fcOff; en medio
//          conserva su valor (se anula si err cambia de signo); s = 0 si |Gx| > fcVmax (la
//          compensación solo actúa con la barra casi detenida). ffc = 0 la desactiva.
//   Integración (dI = ki·err·dt) suspendida si:
//     - saturación: la acción TOTAL uP + I + uD + uFF + uFC saldría de [uLo, uHi] y dI empuja hacia fuera
//       (antiwindup del 2.0, ahora sobre la acción total);
//     - IC: la barra se acerca a la referencia con |Gx| > vci (Gx·err > 0); vci <= 0 la desactiva;
//     - CR: refInst ≠ refFinal (referencia en rampa); congelaRampa = false la desactiva.
//   I acotado a [uLo, uHi]; u = sat(uP + I + uD + uFF + uFC, uLo, uHi).
#pragma once

#include <math.h>
#include <stdint.h>

struct ParamR2 {
  float kp, ki, kd;
  float rampa;          // °/s
  float cff;            // µs/° (0 = sin prealimentación)
  float vci;            // °/s (<= 0 = sin integración condicionada)
  float ffc;            // µs (<= 0 = sin compensación de fricción)
  float fcOn, fcOff;    // ° (0 < fcOff < fcOn)
  float fcVmax;         // °/s (<= 0 = sin condición de velocidad)
  bool fcDir;           // 2.0.2: false = regla 2.0.1; true = la condición de velocidad solo actúa si Gx·err > 0
  bool congelaRampa;
  float uLo, uHi;
};

struct EstadoR2 {
  float refInst;
  float iTerm;
  int8_t sfc;
};

struct SalidaR2 {
  float u, uSin, uP, uD, uFF, uFC, err;
  bool sat, bloqSat, bloqIC, bloqCR;
};

static inline float limitarR2(float x, float lo, float hi) { return x > hi ? hi : (x < lo ? lo : x); }

static inline SalidaR2 pasoControlR2(const ParamR2 &p, EstadoR2 &s, float refFinal, float ang, float gxc, float dt) {
  SalidaR2 o{};
  const float paso = p.rampa * dt;
  if (s.refInst < refFinal) s.refInst = fminf(refFinal, s.refInst + paso);
  else if (s.refInst > refFinal) s.refInst = fmaxf(refFinal, s.refInst - paso);
  const float err = s.refInst - ang;
  o.err = err;
  o.uP = p.kp * err;
  o.uD = -p.kd * gxc;
  o.uFF = p.cff * s.refInst;
  if (p.ffc > 0.0f) {
    if (fabsf(err) > p.fcOn) s.sfc = err > 0.0f ? 1 : -1;
    else if (fabsf(err) < p.fcOff) s.sfc = 0;
    if (s.sfc != 0 && ((err > 0.0f) != (s.sfc > 0))) s.sfc = 0;
    if (p.fcVmax > 0.0f && (!p.fcDir || gxc * err > 0.0f) && fabsf(gxc) > p.fcVmax) s.sfc = 0;
  } else {
    s.sfc = 0;
  }
  o.uFC = p.ffc * (float)s.sfc;
  const float dI = p.ki * err * dt;
  const float uPr = o.uP + s.iTerm + o.uD + o.uFF + o.uFC;
  o.bloqSat = (uPr > p.uHi && dI > 0.0f) || (uPr < p.uLo && dI < 0.0f);
  o.bloqIC = p.vci > 0.0f && (gxc * err > 0.0f) && fabsf(gxc) > p.vci;
  o.bloqCR = p.congelaRampa && s.refInst != refFinal;
  if (!(o.bloqSat || o.bloqIC || o.bloqCR)) s.iTerm = limitarR2(s.iTerm + dI, p.uLo, p.uHi);
  o.uSin = o.uP + s.iTerm + o.uD + o.uFF + o.uFC;
  o.u = limitarR2(o.uSin, p.uLo, p.uHi);
  o.sat = o.u != o.uSin;
  return o;
}

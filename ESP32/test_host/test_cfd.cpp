// Verificación en el PC (sin ESP32 ni motores) de la bandera CFD del firmware 2.0.2 (include/control_r2.h).
//  (b) Réplica sobre el tramo -8 REAL de la secuencia 5.1 (θ, Gx y refInst medidos): el estado de la CF del
//      firmware, con fcDir = 0 y fcDir = 1, debe coincidir muestra a muestra con la réplica de MATLAB
//      (tramo_menos8_real.csv, columnas sfc_actual_matlab y sfc_prop_matlab).
//  (c) Tabla de verdad exhaustiva frente a una implementación de referencia escrita aparte (abajo).
// Compilar:  g++ -O2 -std=c++17 -Wall -I../include test_cfd.cpp -o test_cfd.exe
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include "control_r2.h"

static int ref_cf(float e, float g, int s, bool dir) {   // referencia independiente (on 0,3, off 0,1, vmax 0,3)
  int x = s;
  if (std::fabs(e) > 0.3f) x = e > 0 ? 1 : -1;
  else if (std::fabs(e) < 0.1f) x = 0;
  if (x != 0 && ((e > 0) != (x > 0))) x = 0;
  const bool rapido = std::fabs(g) > 0.3f;
  const bool acerca = g * e > 0;
  if (rapido && (!dir || acerca)) x = 0;
  return x;
}

static ParamR2 param(bool dir) {
  ParamR2 p{};
  p.kp = 1.45f; p.ki = 0.40f; p.kd = 1.00f; p.rampa = 5.0f; p.cff = 0.15f; p.vci = 2.0f; p.ffc = 3.0f;
  p.fcOn = 0.3f; p.fcOff = 0.1f; p.fcVmax = 0.3f; p.fcDir = dir; p.congelaRampa = false; p.uLo = -16; p.uHi = 20;
  return p;
}

int main(int argc, char **argv) {
  const char *fin = argc > 1 ? argv[1] : "tramo_menos8_real.csv";
  bool ok = true;
  // (b) réplica real
  FILE *f = fopen(fin, "r");
  if (!f) { printf("No se puede abrir %s\n", fin); return 2; }
  char cab[256]; if (!fgets(cab, sizeof cab, f)) return 2;
  ParamR2 pa = param(false), pb = param(true);
  EstadoR2 sa{0, 0, 0}, sb{0, 0, 0};
  double r, th, gx, ma, mb; int n = 0, difA = 0, difB = 0, actA = 0, actB = 0;
  while (fscanf(f, "%lf,%lf,%lf,%lf,%lf\n", &r, &th, &gx, &ma, &mb) == 5) {
    sa.refInst = sb.refInst = (float)r;            // refInst medida (sin rampa propia)
    pasoControlR2(pa, sa, (float)r, (float)th, (float)gx, 0.01f);
    pasoControlR2(pb, sb, (float)r, (float)th, (float)gx, 0.01f);
    difA += sa.sfc != (int)ma; difB += sb.sfc != (int)mb; actA += sa.sfc != 0; actB += sb.sfc != 0; n++;
  }
  fclose(f);
  printf("(b) tramo -8 real: %d muestras | CFD 0: CF activa %.2f%%, discrepancias con MATLAB %d | CFD 1: %.2f%%, discrepancias %d\n",
         n, 100.0 * actA / n, difA, 100.0 * actB / n, difB);
  ok = ok && n > 0 && difA == 0 && difB == 0;
  // (c) tabla de verdad exhaustiva
  const float es[] = {0.5f, 0.2f, 0.05f, -0.05f, -0.2f, -0.5f}, gs[] = {1.0f, 0.1f, 0.0f, -0.1f, -1.0f};
  int casos = 0, malos = 0, difieren = 0;
  for (bool dir : {false, true})
    for (float e : es)
      for (float g : gs)
        for (int s0 = -1; s0 <= 1; s0++) {
          ParamR2 p = param(dir); EstadoR2 s{e, 0.0f, (int8_t)s0};
          pasoControlR2(p, s, e, 0.0f, g, 0.01f);     // refInst = refFinal = e (sin rampa), θ = 0 -> err = e
          const int esp = ref_cf(e, g, s0, dir);
          malos += s.sfc != esp; casos++;
          if (dir) { EstadoR2 s2{e, 0.0f, (int8_t)s0}; ParamR2 p0 = param(false); pasoControlR2(p0, s2, e, 0.0f, g, 0.01f); difieren += s2.sfc != s.sfc; }
        }
  printf("(c) tabla de verdad: %d casos, %d discrepancias con la referencia; %d casos en que CFD 1 difiere de CFD 0\n", casos, malos, difieren);
  ok = ok && malos == 0;
  printf("%s\n", ok ? "VERIFICACION SUPERADA" : "VERIFICACION FALLIDA");
  return ok ? 0 : 1;
}

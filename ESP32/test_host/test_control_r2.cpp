// Verificación en el PC (sin ESP32 ni motores) de la ley de control del firmware 2.0.1
// (include/control_r2.h) frente a la simulación de MATLAB (R2_simular.m).
//
// Entrada: vectores_r2.csv generado por DISENO_PID_R2\scripts\R2_vectores_firmware.m
//   línea 1: kp ki kd rampa cff vci ffc fcOn fcOff fcVmax congelaRampa uLo uHi dt  (separados por comas)
//   resto  : escenario, k, refFinal, ang, gxc, u_matlab, I_matlab, uff_matlab, ufc_matlab, inicio(1 = iniciar control)
// Salida: resultado_r2.csv (u, I, uFF, uFC del firmware) y resumen por consola. Código de salida 0 si
// max|Δu| y max|ΔI| < 0,05 µs y la compensación de fricción coincide exactamente.
// Tolerancia: el firmware usa float y MATLAB double. Al final de una rampa, la referencia instantánea
// puede llegar a refFinal un paso antes o después; con CR activa eso cambia un único incremento del
// integrador (ki·err·dt <= 0,4·12·0,01 = 0,048 µs), que queda como desfase constante. Es 20 veces
// menor que la cuantización del PWM (1 µs). Cualquier error lógico daría diferencias de µs.
//
// Compilar:  g++ -O2 -std=c++17 -I../include test_control_r2.cpp -o test_control_r2.exe
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include "control_r2.h"

int main(int argc, char **argv) {
  const char *fin = argc > 1 ? argv[1] : "vectores_r2.csv";
  const char *fout = argc > 2 ? argv[2] : "resultado_r2.csv";
  FILE *f = fopen(fin, "r");
  if (!f) { printf("No se puede abrir %s\n", fin); return 2; }
  FILE *g = fopen(fout, "w");
  ParamR2 p{};
  int cr = 0;
  float dt = 0.01f;
  if (fscanf(f, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f,%d,%f,%f,%f\n", &p.kp, &p.ki, &p.kd, &p.rampa, &p.cff, &p.vci, &p.ffc, &p.fcOn,
             &p.fcOff, &p.fcVmax, &cr, &p.uLo, &p.uHi, &dt) != 14) {
    printf("Cabecera de parámetros no válida\n");
    return 2;
  }
  p.congelaRampa = cr != 0;
  fprintf(g, "escenario,k,u_fw,I_fw,uff_fw,ufc_fw,du,dI\n");
  EstadoR2 s{0, 0, 0};
  int esc, k, ini, n = 0, nSat = 0, nIC = 0, nCR = 0, nCF = 0;
  double ref, ang, gx, um, Im, uffm, ufcm, maxDu = 0, maxDI = 0, maxDff = 0, maxDfc = 0;
  while (fscanf(f, "%d,%d,%lf,%lf,%lf,%lf,%lf,%lf,%lf,%d\n", &esc, &k, &ref, &ang, &gx, &um, &Im, &uffm, &ufcm, &ini) == 10) {
    if (ini) { s.refInst = (float)ang; s.iTerm = 0; s.sfc = 0; }   // iniciarControl: refInst = ángulo medido, I = 0
    const SalidaR2 o = pasoControlR2(p, s, (float)ref, (float)ang, (float)gx, dt);
    const double du = fabs(o.u - um), dI = fabs(s.iTerm - Im);
    maxDu = fmax(maxDu, du); maxDI = fmax(maxDI, dI);
    maxDff = fmax(maxDff, fabs(o.uFF - uffm)); maxDfc = fmax(maxDfc, fabs(o.uFC - ufcm));
    nSat += o.bloqSat; nIC += o.bloqIC; nCR += o.bloqCR; nCF += s.sfc != 0;
    fprintf(g, "%d,%d,%.6f,%.6f,%.6f,%.6f,%.3e,%.3e\n", esc, k, o.u, s.iTerm, o.uFF, o.uFC, du, dI);
    n++;
  }
  fclose(f); fclose(g);
  printf("Muestras: %d | max|du| = %.3e us | max|dI| = %.3e us | max|dFF| = %.3e | max|dCF| = %.3e\n", n, maxDu, maxDI, maxDff, maxDfc);
  printf("Muestras con: antiwindup %d, IC %d, CR %d, CF activa %d\n", nSat, nIC, nCR, nCF);
  const bool ok = n > 0 && maxDu < 0.05 && maxDI < 0.05 && maxDfc < 1e-6 && maxDff < 1e-4;
  printf("%s\n", ok ? "VERIFICACION SUPERADA" : "VERIFICACION FALLIDA");
  return ok ? 0 : 1;
}

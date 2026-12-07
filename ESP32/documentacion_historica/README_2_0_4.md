# Firmware P03B-ID 2.0.4: referencia hasta ±30°

**Estado:** compilado (27/11/2026), sin avisos; RAM 7,3 % y Flash 25,9 %. **NO CARGADO.** El 2.0.3 (`..\P03B_2_0_3\`) no se modifica.

**Único cambio respecto del 2.0.3:** `REF_ABS_MAX_DEG` pasa de 20 a 30 (`include/config_p03b.h`), para la meta de ±30°. Fuera de los comentarios, las fuentes solo difieren en esa constante y en `VERSION_FIRMWARE`.
- `control_r2.h`, `actuador_p03b.h` y `protocolo_p03b.h` son idénticos.
- La comprobación es la de siempre: \|REF\| ≤ 30 y la REF a 3° dentro de LIM. LIM sigue limitado a ±40.

**No cambian:** el perfil 203 (GAN 1,45/0,55/1,00, RAMPA 8, bases 1091/1138, PMIN 1071/1065, PMAX 1150/1158 y u ∈ [−20, 20]), las protecciones, las tramas ni los comandos. `README_2_0_3.md` sigue valiendo para todo lo demás.

**LIM para las referencias nuevas:**
- \|REF\| = 25 necesita LIM ≥ ±28. Se propone **±30**.
- \|REF\| = 30 necesita LIM ≥ ±33. Se propone **±35**.
- Recorrido libre medido con hélices: de −65,1° a +70,5° (27/11, 23:52).

**Cargar:** `pio.exe run -e esp32dev -t upload -d "DISENO_PID_R2\firmware\P03B_2_0_4"`. **Solo con autorización y con los 12 V desconectados.** Después hay que comprobar:
- «P03B-ID 2.0.4» al arrancar;
- el montaje 180,40 en NVS;
- con `ejecutar_corrida_r2_203.ps1 -Id CFG -Ref 25 -Lim 30 -SoloConfigurar`, el perfil 203 confirmado;
- que `REF 31` y `REF 28` con LIM ±30 se rechazan.

function R2_vectores_firmware(modo)
%R2_VECTORES_FIRMWARE  Vectores de prueba para verificar control_r2.h (firmware 2.0.1) en el PC.
%   Simula con R2_simular (sin ruido; el controlador ve θ y ω exactos) varios escenarios con los
%   complementos de R2 activos ("R2", por defecto) o desactivados ("R1": ley del 2.0), con saturación
%   y cambios de REF sin reiniciar, y escribe firmware\P03B_2_0_1\test_host\vectores_r2.csv o
%   vectores_r1.csv (formato descrito en test_control_r2.cpp).
arguments
    modo (1,1) string = "R2"
end
aqui = fileparts(mfilename('fullpath'));
dst = fullfile(fileparts(aqui), 'firmware', 'P03B_2_0_1', 'test_host', "vectores_" + lower(modo) + ".csv");
Ct = struct('kp', 1.45, 'ki', 0.40, 'kd', 1.00, 'rampa', 5, 'congela_rampa', true, 'cff', 0.15, 'ff_modo', 1, ...
    'vci', 2, 'Ffc', 3, 'fc_on', 0.3, 'fc_off', 0.1, 'fc_vmax', 0.3);
if modo == "R1"   % complementos desactivados (simulación: vci = Inf; firmware: vci = 0, ffc = 0)
    Ct.congela_rampa = false; Ct.cff = 0; Ct.vci = Inf; Ct.Ffc = 0; Ct.fc_vmax = Inf;
elseif modo == "R2"   % R2 recomendado ("R2 REC"): sin CR
    Ct.congela_rampa = false;
end                   % "R2CR": R2 + CR (cobertura de todas las ramas)
fw = @(x) double(isfinite(x)) .* min(x, realmax);   % en el firmware, 0 = desactivado
PL = R2_plantas(); sel = ["FC-S2", "FC-S1", "Hist-aguda", "B-lin", "Fs6", "Bx1.9-S1", "FC-S1"];
idx = arrayfun(@(s) find(string({PL.nombre}) == s), sel);
th0 = [-9 9 0 4 -4 9 9]'; d = [0 3 0 -3 6 -6 9]';     % el 7.º es inalcanzable a propósito (satura: antiwindup)
Pl = struct();
for f = ["K", "b", "tau", "L", "Fc_us", "Fs_us", "c1", "H", "thr", "ws"], Pl.(f) = [PL(idx).(f)]'; end
Pl.th0 = th0; Pl.d0_us = d; Pl.esc_fase = 0.01 * ones(numel(idx), 1);
Ref = struct('tR', [0 18 36], 'R', [8 -4 0; -8 8 4; 4 -4 0; -10 10 0; 6 -6 0; -10 0 -10; -10 10 -10]);
act = struct('base1', 1087, 'base2', 1134, 'u_lo', -16, 'u_hi', 20, 'pmax', 1150);
S = R2_simular(Pl, Ct, Ref, T = 55, ruido = false, act = act, doble = true);
fid = fopen(dst, 'w');
fprintf(fid, '%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.6f,%.6f,%.6f\n', Ct.kp, Ct.ki, Ct.kd, Ct.rampa, Ct.cff, ...
    fw(Ct.vci), Ct.Ffc, Ct.fc_on, Ct.fc_off, fw(Ct.fc_vmax), Ct.congela_rampa, act.u_lo, act.u_hi, S.op.dt);
for i = 1:S.N
    for k = 1:numel(S.t)
        fprintf(fid, '%d,%d,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%.9g,%d\n', i, k, S.ref(i, k), S.th(i, k), S.w(i, k), S.u(i, k), ...
            S.I(i, k), S.uff(i, k), S.ufc(i, k), k == 1);
    end
end
fclose(fid);
fprintf('Vectores: %d escenarios × %d muestras -> %s\n', S.N, numel(S.t), dst);
fprintf('Muestras con IC %d, CF activa %d, saturadas %d\n', nnz(S.ci), nnz(S.ufc ~= 0), nnz(S.sat));
end

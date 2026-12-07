function P = R2_plantas()
%R2_PLANTAS  Plantas para evaluar R1/R2 (θ en °, u en µs). Origen de cada una:
%   Identificadas en R2_modelo con TODOS los registros (15) [C]; validación cruzada por grupos:
%     "FC-S2"  FC + histéresis de Dahl (H 12,3, θr 25,7) + Fc 5,0 (Fs = Fc)      <- nominal R2
%     "B-S2"   B  + histéresis de Dahl (H 9,7, θr 18,9) + Fc 4,9
%     "FC-S1"  FC + par de sostén absoluto c1 0,58 µs/° + Fc 5,6
%     "B-S1"   B  + c1 0,52 µs/° + Fc 5,4
%   Optimistas (diseño de R1):  "FC-ant" (Fc = Fs = 2, d constante), "B-lin" (sin fricción).
%   Estrés [H]:
%     "Hist-aguda"  FC, Fc 2 + histéresis H 4 µs con θr 0,5° (salto de ≈ 8 µs del par al invertir el
%                   sentido: lo sugerido por VP3 y por los trims de P03A, no reproducido por el ajuste global)
%     "Fs6"         FC, Fc 2, Fs 6 (adherencia clásica)
%     "FCx1.2-S2"   esquina de márgenes de la familia (FC ×1,2, τ 0,10, L 0,15) con la fricción y la
%                   histéresis de FC-S2
%     "Bx1.9-S1"    esquina de ganancia alta de B (×1,9, L 0,14) con c1 y Fc de B-S1
%   Par constante por sesión d (µs; std entre registros 3–5 µs): se recorre en los escenarios.
fc = struct('K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08);
bb = struct('K', 1.282, 'b', 0.670, 'tau', 0, 'L', 0.09);
P = struct('nombre', {}, 'grupo', {}, 'K', {}, 'b', {}, 'tau', {}, 'L', {}, 'Fc_us', {}, 'Fs_us', {}, 'c1', {}, ...
    'H', {}, 'thr', {}, 'ws', {});
P(end + 1) = mk("FC-S2", "identificada", fc, 4.99, 4.99, 0, 12.27, 25.7);
P(end + 1) = mk("B-S2", "identificada", bb, 4.94, 4.94, 0, 9.70, 18.9);
P(end + 1) = mk("FC-S1", "identificada", fc, 5.58, 5.58, 0.577, 0, 1);
P(end + 1) = mk("B-S1", "identificada", bb, 5.44, 5.44, 0.519, 0, 1);
P(end + 1) = mk("FC-ant", "optimista", fc, 2, 2, 0, 0, 1);
P(end + 1) = mk("B-lin", "optimista", bb, 0, 0, 0, 0, 1);
P(end + 1) = mk("Hist-aguda", "estres", fc, 2, 2, 0, 4, 0.5);
P(end + 1) = mk("Fs6", "estres", fc, 2, 6, 0, 0, 1);
f12 = fc; f12.K = fc.K * 1.2; f12.tau = 0.10; f12.L = 0.15;
P(end + 1) = mk("FCx1.2-S2", "estres", f12, 4.99, 4.99, 0, 12.27, 25.7);
b19 = bb; b19.K = bb.K * 1.9; b19.L = 0.14;
P(end + 1) = mk("Bx1.9-S1", "estres", b19, 5.44, 5.44, 0.519, 0, 1);
% Verificación de ciclos límite de la compensación de fricción (sin fricción; no entran en el conjunto
% de diseño, índices 11–13): FC lineal, esquina FC ×1,2 (τ 0,10, L 0,15) y B ×1,9 (L 0,14) lineales.
P(end + 1) = mk("FC-lin", "verificacion", fc, 0, 0, 0, 0, 1);
P(end + 1) = mk("FCx1.2-lin", "verificacion", f12, 0, 0, 0, 0, 1);
P(end + 1) = mk("Bx1.9-lin", "verificacion", b19, 0, 0, 0, 0, 1);
end

function p = mk(nombre, grupo, m, Fc, Fs, c1, H, thr)
    p = struct('nombre', nombre, 'grupo', grupo, 'K', m.K, 'b', m.b, 'tau', m.tau, 'L', m.L, 'Fc_us', Fc, ...
        'Fs_us', Fs, 'c1', c1, 'H', H, 'thr', thr, 'ws', 0);
end

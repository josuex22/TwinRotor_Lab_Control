function L = R2_lineal(gan, CF, opciones)
%R2_LINEAL  Márgenes del lazo LINEAL de R2 y análisis de los complementos no lineales.
%   gan = [Kp Ki Kd]; CF = struct('F', µs, 'on', °, 'off', °).
%   1) Márgenes exactos (allmargin) en la familia aprobada de 33 modelos (DP_familia) y en la misma
%      familia con el resorte identificado k (c1 de S1 o pendiente local H/θr de S2):
%         G(s) = K·e^{-Ls} / [(τs + 1)(s² + b·s + K·k)]
%      La prealimentación está fuera del lazo (no cambia márgenes ni polos). La integración
%      condicionada y la congelación en la rampa solo QUITAN la acción integral de forma temporal:
%      se comprueban también los márgenes del lazo PD (Ki = 0).
%   2) Compensación de fricción: relé con zona muerta a = on e histéresis b = off, amplitud F.
%      Función descriptiva (A >= a):
%         N(A) = (2F/(πA))·[√(1-(a/A)²) + √(1-(b/A)²)] - j·(2F/(πA²))·(a - b)
%      Ciclo límite previsto si 1 + G(jω)·(C(jω) + N(A)) = 0 (se busca en una rejilla). Se analiza
%      la planta SIN fricción (caso más desfavorable); con la fricción identificada (Fc ≈ 5 µs > F),
%      el relé neto (F - Fc) es disipativo.
arguments
    gan (1,3) double = [1.45 0.40 1.00]
    CF struct = struct('F', 2, 'on', 0.25, 'off', 0.1)
    opciones.k (1,:) double = [0 0.48 0.58]
end
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
camino = path; addpath(fullfile(raiz, 'DISENO_PID_ROBUSTO', 'scripts')); lim = onCleanup(@() path(camino));
Fm = DP_familia(); M = Fm.miembros;
s = tf('s');
filas = {};
for k = opciones.k
    for modo = ["PID", "PD"]
        if modo == "PID", C = pid(gan(1), gan(2), gan(3)); else, C = pid(gan(1), 0, gan(3)); end
        PM = nan(numel(M), 1); GM = PM; WC = PM; EST = false(numel(M), 1); SR = PM;
        for j = 1:numel(M)
            p = M(j);
            G = tf(p.K, conv([p.tau 1], [1 p.b p.K * k]), 'InputDelay', p.L);
            mg = allmargin(C * G);
            PM(j) = min(mg.PhaseMargin);
            gm = mg.GainMargin(mg.GMFrequency > 0.5 * max(mg.PMFrequency)); gm = gm(gm > 1);
            if isempty(gm), GM(j) = Inf; else, GM(j) = 20 * log10(min(gm)); end
            WC(j) = max(mg.PMFrequency); EST(j) = mg.Stable;
            Gp = pade(G, 4); cl = feedback(C * Gp, 1); SR(j) = max(real(pole(cl)));
        end
        [~, jp] = min(PM); [~, jg] = min(GM);
        filas{end + 1} = table(k, modo, min(PM), string(M(jp).nombre), min(GM), string(M(jg).nombre), all(EST), ...
            max(SR), min(WC), max(WC), 'VariableNames', {'k_resorte', 'modo', 'MF_min', 'modelo_MF_min', 'MG_min_dB', ...
            'modelo_MG_min', 'todos_estables', 'polo_dominante_peor', 'wc_min', 'wc_max'}); %#ok<AGROW>
    end
end
L.margenes = vertcat(filas{:});
disp(L.margenes);
% ---- función descriptiva de la compensación de fricción (plantas sin fricción, k = 0 y k = 0,5)
A = linspace(CF.on * 1.0001, 3, 600); a = CF.on; b = CF.off; F = CF.F;
N = (2 * F ./ (pi * A)) .* (sqrt(1 - (a ./ A).^2) + sqrt(1 - (min(b, A) ./ A).^2)) - 1i * (2 * F ./ (pi * A.^2)) * (a - b);
L.df.A = A; L.df.N = N; L.df.Nmax = max(abs(N));
w = logspace(-1, 1.5, 800); C = gan(1) + gan(2) ./ (1i * w) + gan(3) * 1i * w;
filas = {};
for k = [0 0.5]
    for j = 1:numel(M)
        p = M(j); G = p.K * exp(-1i * w * p.L) ./ ((p.tau * 1i * w + 1) .* ((1i * w).^2 + p.b * 1i * w + p.K * k));
        X = -1 ./ G - C;                         % debe igualar a N(A) en un ciclo límite
        Dm = abs(X(:) - N(:).');                 % w × A
        [dmin, ix] = min(Dm(:)); [iw, ia] = ind2sub(size(Dm), ix);
        rel = dmin / abs(N(ia));
        filas{end + 1} = table(k, string(p.nombre), rel < 0.05, A(ia), w(iw), rel, 'VariableNames', ...
            {'k_resorte', 'modelo', 'ciclo_previsto', 'A_deg', 'w_rad_s', 'dist_relativa'}); %#ok<AGROW>
    end
end
L.df.tabla = vertcat(filas{:});
L.df.resumen = groupsummary(L.df.tabla, 'k_resorte', {'sum', 'max', 'min'}, {'ciclo_previsto', 'A_deg'});
fprintf('CF: |N|max = %.2f µs/° (Kp = %.2f)\n', L.df.Nmax, gan(1));
disp(L.df.resumen);
end

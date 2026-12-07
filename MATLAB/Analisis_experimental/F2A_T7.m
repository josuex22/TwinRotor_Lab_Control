function T7 = F2A_T7(Tt, Tp)
%F2A_T7 Ensayo T7 (25/11/2026, otro integrante): sistema SIN realimentación [C].
%   Fuente: Datos_Experimentales\T7_Datos_Verificados.zip (extraído sin modificar en
%   datos_extraidos\T7_Datos_Verificados). Se usa T7_datos_limpios_50Hz.csv (columnas
%   originales; las filtradas y centradas del archivo son diagnóstico y NO se usan).
%
%   Verificación de que no hay PID: PWM1 = 1075 + u y PWM2 = 1130 - u en todas las muestras,
%   y u solo toma los valores programados {0, ±6, ±8} µs (pulsos), sin depender de θ.
%
%   Salidas (resultados\):
%     F2A_T7_inventario.csv            condiciones y calidad
%     F2A_T7_pulsos.csv                respuesta a cada pulso (desplazamiento que no se corrige)
%     F2A_T7_modelo.csv                validación del modelo identificado con T7 (lazo abierto) [C/S]
%     F2A_comparacion_sin_vs_con_control.csv
%   Modelo: ω' = -b ω + K [u(t-L) + d_j] (- c1·θ opcional) por ventana de pulso (desde el inicio
%   del pulso hasta el siguiente), con d_j y ω0_j libres; K, b, L fijos (G_B, G_FC) o estimados.
R = F2A_rutas();
dir7 = fullfile(R.extraidos, 'T7_Datos_Verificados');
D = readtable(fullfile(dir7, 'T7_datos_limpios_50Hz.csv'));
D = D(2:end, :);                    % la muestra t = 0 está separada 45 ms (artefacto indicado en LEEME_T7)
t = D.t_s; u = D.u_us; th = D.angulo_filtro_deg; w = D.gx_dps; Ts = 0.02;
sinPID = all(D.pwm1_us - 1075 == u) && all(1130 - D.pwm2_us == u) && all(ismember(u, [0 -6 6 -8 8]));

% ---------------------------------------------------------------- inventario
dt = diff(t);
T7.inventario = table(string('T7_Datos_Verificados.zip'), string('25/11/2026 (marca de los archivos)'), height(D), t(end) - t(1), ...
    median(dt) * 1e3, max(dt) * 1e3, sum(dt > 0.03), 1075, 1130, (1075 + 1130)/2, 1075 - 1130, ...
    string(mat2str(unique(u)')), sinPID, min(th), max(th), mean(th(t < 10)), mean(th(t > 120)), max(abs(w)), mean(D.acc_g), ...
    'VariableNames', {'archivo','fecha','muestras','duracion_s','dt_mediana_ms','dt_max_ms','huecos_mayor_30ms', ...
    'base1_us','base2_us','modo_comun_us','diferencial_en_u0_us','valores_u_us','sin_realimentacion_verificado', ...
    'theta_min_deg','theta_max_deg','theta_reposo_inicial_0_10s_deg','theta_reposo_final_120_125s_deg','gx_max_abs_deg_s','acc_media_g'});
writetable(T7.inventario, fullfile(R.res, 'F2A_T7_inventario.csv'));

% ---------------------------------------------------------------- pulsos
k0 = find(u ~= 0 & [0; u(1:end-1)] == 0);
k1 = find(u == 0 & [0; u(1:end-1)] ~= 0);
rows = {}; win = {};
for i = 1:numel(k0)
    a = k0(i); b = k1(i);                               % pulso [a, b)
    if i < numel(k0), c = k0(i+1) - 1; else, c = numel(t); end
    pre = t >= t(a) - 1 & t < t(a);
    thPre = mean(th(pre));
    fin = t > t(c) - 2 & t <= t(c);                     % últimos 2 s de reposo antes del pulso siguiente
    thFin = mean(th(fin));
    ex = th(a:c) - thPre; [~, ip] = max(abs(ex));
    pd = polyfit(t(fin), th(fin), 1);
    rows(end+1,:) = {i, t(a), u(a), t(b) - t(a), u(a) * (t(b) - t(a)), thPre, th(b) - thPre, ex(ip), ...
        thFin - thPre, max(abs(w(a:c))), w(b), t(c) - t(b), pd(1), sign(thFin - thPre) == sign(u(a))}; %#ok<AGROW>
    win{end+1} = a:c; %#ok<AGROW>
end
T7.pulsos = cell2table(rows, 'VariableNames', {'pulso','t_inicio_s','u_us','duracion_s','impulso_us_s','theta_previo_deg', ...
    'desplazamiento_fin_pulso_deg','desplazamiento_pico_deg','desplazamiento_residual_deg','gx_pico_abs_deg_s', ...
    'gx_al_terminar_pulso_deg_s','reposo_posterior_s','deriva_ultimos_2s_deg_s','residual_mismo_signo_que_u'});
writetable(T7.pulsos, fullfile(R.res, 'F2A_T7_pulsos.csv'));
T7.t = t; T7.u = u; T7.th = th; T7.w = w; T7.win = win;

% ---------------------------------------------------------------- modelo con T7 (lazo abierto)
seg = struct('u', {}, 'w', {}, 'th', {});
pre = 10;                                               % 0,2 s previos para el retardo
for i = 1:numel(win)
    idx = (win{i}(1) - pre):win{i}(end);
    seg(end+1) = struct('u', u(idx), 'w', w(idx), 'th', th(idx)); %#ok<AGROW>
end
mods = {'G_B (identificado, P03B)', 1.282, 0.670, 0.09, 0; 'G_FC (identificado, P03B, sin Coulomb)', 2.382, 1.355, 0.08, 0.145};
rows = {}; T7.sim = struct('nombre', {}, 'what', {});
for m = 1:size(mods, 1)
    for res = [false true]
        [fit, rth, dj, c1, wh] = oe(seg, mods{m,2}, mods{m,3}, mods{m,4}, mods{m,5}, Ts, pre, res, true);
        rows(end+1,:) = {mods{m,1}, res, mods{m,2}, mods{m,3}, mods{m,4}, mods{m,5}, c1, fit, rth, median(dj), 'fijo (libres d_j, ω0_j y c1 si resorte)'}; %#ok<AGROW>
        if ~res, T7.sim(end+1) = struct('nombre', mods{m,1}, 'what', {wh}); end
    end
end
% estimación tipo B en T7 (datos de lazo abierto): K, b, L en rejilla, d_j y ω0_j libres
best = Inf;
for L = 0:0.02:0.16
    for b = 0.05:0.05:3
        [~, ~, ~, ~, ~, r] = oe(seg, NaN, b, L, 0, Ts, pre, false, false);
        if r.res < best, best = r.res; sol = [r.K, b, L]; end
    end
end
[fit, rth, dj, c1, wh] = oe(seg, sol(1), sol(2), sol(3), 0, Ts, pre, false, true);
rows(end+1,:) = {'B estimado con T7 (lazo abierto)', false, sol(1), sol(2), sol(3), 0, c1, fit, rth, median(dj), 'estimado (K, b, L, d_j, ω0_j)'};
T7.sim(end+1) = struct('nombre', 'B estimado con T7', 'what', {wh});
% validación cruzada: estimar con los pulsos 1–4 (fase 1), validar en 5–8 (fase 2)
best = Inf;
for L = 0:0.02:0.16
    for b = 0.05:0.05:3
        [~, ~, ~, ~, ~, r] = oe(seg(1:4), NaN, b, L, 0, Ts, pre, false, false);
        if r.res < best, best = r.res; sol2 = [r.K, b, L]; end
    end
end
[fit, rth, dj, c1] = oe(seg(5:8), sol2(1), sol2(2), sol2(3), 0, Ts, pre, false, true);
rows(end+1,:) = {'B estimado con pulsos 1–4, validado en 5–8', false, sol2(1), sol2(2), sol2(3), 0, c1, fit, rth, median(dj), 'validación cruzada'};
[fit, rth, dj, c1] = oe(seg(5:8), 1.282, 0.670, 0.09, 0, Ts, pre, false, true);
rows(end+1,:) = {'G_B en los pulsos 5–8 (misma ventana de validación)', false, 1.282, 0.670, 0.09, 0, c1, fit, rth, median(dj), 'referencia de la validación cruzada'};
T7.modelo = cell2table(rows, 'VariableNames', {'modelo','con_resorte_c1','K_deg_s2_por_us','b_1_s','L_s','tau_s','c1_us_por_deg', ...
    'FIT_omega_pct','RMSE_theta_deg','d_mediana_us','tipo'});
writetable(T7.modelo, fullfile(R.res, 'F2A_T7_modelo.csv'));

% ---------------------------------------------------------------- plantas NO lineales identificadas (R2) en lazo abierto [S]
% Mismas ecuaciones de planta que DISENO_PID_R2\scripts\R2_simular.m (Coulomb con adherencia,
% resorte c1·θ, histéresis de Dahl, retardo, actuador de 1.er orden), con la u MEDIDA de T7
% como entrada y el estado inicial medido en cada ventana; d (y z0 en S2) por rejilla y ventana.
dirS = fullfile(R.raiz, 'DISENO_PID_R2', 'scripts'); camino = path; addpath(dirS); lim = onCleanup(@() path(camino));
PL = R2_plantas();
nombres = ["B-lin", "B-S1", "FC-S1", "FC-S2"];
rows = {}; T7.nl = struct('planta', {}, 'thsim', {}, 'wsim', {});
for p = 1:numel(nombres)
    P = PL(string({PL.nombre}) == nombres(p));
    ths = cell(numel(win), 1); wss = ths; e2 = []; ew = []; yw = []; dsel = zeros(numel(win), 1);
    for i = 1:numel(win)
        idx = win{i};
        [ths{i}, wss{i}, dsel(i)] = simAbierto(P, u(idx(1) - pre:idx(end)), th(idx(1)), w(idx(1)), th(idx), Ts, pre);
        e2 = [e2; (ths{i} - th(idx)).^2]; ew = [ew; wss{i} - w(idx)]; yw = [yw; w(idx)]; %#ok<AGROW>
    end
    rows(end+1,:) = {char(nombres(p)), P.K, P.b, P.L, P.tau, P.c1, P.Fc_us, P.H, sqrt(mean(e2)), ...
        100 * (1 - norm(ew) / norm(yw - mean(yw))), median(dsel)}; %#ok<AGROW>
    T7.nl(end+1) = struct('planta', char(nombres(p)), 'thsim', {ths}, 'wsim', {wss});
end
T7.modeloNL = cell2table(rows, 'VariableNames', {'planta','K','b','L_s','tau_s','c1_us_por_deg','Fc_us','H_dahl_us', ...
    'RMSE_theta_deg','FIT_omega_pct','d_mediana_us'});
writetable(T7.modeloNL, fullfile(R.res, 'F2A_T7_modelo_no_lineal.csv'));

% ---------------------------------------------------------------- comparación sin / con control
rest = T7.pulsos;
Tl = Tt(startsWith(Tt.corrida, {'B_SINPERT_F3', 'B_SINPERT_F4'}), :);
Pr = Tp(Tp.recuperado & ~Tp.interrumpido_por_nuevo_impulso & (Tp.conjunto == "Ensayo_con_perturbacion" | Tp.conjunto == "Ensayo_Perturbacion_10_-10"), :);
rows = {
 'Mantener la posición tras una perturbación de entrada', ...
   sprintf(['No corrige: tras pulsos de ±6–8 µs la barra queda desplazada %.1f–%.1f° en %d de 8 pulsos ' ...
   '(en el mismo sentido que el pulso en %d de 8); solo en %d pulso(s) vuelve a menos de 0,5°, por el par pasivo'], ...
   min(abs(rest.desplazamiento_residual_deg(abs(rest.desplazamiento_residual_deg) >= 0.5))), max(abs(rest.desplazamiento_residual_deg)), ...
   sum(abs(rest.desplazamiento_residual_deg) >= 0.5), sum(rest.residual_mismo_signo_que_u), sum(abs(rest.desplazamiento_residual_deg) < 0.5)), ...
   sprintf('Vuelve a ±0,5° en %.1f–%.1f s (mediana %.1f s) tras empujes de %.0f–%.0f° (C y D, %d eventos)', ...
   min(Pr.t_recuperacion_05deg_s), max(Pr.t_recuperacion_05deg_s), median(Pr.t_recuperacion_05deg_s), ...
   min(abs(Pr.desviacion_pico_deg)), max(abs(Pr.desviacion_pico_deg)), height(Pr)), ...
   'Cualitativa-cuantitativa: el tipo de perturbación difiere (pulso de u frente a empuje externo, mayor en lazo cerrado)';
 'Posición de reposo a lo largo del ensayo', ...
   sprintf('Deriva del reposo de %.2f° (0–10 s) a %.2f° (120–125 s) con u = 0', T7.inventario.theta_reposo_inicial_0_10s_deg, T7.inventario.theta_reposo_final_120_125s_deg), ...
   sprintf('Error medio |e| en los 3 s finales de %.2f–%.2f° en los 8 tramos limpios (REF 0 a ±30°)', min(Tl.e_abs_medio_3s_deg), max(Tl.e_abs_medio_3s_deg)), ...
   'Válida como indicador de regulación (mismas magnitudes θ en °)';
 'Llevar la barra a una referencia', ...
   'Imposible sin realimentación: no hay referencia; cada pulso deja la barra donde la lleve la integración de u', ...
   sprintf('Alcanza REF de −30 a +30° con primera entrada en ±0,5° en %.1f–%.1f s', min(Tl.primera_entrada_banda_s), max(Tl.primera_entrada_banda_s)), ...
   'Válida (capacidad, no prestaciones)';
 'Sensibilidad a la entrada', ...
   sprintf('±8 µs durante 1,5 s desplazan %.1f–%.1f° (pico); |Gx| hasta %.1f °/s', min(abs(rest.desplazamiento_pico_deg(abs(rest.u_us)==8))), ...
   max(abs(rest.desplazamiento_pico_deg(abs(rest.u_us)==8))), max(rest.gx_pico_abs_deg_s)), ...
   sprintf('u corrige sola: el sostén en régimen varía entre %.1f y %+.1f µs según la referencia (par de cables y gravedad)', ...
   min(Tt.u_sosten_5s_us(Tt.u_lo_us == -30 & ~Tt.sat_sostenida)), max(Tt.u_sosten_5s_us(Tt.u_lo_us == -30 & ~Tt.sat_sostenida))), ...
   'Muestra que un desequilibrio de pocos µs mueve la barra hasta 13° en 1,5 s: sin realimentación nada lo compensa'};
T7.comp = cell2table(rows, 'VariableNames', {'aspecto','sin_control_T7_25nov','con_PID_perfil204_30us_03dic','validez_de_la_comparacion'});
writetable(T7.comp, fullfile(R.res, 'F2A_comparacion_sin_vs_con_control.csv'));
end

% =========================================================================
function [thB, wB, dB] = simAbierto(P, uin, th0, w0, thMed, Ts, pre)
% Planta no lineal de R2_simular en lazo abierto. uin incluye 'pre' muestras previas (retardo).
h = 0.002; nS = round(Ts / h); N = numel(uin) - pre;
dg = (-12:0.5:12)'; if P.H > 0, z0g = [-P.H 0 P.H]; else, z0g = 0; end
[DG, ZG] = ndgrid(dg, z0g); d = DG(:); z = ZG(:); M = numel(d);
nL = round(max(P.L - 0.01, 0) / h);                 % mismo convenio que R2_simular (ESC 50 Hz explícito)
uh = repelem(uin(:), nS);                           % u a 50 Hz retenida (cambia solo en los flancos)
th = th0 * ones(M, 1); w = w0 * ones(M, 1); xa = uh(pre*nS - nL) * ones(M, 1);
ea = 0; if P.tau > 0, ea = 1 - exp(-h / P.tau); end
TH = zeros(M, N); W = TH;
for k = 1:N
    TH(:, k) = th; W(:, k) = w;
    for q = 1:nS
        ud = uh(pre*nS + (k-1)*nS + q - nL);
        if P.tau > 0, xa = xa + ea * (ud - xa); else, xa = ud * ones(M, 1); end
        fz = P.K * (xa + d - P.c1 * th - z);
        pegado = (w == 0) & (abs(fz) <= P.K * P.Fs_us);
        s = sign(w); s0 = s == 0; s(s0) = sign(fz(s0));
        wn = w + h * (fz - P.b * w - P.K * P.Fc_us * s);
        cambia = (w ~= 0) & (sign(wn) ~= sign(w)); wn(cambia) = 0; wn(pegado) = 0;
        thn = th + h * (w + wn) / 2;
        if P.H > 0
            dth = thn - th; a = exp(-abs(dth) / P.thr); sg = sign(dth); mv = sg ~= 0;
            z(mv) = sg(mv) * P.H + (z(mv) - sg(mv) * P.H) .* a(mv);
        end
        th = thn; w = wn;
    end
end
rm = sqrt(mean((TH - thMed(:)').^2, 2)); [~, q] = min(rm);
thB = TH(q, :)'; wB = W(q, :)'; dB = d(q);
end

function [fit, rth, dj, c1, wh, r] = oe(seg, K, b, L, tau, Ts, pre, resorte, conK)
% Error de salida en ω, ventanas independientes. Si K es NaN se estima.
nL = round(L / Ts);
if tau == 0
    a = exp(-b * Ts); nb = [0, (1 - a) / b]; db = [1, -a];
else
    Gd = c2d(tf(1, conv([tau 1], [1 b])), Ts, 'zoh'); [nb, db] = tfdata(Gd, 'v');
end
y = []; cols = {}; nseg = numel(seg); N0 = 0;
Ytot = 0; for j = 1:nseg, Ytot = Ytot + numel(seg(j).u) - pre; end
nx = 1 + (tau > 0); o = 1 + resorte;
Phi = zeros(Ytot, o + nseg + nx * nseg);
for j = 1:nseg
    N = numel(seg(j).u) - pre; rr = N0 + (1:N);
    us = seg(j).u(pre + 1 - nL:pre + N - nL);
    Phi(rr, 1) = filter(nb, db, us);
    if resorte, Phi(rr, 2) = filter(nb, db, seg(j).th(pre+1:end)); end
    Phi(rr, o + j) = filter(nb, db, ones(N, 1));
    k = (0:N-1)';
    Phi(rr, o + nseg + (j-1)*nx + 1) = exp(-b * Ts) .^ k;
    if tau > 0, Phi(rr, o + nseg + (j-1)*nx + 2) = exp(-Ts / tau) .^ k; end
    y = [y; seg(j).w(pre+1:end)]; %#ok<AGROW>
    N0 = N0 + N;
end
if isnan(K)
    p = Phi \ y; yh = Phi * p; K = p(1); X = p(2:end);
else
    yK = K * Phi(:, 1); X = Phi(:, 2:end) \ (y - yK); yh = yK + Phi(:, 2:end) * X;
end
r.res = norm(y - yh); r.K = K;
if resorte, c1 = -X(1) / K; else, c1 = 0; end
dj = X(resorte + (1:nseg)) / K;
fit = 100 * (1 - norm(y - yh) / norm(y - mean(y)));
% θ integrando ω̂ por ventana
e2 = []; N0 = 0; wh = cell(nseg, 1);
for j = 1:nseg
    N = numel(seg(j).u) - pre; rr = N0 + (1:N);
    thm = seg(j).th(pre+1:end); thh = thm(1) + [0; cumsum(yh(rr(1:end-1)))] * Ts;
    e2 = [e2; (thm - thh).^2]; wh{j} = [yh(rr), thh]; %#ok<AGROW>
    N0 = N0 + N;
end
rth = sqrt(mean(e2));
if ~conK, wh = []; end
end

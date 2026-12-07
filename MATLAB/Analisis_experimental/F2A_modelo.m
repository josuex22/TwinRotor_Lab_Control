function [Tm, Tv, Tmg, M] = F2A_modelo(SS, S204, Tt, Tt204)
%F2A_MODELO Verificación del modelo empírico identificado con los datos nuevos.
%
%   Modelo de la identificación preliminar (Prueba_03B, dobletes en lazo abierto):
%     G_B(s)  = θ/u = 1,282·e^(-0,09 s) / [s (s + 0,670)]          (nominal de diseño)
%     G_FC(s) = 2,382·e^(-0,08 s) / [(0,145 s + 1) s (s + 1,355)]   (sin la fricción de Coulomb)
%   con u = (PWM1 - PWM2 + 47)/2 µs (acción aplicada respecto del par cero aproximado)
%   y salida ω = Gx corregido (°/s), igual que en la identificación original.
%
%   Método (error de salida en velocidad, ventanas de 10 s desde cada cambio de REF):
%     ω' = -b ω + K [u(t - L) - c1·θ + d_j]  con d_j constante por ventana (par pasivo
%     de los cables y la gravedad, en µs equivalentes), ω0_j inicial libre y,
%     opcionalmente, el "resorte" pasivo c1·θ con θ MEDIDO (modelo S1 de R2:
%     c1 = 0,52–0,65 µs/°). Sin el resorte, la ventana de 10 s de un salto de 10–60°
%     no puede representarse con d constante.
%     Para (b, L) fijos el modelo es lineal en (K, d_j, ω0_j) -> mínimos cuadrados;
%     (b, L) en rejilla. Para validar un modelo fijo solo se estiman d_j y ω0_j.
%   Ajuste: FIT = 100·(1 - ||ω - ω̂|| / ||ω - media||). También RMSE de θ integrando ω̂.
%
%   Conjuntos (solo ventanas SIN perturbación detectada):
%     N30_est : 30 µs (03/12) B_SINPERT F3 y F4          -> estimación
%     N30_val : 30 µs (03/12) ventanas previas a perturbación de B F1/F2, C y D -> validación
%     R45_20  : 20 µs (03/12) REF45, tramos sin saturación sostenida
%     P204_20 : 20 µs (28/11) perfil 204 (A30-204, K1, K2, K3)
%
%   Márgenes lineales del lazo L(s) = C(s)·G(s), C(s) = Kp + Ki/s + Kd·s (la derivada
%   sobre la medida, el FF, la CF y la IC no cambian L(s)); Kp/Ki/Kd = 1,45/0,70/1,00,
%   sobre la familia de 33 modelos del diseño robusto (DP_familia / DP_lineal).
%
%   RESULTADO DE LA REESTIMACIÓN: con datos en lazo cerrado los parámetros no son
%   identificables de forma fiable (L en el borde de la rejilla, K correlado con c1,
%   K muy por debajo del identificado en lazo abierto). Se conservan en la tabla
%   marcados como "no fiable"; NO sustituyen al modelo identificado.

R = F2A_rutas();
Ts = 0.01; Tw = 10;
% ------------------------------------------------------------------ conjuntos
sets = struct('nombre', {}, 'seg', {});
sets(1).nombre = 'N30_est'; sets(1).seg = ventanas(SS, Tt, @(c) ismember(c, {'B_SINPERT_F3','B_SINPERT_F4'}), Tw);
sets(2).nombre = 'N30_val'; sets(2).seg = ventanas(SS, Tt, @(c) ismember(c, {'B_SINPERT_F1','B_SINPERT_F2','C_PERT_F1','D_PERT10_F1'}), Tw);
okR45 = @(c) startsWith(c, 'A_REF45');
sets(3).nombre = 'R45_20'; sets(3).seg = ventanas(SS, Tt(~Tt.sat_sostenida, :), okR45, Tw);
sets(4).nombre = 'P204_20'; sets(4).seg = ventanas(S204, Tt204, @(c) true, Tw);

% ------------------------------------------------------------------ validación de modelos fijos
modelosFijos = {'G_B (identificado)', 1.282, 0.670, 0.09, 0; 'G_FC (identificado, sin Coulomb)', 2.382, 1.355, 0.08, 0.145};
rows = {};
for s = 1:numel(sets)
    for m = 1:size(modelosFijos, 1)
        for res = [false true]
            [fit, rth, dj, c1] = evaluar(sets(s).seg, modelosFijos{m,2}, modelosFijos{m,3}, modelosFijos{m,4}, modelosFijos{m,5}, Ts, res);
            rows(end+1,:) = {sets(s).nombre, modelosFijos{m,1}, res, numel(sets(s).seg), modelosFijos{m,2}, modelosFijos{m,3}, ...
                modelosFijos{m,4}, modelosFijos{m,5}, c1, fit, rth, median(dj), 'K,b,L fijos; libres c1 (si resorte), d_j, ω0_j'}; %#ok<AGROW>
        end
    end
end
% ------------------------------------------------------------------ reestimación tipo B (K, b, L) con resorte
M = struct();
for s = [1 3 4]
    [K, b, L, c1, fit, rth, dj] = estimarB(sets(s).seg, Ts, true);
    M.(sets(s).nombre) = struct('K', K, 'b', b, 'L', L, 'c1', c1);
    rows(end+1,:) = {sets(s).nombre, sprintf('B + resorte reestimado en %s', sets(s).nombre), true, numel(sets(s).seg), K, b, L, 0, c1, fit, rth, median(dj), 'NO FIABLE: estimado en lazo cerrado (K, b, L, c1, d_j, ω0_j)'}; %#ok<AGROW>
end
% validación cruzada: modelo estimado en N30_est aplicado a N30_val (K, b, L fijos)
e = M.N30_est;
[fit, rth, dj, c1] = evaluar(sets(2).seg, e.K, e.b, e.L, 0, Ts, true);
rows(end+1,:) = {'N30_val', 'B + resorte de N30_est (validación cruzada)', true, numel(sets(2).seg), e.K, e.b, e.L, 0, c1, fit, rth, median(dj), 'NO FIABLE (modelo de origen no fiable); K,b,L fijos; libres c1, d_j, ω0_j'};
Tm = cell2table(rows, 'VariableNames', {'conjunto_datos','modelo','con_resorte_c1','n_ventanas','K_deg_s2_por_us','b_1_s','L_s','tau_actuador_s', ...
    'c1_us_por_deg','FIT_omega_pct','RMSE_theta_10s_deg','d_mediana_us','tipo'});
writetable(Tm, fullfile(R.res, 'F2A_modelo_verificacion.csv'));

% ------------------------------------------------------------------ incertidumbre de K por remuestreo de ventanas
rng(1);
rowsV = {};
for s = [1 3 4]
    seg = sets(s).seg; nb = 40; Kb = zeros(nb, 1); bb = Kb;
    e = M.(sets(s).nombre);
    for q = 1:nb
        ii = randi(numel(seg), numel(seg), 1);
        [Kb(q), bb(q)] = estimarK_bfijo(seg(ii), e.L, Ts, true);
    end
    rowsV(end+1,:) = {sets(s).nombre, e.K, prctile_(Kb, 5), prctile_(Kb, 95), e.b, prctile_(bb, 5), prctile_(bb, 95), e.L}; %#ok<AGROW>
end
Tv = cell2table(rowsV, 'VariableNames', {'conjunto_datos','K','K_p05','K_p95','b','b_p05','b_p95','L_s'});
writetable(Tv, fullfile(R.res, 'F2A_modelo_incertidumbre_bootstrap.csv'));

% ------------------------------------------------------------------ márgenes lineales [S]
% Mismo procedimiento y familia de 33 modelos del diseño robusto
% (DISENO_PID_ROBUSTO\scripts\DP_familia.m y DP_lineal.m, sin modificarlos).
% R1 debe reproducir MF 48,96° / MG 8,75 dB (comprobación del procedimiento).
pDP = fullfile(R.raiz, 'DISENO_PID_ROBUSTO', 'scripts');
addpath(pDP); limpiarDP = onCleanup(@() rmpath(pDP));
F = DP_familia();
Cand = [1.45 0.40 1.00; 1.45 0.55 1.00; 1.45 0.70 1.00];
nomC = {'R1 = R2 original (Ki 0,40)'; 'perfil 203 (Ki 0,55)'; 'perfil 204 (Ki 0,70), usado en las pruebas'};
nomM = [F.miembros.nombre];
mB = F.miembros(nomM == "B x1.00 L0.09");
mFC = F.miembros(nomM == "FC x1.00 tau0.145 L0.080");
MF = DP_lineal(Cand, F.miembros);
MBn = DP_lineal(Cand, mB); MFCn = DP_lineal(Cand, mFC);
rows = {};
for c = 1:size(Cand, 1)
    [~, jp] = min(MF.PM(c, :)); [~, jg] = min(MF.GMa(c, :)); [~, js] = max(MF.SR(c, :));
    rows(end+1,:) = {nomC{c}, Cand(c,1), Cand(c,2), Cand(c,3), MBn.PM(c), MBn.GMa(c), MBn.SR(c), ...
        MFCn.PM(c), MFCn.GMa(c), MFCn.SR(c), MF.PMmin(c), char(F.miembros(jp).nombre), MF.GMmin(c), ...
        char(F.miembros(jg).nombre), MF.SRpeor(c), char(F.miembros(js).nombre), MF.todas_estables(c), ...
        MF.PMmin(c) >= 45 && MF.GMmin(c) >= 8}; %#ok<AGROW>
end
Tmg = cell2table(rows, 'VariableNames', {'controlador','Kp','Ki','Kd','MF_B_nominal_deg','MG_B_nominal_dB','polo_dom_B_1_s', ...
    'MF_FC_nominal_deg','MG_FC_nominal_dB','polo_dom_FC_1_s','MF_min_familia_deg','modelo_MF_min','MG_min_familia_dB', ...
    'modelo_MG_min','polo_dom_peor_familia_1_s','modelo_polo_peor','estable_33_modelos','cumple_MF45_MG8_familia'});
writetable(Tmg, fullfile(R.res, 'F2A_margenes_lineales_familia.csv'));
M.sets = sets;
save(fullfile(R.res, 'F2A_modelo.mat'), 'M', 'Tm', 'Tv', 'Tmg');
end

% =========================================================================
function seg = ventanas(SS, Tt, filtro, Tw)
% Ventanas de Tw s desde cada cambio de REF, recortadas antes de la 1.ª perturbación.
seg = struct('u', {}, 'w', {}, 'th', {}, 'id', {});
for k = 1:numel(SS)
    for j = 1:numel(SS(k).corridas)
        cid = sprintf('%s_F%d', SS(k).nombre, j);
        if ~filtro(cid), continue; end
        c = SS(k).corridas(j); d = SS(k).datos;
        cam = c.cambios; cam = cam([true; diff(cam(:,2)) ~= 0], :);
        for q = 1:size(cam, 1)
            tid = sprintf('%s_T%d_REF%+g', cid, q, cam(q,2));
            r = find(strcmp(Tt.tramo, tid));
            if isempty(r), continue; end
            a = find(d.number >= cam(q,1), 1);
            n = round(min(Tw, Tt.duracion_ventana_limpia_s(r)) / 0.01);
            if n < 300 || a < 30, continue; end
            idx = (a - 20):(a + n - 1);                     % 0,2 s previos para el retardo
            ue = (d.pwm1(idx) - d.pwm2(idx) + 47) / 2;      % u aplicada (cuantizada a 1 µs)
            seg(end+1) = struct('u', ue, 'w', d.speed(idx), 'th', d.angle(idx), 'id', tid); %#ok<AGROW>
        end
    end
end
end

function [Phi, y, nseg] = matriz(seg, b, L, tau, Ts, resorte)
% Bases lineales: [respuesta a u (K), (opcional) respuesta a θ medido (-K·c1),
%                  escalones d_j (K·d_j), respuestas libres desde los estados iniciales]
if nargin < 6, resorte = false; end
nL = round(L / Ts); pre = 20;
y = []; nseg = numel(seg);
blocks = {};
[nb, db] = disc(b, tau, Ts);
for j = 1:nseg
    u = seg(j).u; w = seg(j).w;
    N = numel(u) - pre;
    us = u(pre+1-nL : pre+N-nL);
    yk = filter(nb, db, us);
    yt = filter(nb, db, seg(j).th(pre+1:end));
    yd = filter(nb, db, ones(N, 1));
    Y0 = libres(b, tau, Ts, N);
    blocks{j} = {yk, yd, Y0, yt}; %#ok<AGROW>
    y = [y; w(pre+1:end)]; %#ok<AGROW>
end
nx = size(blocks{1}{3}, 2);
Ntot = numel(y); o = 1 + resorte;
Phi = zeros(Ntot, o + nseg + nx*nseg);
r0 = 0;
for j = 1:nseg
    yk = blocks{j}{1}; yd = blocks{j}{2}; Y0 = blocks{j}{3}; N = numel(yk);
    rr = r0 + (1:N);
    Phi(rr, 1) = yk;
    if resorte, Phi(rr, 2) = blocks{j}{4}; end
    Phi(rr, o + j) = yd;
    Phi(rr, o + nseg + (j-1)*nx + (1:nx)) = Y0;
    r0 = r0 + N;
end
end

function [nb, db, nx] = disc(b, tau, Ts)
if tau == 0
    a = exp(-b * Ts); nb = [0, (1 - a) / b]; db = [1, -a]; nx = 1;
else
    Gd = c2d(tf(1, conv([tau 1], [1 b])), Ts, 'zoh'); [nb, db] = tfdata(Gd, 'v'); nx = 2;
end
end

function Y0 = libres(b, tau, Ts, N)
k = (0:N-1)';
if tau == 0
    Y0 = exp(-b * Ts) .^ k;
else
    Y0 = [exp(-b * Ts) .^ k, exp(-Ts / tau) .^ k];
end
end

function [fit, rth, dj, c1] = evaluar(seg, K, b, L, tau, Ts, resorte)
% Modelo con K, b, L (y tau) FIJOS; libres: c1 (si resorte), d_j y ω0_j.
if nargin < 7, resorte = false; end
[Phi, y, nseg] = matriz(seg, b, L, tau, Ts, resorte);
yK = K * Phi(:, 1);
X = Phi(:, 2:end);
p = X \ (y - yK);
yh = yK + X * p;
o = resorte;
if resorte, c1 = -p(1) / K; else, c1 = 0; end
dj = p(o + (1:nseg)) / K;
fit = 100 * (1 - norm(y - yh) / norm(y - mean(y)));
rth = rmseTheta(seg, y, yh, Ts);
end

function [K, b, L, c1, fit, rth, dj] = estimarB(seg, Ts, resorte)
best = Inf;
for L = 0:0.01:0.15
    for b = 0.05:0.05:3
        [Phi, y] = matriz(seg, b, L, 0, Ts, resorte);
        p = Phi \ y; r = norm(y - Phi * p);
        if r < best, best = r; sol = [p(1), b, L]; end
    end
end
K = sol(1); b = sol(2); L = sol(3);
[fit, rth, dj, c1] = evaluar(seg, K, b, L, 0, Ts, resorte);
end

function [K, b] = estimarK_bfijo(seg, L, Ts, resorte)
best = Inf;
for bq = 0.05:0.05:3
    [Phi, y] = matriz(seg, bq, L, 0, Ts, resorte);
    p = Phi \ y; r = norm(y - Phi * p);
    if r < best, best = r; K = p(1); b = bq; end
end
end

function r = rmseTheta(seg, y, yh, Ts)
pre = 20; r0 = 0; e2 = [];
for j = 1:numel(seg)
    N = numel(seg(j).u) - pre; rr = r0 + (1:N);
    th = seg(j).th(pre+1:end);
    thh = th(1) + [0; cumsum(yh(rr(1:end-1)))] * Ts;
    e2 = [e2; (th - thh).^2]; %#ok<AGROW>
    r0 = r0 + N;
end
r = sqrt(mean(e2));
end

function v = prctile_(x, p)
x = sort(x(:)); n = numel(x);
v = interp1((0:n-1)/(n-1)*100, x, p);
end

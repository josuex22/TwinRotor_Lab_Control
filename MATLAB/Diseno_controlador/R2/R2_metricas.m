function T = R2_metricas(S, opciones)
%R2_METRICAS  Métricas por escenario de R2_simular, en el tramo m de referencia (por defecto, el último).
%   Criterios (sin cambios): error estacionario <= 0,5° (media de |e| en los últimos 3 s),
%   asentamiento en ±0,5° <= 15 s (desde el inicio del tramo), oscilación sostenida (máx - mín)/2 en
%   los últimos 5 s <= 0,5° y sin saturación sostenida (>= 2 s seguidos o en los últimos 3 s).
%   Adicionales (últimos 3 s salvo indicación): ángulo medio, desviación estándar, RMSE y error medio
%   con signo (e = θ - ref; positivo = por encima), RMSE del tramo completo, sobreimpulso (° y % del
%   salto), tiempo de subida 10–90 % y amortiguamiento equivalente ζ = -ln(Mp)/sqrt(π² + ln²Mp).
%   Autoridad estática: recorrer de θ_ini a r en el sentido s exige u = -d + c1·θ + z + s·Fs en
%   ambos extremos, con z de Dahl al final del recorrido monótono (z0 -> s·H con θr); debe caber en
%   [u_lo, u_hi]. Si no cabe, el escenario es inalcanzable para cualquier controlador.
arguments
    S struct
    opciones.tramo (1,1) double = NaN
    opciones.banda (1,1) double = 0.5
    opciones.ventana_ss (1,1) double = 3
    opciones.ventana_osc (1,1) double = 5
end
tR = S.Ref.tR; M = numel(tR);
m = opciones.tramo; if isnan(m), m = M; end
t0 = tR(m); if m < M, t1 = tR(m + 1); else, t1 = S.t(end) + S.op.dt; end
v = S.t >= t0 - 1e-9 & S.t < t1 - 1e-9; tv = S.t(v) - t0;
th = double(S.th(:, v)); r = S.Ref.R(:, m); e = th - r; u = double(S.u(:, v)); sat = S.sat(:, v);
N = S.N; dt = S.op.dt;
ss = tv >= tv(end) - opciones.ventana_ss; osc = tv >= tv(end) - opciones.ventana_osc;
ess = mean(abs(e(:, ss)), 2);
amp = (max(th(:, osc), [], 2) - min(th(:, osc), [], 2)) / 2;
fuera = abs(e) > opciones.banda;
ts = nan(N, 1);
for i = 1:N
    k = find(fuera(i, :), 1, 'last');
    if isempty(k), ts(i) = 0; elseif k < numel(tv), ts(i) = tv(k + 1); else, ts(i) = Inf; end
end
th0 = th(:, 1); salto = r - th0; dir = sign(salto); dir(dir == 0) = 1;
sob = max(0, max(dir .* (th - r), [], 2));
Mp = sob ./ max(abs(salto), 0.5);
lnM = log(max(Mp, 1e-6)); zeta = -lnM ./ sqrt(pi^2 + lnM.^2); zeta(Mp < 1e-3) = 1;
tsub = nan(N, 1);
for i = 1:N
    if abs(salto(i)) < 0.5, continue, end
    p = dir(i) * (th(i, :) - th0(i)) / abs(salto(i));
    a = find(p >= 0.1, 1); b = find(p >= 0.9, 1);
    if ~isempty(a) && ~isempty(b), tsub(i) = tv(b) - tv(a); end
end
fsat = mean(sat, 2); maxc = zeros(N, 1);
for i = 1:N
    dd = diff([0 sat(i, :) 0]); a = find(dd == 1); b = find(dd == -1);
    if ~isempty(a), maxc(i) = max(b - a) * dt; end
end
satfin = any(sat(:, ss), 2); sat_sost = maxc >= 2 | satfin;
% autoridad estática (cota conservadora)
P = S.Pl; dfin = P.d0_us + P.dstep_us .* (P.tdstep < S.t(end));
ulo = S.op.act.u_lo; uhi = S.op.act.u_hi;
% histéresis de Dahl al final de un recorrido monótono |r - θ_ini| desde z0
z0 = double(S.z(:, find(v, 1))); ex = exp(-abs(r - th0) ./ max(P.thr, 1e-6));
zfin = dir .* P.H .* (1 - ex) + z0 .* ex;
uRec = [-dfin + P.c1 .* th0 + z0 + dir .* P.Fs_us, -dfin + P.c1 .* r + zfin + dir .* P.Fs_us];
alcanzable = all(uRec >= ulo & uRec <= uhi, 2);
margen = min(min(uRec - ulo, uhi - uRec), [], 2);
cumple = ess <= 0.5 & ts <= 15 & amp <= 0.5 & ~sat_sost;
T = table(ess, ts, sob, Mp * 100, zeta, tsub, amp, fsat, maxc, sat_sost, cumple, alcanzable, margen, ...
    'VariableNames', {'ess_deg', 'ts_s', 'sobre_deg', 'sobre_pct', 'zeta_eq', 'tsub_s', 'osc_amp_deg', 'frac_sat', ...
    'sat_max_s', 'sat_sostenida', 'cumple', 'alcanzable', 'margen_autoridad_us'});
T.theta_media = mean(th(:, ss), 2); T.theta_std = std(th(:, ss), 0, 2);
T.rmse_ss = sqrt(mean(e(:, ss).^2, 2)); T.e_media = mean(e(:, ss), 2);
T.rmse_tramo = sqrt(mean(e.^2, 2)); T.u_media_fin = mean(u(:, ss), 2);
T.ref = r; T.theta_ini = th0;
end

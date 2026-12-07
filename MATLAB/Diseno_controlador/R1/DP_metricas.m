function T = DP_metricas(S, opciones)
%DP_METRICAS  Métricas por escenario de una simulación DP_simular (tramo final de referencia).
%   Criterios de aceptación: error estacionario <= 0,5°, asentamiento <= 15 s, amplitud de
%   oscilación sostenida <= 0,5°, sin saturación sostenida (>= 2 s continuos o en los últimos 3 s).
%   Si hay varias referencias, se evalúa el tramo [tR(m), tR(m+1)) indicado en 'tramo' (por defecto, el último).
%   Autoridad estática (sin dinámica): para mantener la referencia hace falta u = -d; para despegar
%   desde la adherencia hacia theta menor, u < -d - Fs; hacia theta mayor, u > -d + Fs.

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
ss = tv >= tv(end) - opciones.ventana_ss;
osc = tv >= tv(end) - opciones.ventana_osc;
ess = mean(abs(e(:, ss)), 2);
amp = (max(th(:, osc), [], 2) - min(th(:, osc), [], 2)) / 2;
fuera = abs(e) > opciones.banda;
ts = nan(N, 1);
for i = 1:N
    k = find(fuera(i, :), 1, 'last');
    if isempty(k), ts(i) = 0; elseif k < numel(tv), ts(i) = tv(k + 1); else, ts(i) = Inf; end
end
% sobreimpulso en el sentido del movimiento
th0 = th(:, 1); dir = sign(r - th0); dir(dir == 0) = 1;
sob = max(0, max(dir .* (th - r), [], 2));
% saturación
fsat = mean(sat, 2);
maxc = zeros(N, 1);
for i = 1:N
    d = diff([0 sat(i, :) 0]); a = find(d == 1); b = find(d == -1);
    if ~isempty(a), maxc(i) = max(b - a) * dt; end
end
satfin = any(sat(:, ss), 2);
sat_sost = maxc >= 2 | satfin;
% autoridad estática
dfin = S.Pl.d0_us + S.Pl.dstep_us .* (S.Pl.tdstep < S.t(end));
ulo = S.op.act.u_lo; uhi = S.op.act.u_hi;
mantener = -dfin >= ulo & -dfin <= uhi;
despega_baja = (-dfin - S.Pl.Fs_us) > ulo;  % margen estrictamente positivo
despega_sube = (-dfin + S.Pl.Fs_us) < uhi;
necesita = sign(r - th0);
alcanzable = mantener & ((necesita < 0 & despega_baja) | (necesita > 0 & despega_sube) | necesita == 0);
margen = nan(N, 1);
margen(necesita < 0) = (-dfin(necesita < 0) - S.Pl.Fs_us(necesita < 0)) - ulo;
margen(necesita > 0) = uhi - (-dfin(necesita > 0) + S.Pl.Fs_us(necesita > 0));
cumple = ess <= 0.5 & ts <= 15 & amp <= 0.5 & ~sat_sost;
T = table(ess, ts, sob, amp, fsat, maxc, sat_sost, cumple, alcanzable, margen, ...
    'VariableNames', {'ess_deg', 'ts_s', 'sobre_deg', 'osc_amp_deg', 'frac_sat', 'sat_max_s', 'sat_sostenida', ...
    'cumple', 'alcanzable', 'margen_autoridad_us'});
T.u_media_fin = mean(u(:, ss), 2);
end

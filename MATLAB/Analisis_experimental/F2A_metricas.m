function [Tt, Tp, TR] = F2A_metricas(SS, sufijo)
%F2A_METRICAS Indicadores por tramo y por perturbación (todo [C], calculado de la trama a 100 Hz).
%
%   Tramo = intervalo entre dos cambios de referencia dentro de un CONTROL (F2).
%   Se eliminan las REF repetidas sin cambio de valor.
%
%   CRITERIOS (los del proyecto desde R1, sección 0.3 de LEEME_INFORME.md):
%     e_f = REF_final - θ.  Banda de tolerancia ±0,5°.
%     1) error estacionario: media de |e_f| en los 3 s finales de la ventana limpia ≤ 0,5°
%     2) asentamiento: último instante fuera de ±0,5° medido desde el cambio de REF ≤ 15 s
%     3) oscilación: semiamplitud (máx - mín)/2 de θ en los 5 s finales ≤ 0,5°
%     4) sin saturación sostenida: ninguna racha ≥ 2 s ni > 50 % de los 3 s finales saturados
%   Ventana limpia: desde el cambio de REF hasta 0,5 s antes de la primera perturbación
%   detectada (o hasta el fin del tramo). Las métricas de seguimiento usan solo esa ventana.
%
%   DETECCIÓN DE PERTURBACIONES (a referencia constante, rampa terminada):
%     - se "arma" tras 1,0 s seguido con |e_f| < 0,5°;
%     - evento si |e_f| > 1,5°; inicio = última muestra previa con |e_f| ≤ 0,5°;
%     - recuperación = primera muestra tras el pico con |e_f| ≤ 0,5° que se mantiene 2 s
%       (o hasta el fin del tramo, si quedan menos de 2 s y no vuelve a salir);
%     - si, tras volver a ±2°, aparece otro impulso (|e_f| > 1,5°, |Gx| ≥ 15 °/s
%       alejándose de la REF y |Gx| que crece ≥ 10 °/s en 0,2 s, es decir, una
%       aceleración que no es la sobreoscilación natural), el evento se cierra como
%       "interrumpido" y empieza uno nuevo.
%   El mecanismo físico de la perturbación NO está registrado en los datos.
%
%   Indicadores complementarios (no cambian la evaluación):
%     asentamiento_05deg_ventana19p5s_s: el mismo criterio, con la ventana recortada a 19,5 s
%       (NaN si la ventana limpia dura menos), para comparar tramos de distinta duración
%       (los tramos de la campaña de 20 µs duran 15–30 s; los nuevos, hasta 42 s);
%     asentamiento_95pct_en_banda_s: primer instante desde el que ≥ 95 % de las muestras
%       restantes están en ±0,5°.
%   Tiempo de subida: 10–90 % del salto θ0 → REF_final (solo si |salto| ≥ 2°).
%   Sobreimpulso: máxima excursión más allá de REF_final en el sentido del salto.

if nargin < 2, sufijo = ''; end
R = F2A_rutas();
Ts = 0.01;
rowsT = {}; rowsP = {};
TR = struct([]);
for k = 1:numel(SS)
    s = SS(k);
    for j = 1:numel(s.corridas)
        c = s.corridas(j);
        d = s.datos(c.i0:c.i1, :);
        num = d.number; th = d.angle; gx = d.speed; rI = d.ramp; u = d.output; I = d.integral;
        ulo = median(d.output - d.margin_neg_us); uhi = median(d.output + d.margin_pos_us);
        cid = sprintf('%s_F%d', s.nombre, j);
        cam = c.cambios;
        keep = [true; diff(cam(:,2)) ~= 0];
        cam = cam(keep, :);
        nT = size(cam, 1);
        for q = 1:nT
            a = find(num >= cam(q,1), 1);
            if q < nT, b = find(num >= cam(q+1,1), 1) - 1; else, b = numel(num); end
            rf = cam(q,2);
            idx = (a:b)';
            e = rf - th(idx);
            t = (0:numel(idx)-1)' * Ts;
            % ---------- perturbaciones
            ev = detectar(e, rI(idx), rf, gx(idx));
            tid = sprintf('%s_T%d_REF%+g', cid, q, rf);
            for m = 1:size(ev, 1)
                i0 = ev(m,1); ip = ev(m,2); ir = ev(m,3); iend = ev(m,4);
                seg = i0:iend;
                sgn = sign(-e(ip));      % signo de la desviación de θ respecto de REF
                Ib = I(idx(max(1, i0-50):i0)); Ib = mean(Ib);
                if ~isnan(ir), Ia = mean(I(idx(ir:min(numel(idx), ir+100)))); else, Ia = NaN; end
                i2 = find(abs(e(ip:iend)) <= 2, 1); if isempty(i2), t2 = NaN; else, t2 = (ip + i2 - 1 - i0) * Ts; end
                % sobreoscilación de retorno (lado opuesto) tras el pico
                ret = max(0, max(sgn * e(ip:iend)));   % e del lado contrario (θ pasa la REF al otro lado)
                rowsP(end+1,:) = {s.conjunto, cid, tid, rf, m, t(i0), ...
                    sgn * max(abs(e(seg))), (ip - i0) * Ts, max(abs(gx(idx(seg)))), ...
                    min(u(idx(seg))), max(u(idx(seg))), sum(d.saturated(idx(seg))) * Ts, ...
                    maxRacha(d.saturated(idx(seg))) * Ts, ...
                    t2, (ir - i0) * Ts, ret, sum(abs(e(seg))) * Ts, Ib, Ia, Ia - Ib, ...
                    max(d.pwm2(idx(seg))), min(d.pwm1(idx(seg))), max(d.pwm1(idx(seg))), min(d.pwm2(idx(seg))), ...
                    ~isnan(ir), logical(ev(m,5))}; %#ok<AGROW>
            end
            if isempty(ev), wEnd = numel(idx); else, wEnd = max(1, ev(1,1) - 50); end
            w = (1:wEnd)';
            ew = e(w); thw = th(idx(w)); uw = u(idx(w)); tw = t(w);
            th0 = th(a); salto = rf - th0;
            % primera entrada y asentamiento
            fuera = abs(ew) > 0.5;
            pe = find(~fuera, 1); if isempty(pe), tpe = NaN; else, tpe = tw(pe); end
            lu = find(fuera, 1, 'last');
            if isempty(lu), ts = 0; elseif lu == numel(ew), ts = Inf; else, ts = tw(lu) + Ts; end
            % asentamiento con la ventana recortada a 19,5 s (comparación justa entre tramos de distinta duración)
            n25 = min(numel(ew), round(19.5 / Ts)); lu25 = find(fuera(1:n25), 1, 'last');
            if isempty(lu25), ts25 = 0; elseif lu25 == n25, ts25 = Inf; else, ts25 = tw(lu25) + Ts; end
            if numel(ew) < round(19.5 / Ts), ts25 = NaN; end
            % subida 10-90 %
            tr = NaN; v1090 = NaN;
            if abs(salto) >= 2
                fr = (thw - th0) / salto;
                i10 = find(fr >= 0.1, 1); i90 = find(fr >= 0.9, 1);
                if ~isempty(i10) && ~isempty(i90), tr = tw(i90) - tw(i10); v1090 = 0.8 * salto / tr; end
            end
            % sobreimpulso
            if abs(salto) >= 0.5
                os = max(0, max(-sign(salto) * ew)); osp = 100 * os / abs(salto);
            else
                os = NaN; osp = NaN;
            end
            dur = tw(end) + Ts;
            f3 = tw >= dur - 3; f5 = tw >= dur - 5; f10 = tw >= dur - 10;
            e3 = mean(abs(ew(f3))); e5 = mean(ew(f5)); rmse10 = sqrt(mean(ew(f10).^2));
            osc5 = (max(thw(f5)) - min(thw(f5))) / 2;
            pdr = polyfit(tw(f10), thw(f10), 1);
            sat = d.saturated(idx(w));
            satTot = sum(sat) * Ts; satMax = maxRacha(sat) * Ts; sat3 = mean(sat(f3));
            satSost = satMax >= 2 || sat3 > 0.5;
            us = mean(uw(f5));
            if isempty(pe), pctBanda = 0; else, pctBanda = 100 * mean(~fuera(pe:end)); end
            pct10 = 100 * mean(~fuera(f10));
            % asentamiento complementario: desde t, ≥ 95 % de las muestras en banda hasta el final
            inb = ~fuera; fr95 = flipud(cumsum(flipud(inb))) ./ flipud((1:numel(inb))');
            i95 = find(inb & fr95 >= 0.95, 1); if isempty(i95), ts95 = Inf; else, ts95 = tw(i95); end
            % frecuencia dominante y RMS de θ en 0,6–1,6 Hz (últimos 10 s, FFT sin toolbox)
            [fdom, rmsB] = espectro(thw(f10), Ts);
            I0 = I(a); I1 = mean(I(idx(w(f5))));
            ok1 = e3 <= 0.5; ok2 = ts <= 15; ok3 = osc5 <= 0.5; ok4 = ~satSost;
            ventanaOK = dur >= 15;
            rowsT(end+1,:) = {s.conjunto, cid, tid, s.fw, ulo, uhi, rf, th0, salto, dur, size(ev,1), ...
                tr, v1090, tpe, ts, ts25, ts95, os, osp, e3, e5, rmse10, osc5, pdr(1), pctBanda, pct10, fdom, rmsB, ...
                satTot, satMax, sat3, satSost, min(uw), max(uw), us, us - ulo, uhi - us, ...
                min(d.pwm1(idx)), max(d.pwm1(idx)), min(d.pwm2(idx)), max(d.pwm2(idx)), ...
                sum(d.pwm2(idx) > 1158) * Ts, sum(d.pwm2(idx) >= 1178) * Ts, ...
                I0, I1, 100 * mean(d.ic(idx(w))), 100 * mean(d.antiwindup(idx(w))), 100 * mean(d.cf(idx(w))), ...
                ventanaOK, ok1, ok2, ok3, ok4, ventanaOK && ok1 && ok2 && ok3 && ok4}; %#ok<AGROW>
        end
        r = struct('corrida', cid, 'conjunto', s.conjunto, 'datos', d, 'cambios', cam, 'ulo', ulo, 'uhi', uhi);
        TR = [TR, r]; %#ok<AGROW>
    end
end
Tt = cell2table(rowsT, 'VariableNames', {'conjunto','corrida','tramo','firmware','u_lo_us','u_hi_us', ...
    'ref_final_deg','theta0_deg','salto_deg','duracion_ventana_limpia_s','n_perturbaciones', ...
    't_subida_10_90_s','velocidad_10_90_deg_s','primera_entrada_banda_s','asentamiento_05deg_s', ...
    'asentamiento_05deg_ventana19p5s_s','asentamiento_95pct_en_banda_s', ...
    'sobreimpulso_deg','sobreimpulso_pct','e_abs_medio_3s_deg','e_medio_5s_deg','rmse_10s_deg', ...
    'oscilacion_semiamp_5s_deg','deriva_10s_deg_s','pct_en_banda_tras_1a_entrada','pct_en_banda_10s_finales', ...
    'frec_dominante_10s_hz','rms_theta_0p6_1p6Hz_10s_deg', ...
    'sat_total_s','sat_racha_max_s','sat_frac_3s_finales','sat_sostenida', ...
    'u_min_us','u_max_us','u_sosten_5s_us','margen_neg_sosten_us','margen_pos_sosten_us', ...
    'pwm1_min_us','pwm1_max_us','pwm2_min_us','pwm2_max_us','t_pwm2_sobre_1158_s','t_pwm2_en_1178_s', ...
    'I_inicio_us','I_final_5s_us','IC_pct','AW_pct','CF_pct', ...
    'ventana_suficiente_15s','cumple_error','cumple_asentamiento','cumple_oscilacion','cumple_saturacion','cumple_4_criterios'});
if isempty(rowsP), rowsP = cell(0, 26); end
Tp = cell2table(rowsP, 'VariableNames', {'conjunto','corrida','tramo','ref_final_deg','n_evento','t_inicio_en_tramo_s', ...
    'desviacion_pico_deg','t_al_pico_s','gx_pico_abs_deg_s','u_min_us','u_max_us','sat_total_s','sat_racha_max_s', ...
    't_retorno_2deg_s','t_recuperacion_05deg_s','sobreoscilacion_retorno_deg','IAE_deg_s', ...
    'I_antes_us','I_despues_us','delta_I_us','pwm2_max_us','pwm1_min_us','pwm1_max_us','pwm2_min_us','recuperado', ...
    'interrumpido_por_nuevo_impulso'});
writetable(Tt, fullfile(R.res, ['F2A_indicadores_tramos' sufijo '.csv']));
if ~isempty(Tp), writetable(Tp, fullfile(R.res, ['F2A_perturbaciones' sufijo '.csv'])); end
end

% -------------------------------------------------------------------------
function ev = detectar(e, rI, rf, gx) %#ok<INUSD>
% Devuelve [inicio, pico, recuperacion(NaN si no), fin, interrumpido] en índices locales.
n = numel(e); Ts = 0.01;
rampaFin = abs(rI - rf) < 1e-3;
armado = false; cnt = 0; k = 1; ev = zeros(0, 5);
while k <= n
    if ~armado
        if rampaFin(k) && abs(e(k)) < 0.5, cnt = cnt + 1; else, cnt = 0; end
        if cnt >= round(1.0 / Ts), armado = true; end
        k = k + 1;
        continue
    end
    if abs(e(k)) > 1.5
        i0 = find(abs(e(1:k)) <= 0.5, 1, 'last');
        if isempty(i0), i0 = 1; end
        % recuperación: primera muestra con |e|<=0.5 sostenida 2 s, tras el pico.
        % Si, tras haber vuelto a ±2°, aparece un nuevo impulso (|e|>1,5° con
        % |Gx| >= 15 °/s), el evento se cierra como "interrumpido" y se abre otro.
        while true
            ir = NaN; kk = k; ip = k; volvio2 = false; iret = NaN; nuevo = false;
            while kk <= n
                if ~volvio2 && abs(e(kk)) > abs(e(ip)), ip = kk; end
                if ~volvio2 && kk > ip && abs(e(kk)) <= 2, volvio2 = true; iret = kk; end
                if volvio2 && abs(e(kk)) > 1.5 && abs(gx(kk)) >= 15 && e(kk) * gx(kk) < 0 && ...
                        abs(gx(kk)) - min(abs(gx(max(1, kk-20):kk))) >= 10
                    [~, im] = min(abs(e(iret:kk))); i0n = iret + im - 1;
                    nuevo = true; break
                end
                if abs(e(kk)) <= 0.5
                    fin = min(n, kk + round(2 / Ts));
                    if all(abs(e(kk:fin)) <= 0.5)
                        ir = kk; break
                    end
                end
                kk = kk + 1;
            end
            if nuevo
                ev(end+1, :) = [i0, ip, NaN, i0n - 1, 1]; %#ok<AGROW>
                i0 = i0n; k = kk;
                continue
            end
            if isnan(ir), iend = n; else, iend = min(n, ir + round(2 / Ts)); end
            ev(end+1, :) = [i0, ip, ir, iend, 0]; %#ok<AGROW>
            break
        end
        armado = ~isnan(ir); cnt = 0;
        k = iend + 1;
    else
        k = k + 1;
    end
end
end

function [fdom, rmsB] = espectro(x, Ts)
% Frecuencia dominante (0,2–3 Hz) y RMS en 0,6–1,6 Hz de x sin tendencia lineal.
x = x(:); n = numel(x);
if n < 200, fdom = NaN; rmsB = NaN; return; end
tt = (0:n-1)' * Ts; p = polyfit(tt, x, 1); x = x - polyval(p, tt);
X = fft(x); f = (0:n-1)' / (n * Ts);
m = f >= 0.2 & f <= 3 & f < 1/(2*Ts);
[~, im] = max(abs(X(m))); fm = f(m); fdom = fm(im);
mb = (f >= 0.6 & f <= 1.6) | (f >= 1/Ts - 1.6 & f <= 1/Ts - 0.6);
Xb = zeros(size(X)); Xb(mb) = X(mb); xb = real(ifft(Xb));
rmsB = sqrt(mean(xb.^2));
end

function m = maxRacha(x)
x = logical(x(:)); m = 0;
if ~any(x), return; end
dx = diff([0; x; 0]);
m = max(find(dx == -1) - find(dx == 1));
end

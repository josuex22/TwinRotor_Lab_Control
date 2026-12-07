function [Tses, Tcor, SS] = F2A_inventario()
%F2A_INVENTARIO Inventario y calidad de los 4 conjuntos experimentales (03/12/2026).
%   Escribe resultados\F2A_inventario_sesiones.csv y F2A_inventario_corridas.csv.
%   Todo es [C]: leído de los registros originales, sin modificarlos.
R = F2A_rutas();
SS = struct([]);
for k = 1:size(R.conjuntos, 1)
    s = F2A_cargar_sesion(fullfile(R.extraidos, R.conjuntos{k,1}), R.conjuntos{k,2});
    for q = 1:numel(s)
        s(q).conjunto = string(R.conjuntos{k,1});
        if numel(s) > 1, s(q).nombre = sprintf('%s_P%d', s(q).nombre, q); end
    end
    SS = [SS, s]; %#ok<AGROW>
end

% ---- sesiones
rows = {};
for k = 1:numel(SS)
    d = SS(k).datos;
    dt = d.dt_us(2:end);
    rows(end+1,:) = {SS(k).conjunto, SS(k).nombre, string(SS(k).sesion), SS(k).fw, height(d), ...
        (d.time_us(end) - d.time_us(1))/1e6, mean(dt)/1e3, std(dt)/1e3, max(dt)/1e3, sum(dt > 15000), ...
        max(d.lost_total), sum(any(ismissing(d(:, {'angle','speed','output','pwm1','pwm2'})), 2)), ...
        numel(SS(k).corridas), strjoin(unique(d.state, 'stable'), '; ')}; %#ok<AGROW>
end
Tses = cell2table(rows, 'VariableNames', {'conjunto','etiqueta','sesion','firmware','muestras', ...
    'duracion_s','dt_medio_ms','dt_std_ms','dt_max_ms','huecos_dt_mayor_15ms','tramas_perdidas', ...
    'filas_con_NaN','corridas_F2','estados'});
writetable(Tses, fullfile(R.res, 'F2A_inventario_sesiones.csv'));

% ---- corridas F2
rows = {};
for k = 1:numel(SS)
    for j = 1:numel(SS(k).corridas)
        c = SS(k).corridas(j);
        d = SS(k).datos(c.i0:c.i1, :);
        refs = c.cambios(:,2)';
        refs = refs([true, diff(refs) ~= 0]);
        rows(end+1,:) = {SS(k).conjunto, SS(k).nombre, sprintf('%s_F%d', SS(k).nombre, j), SS(k).fw, ...
            c.f2, (c.i1 - c.i0 + 1)/100, d.angle(1), strjoin(string(refs), ' -> '), ...
            c.gan, c.rampa, c.info, c.pwm, c.r2, ...
            median(d.output - d.margin_neg_us), median(d.output + d.margin_pos_us), min(d.output), max(d.output), ...
            min(d.pwm1), max(d.pwm1), min(d.pwm2), max(d.pwm2), ...
            sum(d.saturated)/100, min(d.angle), max(d.angle), c.fin}; %#ok<AGROW>
    end
end
Tcor = cell2table(rows, 'VariableNames', {'conjunto','etiqueta','corrida','firmware','comando_F2', ...
    'duracion_control_s','theta_inicial_deg','secuencia_ref_deg','ganancias_confirmadas','rampa_confirmada', ...
    'config_actuador_confirmada','pwm_max_confirmado','r2_confirmado', ...
    'u_lo_trama_us','u_hi_trama_us','u_min_us','u_max_us','pwm1_min_us','pwm1_max_us','pwm2_min_us','pwm2_max_us', ...
    'saturacion_total_s','theta_min_deg','theta_max_deg','fin'});
writetable(Tcor, fullfile(R.res, 'F2A_inventario_corridas.csv'));
end

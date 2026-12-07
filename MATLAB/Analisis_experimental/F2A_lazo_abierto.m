function [Tla, LA, Treposo] = F2A_lazo_abierto(SS)
%F2A_LAZO_ABIERTO Evidencia experimental del sistema SIN realimentación [C].
%   No existe en los datos del 03/12 ninguna corrida con los motores en marcha y el PID
%   desactivado (todas las F2 tienen GAN 1,45/0,70/1,00). Como comparación "sin control"
%   se usan los registros originales de la Prueba 03A (26/11/2026, firmware P03A 1.1):
%   tras 30 s de CONTROL (PID provisional 1,75/0,25/1,75), el firmware CONGELA los PWM
%   durante 20 s: es lazo abierto con actuación constante (u fija).
%   Ángulo: ang_rel_deg del registro (convención de P03A).
%   Además: ángulo de reposo con los motores parados al inicio de cada sesión del 03/12
%   (mensaje "CALIBRACION ACEPTADA ... theta_h en reposo"), que muestra que no hay una
%   posición de equilibrio natural fija.
R = F2A_rutas();
base = fullfile(R.raiz, 'Prueba_03A_Punto_Operacion', 'datos');
reps = dir(fullfile(base, '20261126_*_rep*'));
rows = {}; LA = struct([]);
for k = 1:numel(reps)
    D = readtable(fullfile(base, reps(k).name, 'datos.csv'));
    ic = find(strcmp(D.modo_txt, 'CONTROL')); ig = find(strcmp(D.modo_txt, 'CONGELADO'));
    th = D.ang_rel_deg;
    c10 = ic(end-999:end);
    pw1 = D.pwm1_env_us(ig); pw2 = D.pwm2_env_us(ig);
    tg = (0:numel(ig)-1)' * 0.01;
    pf = polyfit(tg, th(ig), 1);
    rows(end+1,:) = {reps(k).name, mean(th(c10)), (max(th(c10)) - min(th(c10)))/2, mean(D.u_us(ig)), ...
        mode(pw1), mode(pw2), numel(unique(pw1)) == 1 && numel(unique(pw2)) == 1, ...
        th(ig(1)), th(ig(end)), th(ig(end)) - th(ig(1)), max(abs(th(ig) - th(ig(1)))), pf(1), ...
        100 * mean(abs(th(ig) - th(ig(1))) <= 0.5)}; %#ok<AGROW>
    LA = [LA, struct('rep', reps(k).name, 't', ((ic(1):ig(end))' - ig(1)) * 0.01, 'th', th(ic(1):ig(end)), ...
        'u', D.u_us(ic(1):ig(end)), 'pwm1', D.pwm1_env_us(ic(1):ig(end)), 'pwm2', D.pwm2_env_us(ic(1):ig(end)))]; %#ok<AGROW>
end
Tla = cell2table(rows, 'VariableNames', {'repeticion','theta_medio_control_10s_deg','semiamp_control_10s_deg', ...
    'u_congelada_us','pwm1_congelado_us','pwm2_congelado_us','pwm_constantes','theta_inicio_congelado_deg', ...
    'theta_fin_congelado_deg','desplazamiento_20s_deg','desviacion_max_20s_deg','deriva_deg_s','pct_tiempo_en_05deg_del_inicio'});
writetable(Tla, fullfile(R.res, 'F2A_lazo_abierto_P03A_congelado.csv'));

% ángulo de reposo sin motores al calibrar (sesiones del 03/12)
rows = {};
for k = 1:numel(SS)
    ev = SS(k).ev; m = ev.detail(ev.event == "rx" & startsWith(ev.detail, "CALIBRACION ACEPTADA"));
    for q = 1:numel(m)
        rows(end+1,:) = {SS(k).nombre, string(SS(k).sesion), str2double(regexp(m(q), 'reposo (-?[\d.]+)', 'tokens', 'once'))}; %#ok<AGROW>
    end
end
Treposo = cell2table(rows, 'VariableNames', {'sesion_etiqueta','sesion','theta_reposo_motores_parados_deg'});
writetable(Treposo, fullfile(R.res, 'F2A_reposo_sin_motores_03dic.csv'));
end

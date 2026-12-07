function Rs = R2_resumen(T, nombre)
%R2_RESUMEN  Indicadores agregados de una tabla de R2_banco, por grupo de plantas.
%   Éxito sobre escenarios alcanzables (autoridad estática). Ángulo medio, desviación estándar, RMSE y
%   error medio con signo en los últimos 3 s (e = θ - ref).
arguments
    T table
    nombre (1,1) string = ""
end
grupos = ["identificada", "optimista", "estres", "todas"];
filas = cell(numel(grupos), 1);
for i = 1:numel(grupos)
    g = grupos(i);
    if g == "todas", v = true(height(T), 1); else, v = T.grupo == g; end
    a = v & T.alcanzable; x = T(a, :);
    tsf = x.ts_s; tsf(~isfinite(tsf)) = 60;
    filas{i} = table(nombre, g, nnz(v), nnz(a), 100 * mean(x.cumple), median(tsf), prctile(tsf, 90), ...
        prctile(x.ess_deg, 90), median(x.sobre_deg), prctile(x.sobre_deg, 90), median(x.zeta_eq), ...
        prctile(x.osc_amp_deg, 90), max(x.osc_amp_deg), 100 * mean(x.osc_amp_deg > 0.5), nnz(x.sat_sostenida), ...
        100 * mean(x.frac_sat), mean(x.e_media), mean(abs(x.e_media)), median(x.theta_std), median(x.rmse_ss), ...
        median(x.rmse_tramo), 100 * mean(x.ts_s <= 15), 100 * mean(x.ess_deg <= 0.5), ...
        'VariableNames', {'controlador', 'grupo', 'n', 'n_alcanzables', 'exito_pct', 'ts_mediana', 'ts_p90', ...
        'ess_p90', 'sobre_mediana', 'sobre_p90', 'zeta_mediana', 'osc_p90', 'osc_max', 'osc_mayor05_pct', 'n_sat_sost', ...
        'sat_pct', 'e_media_signo', 'e_media_abs', 'theta_std_mediana', 'rmse_ss_mediana', 'rmse_tramo_mediana', ...
        'ts15_pct', 'ess05_pct'});
end
Rs = vertcat(filas{:});
end

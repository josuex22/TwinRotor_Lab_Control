function DP_tabla_informe()
%DP_TABLA_INFORME  Tabla comparativa de los 5 mejores candidatos y el provisional (desde DP_final.mat).
raiz = fileparts(fileparts(mfilename('fullpath'))); dirR = fullfile(raiz, 'resultados');
L = load(fullfile(dirR, 'DP_final.mat'), 'R'); R = L.R;
T5 = R.tabla(R.tabla.rampa_dps == 5, :);
filas = {};
for i = 1:height(T5)
    id = T5.id(i);
    pr = R.por_ref(R.por_ref.id == id, :);
    pf = R.perturbacion(R.perturbacion.id == id & R.perturbacion.grupo == "Fs=Fc", :);
    p5 = pf(abs(pf.escalon_us) == 5, :); p10 = pf(abs(pf.escalon_us) == 10, :);
    cq = R.cambios(R.cambios.id == id & R.cambios.tramo >= 2 & R.cambios.grupo ~= "Fs=6 (estrés)", :);
    D = R.detalle(R.detalle.id == id & R.detalle.alcanzable & R.detalle.grupo ~= "Fs=6 (estrés)" & abs(R.detalle.d_us) <= 5, :);
    tr = T5.ts_med(i);
    filas{end + 1} = table(id, T5.Kp(i), T5.Ki(i), T5.Kd(i), T5.PM_min(i), T5.GM_min_dB(i), T5.polo_dom_peor(i), ...
        T5.exito(i), tr, T5.ts_p90(i), T5.ess_p90(i), median(D.sobre_deg), prctile(D.sobre_deg, 90), T5.frac_sat(i), T5.sat_sost(i), ...
        pr.mean_cumple(pr.ref == -4), pr.mean_cumple(pr.ref == 0), pr.mean_cumple(pr.ref == 4), ...
        max(p5.desv_max), mean(p5.t_recup), max(p10.desv_max), mean(p10.t_recup), mean(cq.cumple), ...
        T5.estres_exito(i), T5.estres_osc_p90(i), ...
        'VariableNames', {'id', 'Kp', 'Ki', 'Kd', 'PM_min', 'GM_min_dB', 'polo_dom_peor', 'exito', 'ts_med', 'ts_p90', 'ess_p90', ...
        'sobre_med_d5', 'sobre_p90_d5', 'frac_sat', 'sat_sost', 'exito_ref_m4', 'exito_ref_0', 'exito_ref_p4', ...
        'pert5_desv_max', 'pert5_t_recup', 'pert10_desv_max', 'pert10_t_recup', 'cambios_exito', 'estres_exito', 'estres_osc_p90'}); %#ok<AGROW>
end
Tt = vertcat(filas{:});
disp(Tt);
writetable(Tt, fullfile(dirR, 'DP_tabla_comparativa.csv'));
end

function DP_diagnostico(ids)
%DP_DIAGNOSTICO  Desglose del cribado no lineal por grupo, perturbación y referencia (solo lectura).
raiz = fileparts(fileparts(mfilename('fullpath')));
L = load(fullfile(raiz, 'resultados', 'DP_no_lineal.mat'), 'R');
Rn = L.R;
for id = ids
    k = find(cellfun(@(T) true, Rn.detalle) & true, 1); %#ok<NASGU>
    c = find(Rn.tabla.id == id);
    idx = find(arrayfun(@(i) true, 1:numel(Rn.detalle)));  %#ok<NASGU>
    % el orden de R.detalle es el de los candidatos únicos antes de ordenar la tabla
    Lc = load(fullfile(raiz, 'resultados', 'DP_lineal.mat'), 'R');
    Cn = Lc.R.candidatos; C = Cn{:, {'Kp', 'Ki', 'Kd', 'Tf'}}; [~, iu] = unique(round(C, 2), 'rows', 'stable');
    j = find(Cn.id(iu) == id);
    T = Rn.detalle{j};
    fprintf('\n===== candidato %d (Kp %.3f Ki %.3f Kd %.3f)\n', id, Rn.tabla.Kp(c), Rn.tabla.Ki(c), Rn.tabla.Kd(c));
    G = groupsummary(T, {'grupo', 'd_us'}, {'mean', 'max'}, {'cumple', 'ess_deg', 'osc_amp_deg', 'sobre_deg', 'ts_s'});
    disp(G(:, {'grupo', 'd_us', 'GroupCount', 'mean_cumple', 'max_ess_deg', 'max_osc_amp_deg', 'max_sobre_deg', 'mean_ts_s'}));
    G2 = groupsummary(T(T.grupo == 'FC/FCs7 con fricción', :), {'ref', 'theta0'}, 'mean', {'cumple', 'ess_deg', 'osc_amp_deg', 'sobre_deg'});
    disp(G2(:, {'ref', 'theta0', 'mean_cumple', 'mean_ess_deg', 'mean_osc_amp_deg', 'mean_sobre_deg'}));
    G3 = groupsummary(T(T.grupo == 'FC/FCs7 con fricción', :), {'planta'}, 'mean', {'cumple', 'ess_deg', 'osc_amp_deg'});
    disp(G3(:, {'planta', 'mean_cumple', 'mean_ess_deg', 'mean_osc_amp_deg'}));
    % motivo de incumplimiento
    f = ~T.cumple & T.alcanzable;
    fprintf('Incumplen (alcanzables): %d | ess>0,5: %d | ts>15: %d | osc>0,5: %d | sat sostenida: %d\n', nnz(f), ...
        nnz(f & T.ess_deg > 0.5), nnz(f & T.ts_s > 15), nnz(f & T.osc_amp_deg > 0.5), nnz(f & T.sat_sostenida));
end
end

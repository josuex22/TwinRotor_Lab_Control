function DP_reabrir_figuras()
%DP_REABRIR_FIGURAS  Reabre desde .fig las figuras del proyecto que no estén abiertas (regla 7 de la continuidad).
proy = fileparts(fileparts(fileparts(mfilename('fullpath'))));
carp = {fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'identificacion_preliminar', 'figuras'), ...
        fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'propuesta_fw21', 'figuras'), ...
        fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'campana', 'figuras'), ...
        fullfile(proy, 'DISENO_PID_ROBUSTO', 'figuras'), ...
        fullfile(proy, 'DISENO_PID_ROBUSTO', 'validacion', 'resultados')};
quiero = ["ID_rev_lazo_cerrado", "ID_rev_margenes", "ID_rev_dobletes", "ID_bode_candidatos", "ID_identificabilidad", ...
          "ID_validacion_cruzada", "P21_familia", "C1_series", "C1_par_opuesto", "C1b_series", "C1b_signos", ...
          "C1b_prediccion_corregida", "C2_PN_NP"];
abiertas = string(get(findall(0, 'Type', 'figure'), 'Name'));
n = 0;
for c = 1:numel(carp)
    d = dir(fullfile(carp{c}, '*.fig'));
    for k = 1:numel(d)
        [~, nm] = fileparts(d(k).name);
        if (ismember(string(nm), quiero) || startsWith(nm, ["C1b_dob_", "C2_dob_", "DP_", "VP_"])) && ~ismember(string(nm), abiertas)
            openfig(fullfile(carp{c}, d(k).name), 'visible'); n = n + 1;
        end
    end
end
fprintf('Reabiertas %d figuras\n', n);
end

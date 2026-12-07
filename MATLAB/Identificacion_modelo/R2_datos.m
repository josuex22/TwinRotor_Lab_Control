function E = R2_datos()
%R2_DATOS  Carga todos los registros experimentales con motores activos (sin modificarlos).
%   E(j): nombre, grupo ("P03A", "P03B_DOB", "VP"), t (s), th (°), w (°/s, Gx corregido en el PC),
%         ue (µs) = (PWM1_env - PWM2_env + 47)/2 (entrada efectiva común a todos los registros),
%         modo (texto), valido (muestras usadas en el ajuste).
%   Se usan los modos con motores en su punto de operación (se excluye RAMPA_BASE, donde el
%   empuje no está en la zona identificada). P03A usa ang_rel_deg (cero de su calibración,
%   ±1–1,5° respecto de la horizontal) [C].
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
d3A = fullfile(raiz, 'Prueba_03A_Punto_Operacion', 'datos');
d3B = fullfile(raiz, 'Prueba_03B_Identificacion_Dinamica', 'datos');
lista = { ...
    d3A, '20261125_210023_prueba03A', "P03A";
    d3A, '20261126_133858_rep1_pos', "P03A";
    d3A, '20261126_134116_rep2_neg', "P03A";
    d3A, '20261126_134324_rep3_pos', "P03A";
    d3A, '20261126_134533_rep4_neg', "P03A";
    d3A, '20261126_134742_rep5_pos', "P03A";
    d3A, '20261126_135005_rep6_neg', "P03A";
    d3B, '20261126_162405_piloto1_A08_T1000_PN', "P03B_DOB";
    d3B, '20261126_170042_piloto2_A08_T500_PN', "P03B_DOB";
    d3B, '20261126_204602_campana1_A08_T500_PN_B1084', "P03B_DOB";
    d3B, '20261126_212138_campana1b_A08_T500_PN_B1087', "P03B_DOB";
    d3B, '20261126_215348_campana2_A08_T500_NP_B1087', "P03B_DOB";
    d3B, '20261127_093702_validacionPID_01_REF0', "VP";
    d3B, '20261127_094715_validacionPID_02_REF_4', "VP";
    d3B, '20261127_095226_validacionPID_03_REF-4', "VP"};
modosUso = ["BASE_PRE", "CONTROL", "CONGELADO", "RECENTRADO", "TRANSICION", "BASE_REPOSO", ...
    "DOBLETE_1", "DOBLETE_2", "OBSERVACION", "RECUPERACION"];
E = struct('nombre', {}, 'grupo', {}, 't', {}, 'th', {}, 'w', {}, 'ue', {}, 'ue_prev', {}, 'modo', {}, 'valido', {});
for j = 1:size(lista, 1)
    f = fullfile(lista{j, 1}, lista{j, 2}, 'datos.csv');
    o = detectImportOptions(f, 'Delimiter', ',');
    o = setvartype(o, intersect(o.VariableNames, {'etapa', 'eventos', 'modo_txt', 'banderas_txt', 'seguridad_txt'}), 'string');
    T = readtable(f, o);
    if ~ismember('ang_h_deg', T.Properties.VariableNames), T.ang_h_deg = T.ang_rel_deg; end
    act = find(ismember(T.modo_txt, modosUso));
    v = (act(1):act(end))';                         % tramo continuo con motores en operación
    e = struct();
    e.nombre = string(lista{j, 2}); e.grupo = lista{j, 3};
    e.t = (T.t_us(v) - T.t_us(v(1))) * 1e-6;
    e.th = T.ang_h_deg(v); e.w = T.gx_dps_corr_pc(v);
    e.ue = (T.pwm1_env_us(v) - T.pwm2_env_us(v) + 47) / 2;
    % historia de la entrada antes del tramo (retardo): 20 muestras previas
    vp = max(1, v(1) - 20):v(1) - 1;
    e.ue_prev = (T.pwm1_env_us(vp) - T.pwm2_env_us(vp) + 47) / 2;
    e.ue_prev = e.ue_prev(:);
    e.modo = T.modo_txt(v);
    e.valido = ismember(e.modo, modosUso) & isfinite(e.th) & isfinite(e.w) & [true; diff(e.t) < 0.015];
    E(j) = e;
end
end

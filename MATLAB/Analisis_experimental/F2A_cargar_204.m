function SS = F2A_cargar_204()
%F2A_CARGAR_204 Adapta las 4 corridas del perfil 204 con u en [-20, 20] (28/11/2026)
%   al mismo formato que F2A_cargar_sesion, para calcular sus indicadores con
%   EXACTAMENTE los mismos criterios que las corridas nuevas de ±30 µs.
%   Lee los originales de DISENO_PID_R2\fw203_validacion\datos\ sin modificarlos.
%   Bits de 'seguridad' (registro_p03b.py): 5 saturación, 8 antiwindup, 13 IC, 15 CF
%   (comprobado: el bit 5 coincide con |u| = 20 µs).
R = F2A_rutas();
base = fullfile(R.raiz, 'DISENO_PID_R2', 'fw203_validacion', 'datos');
nombres = {'20261128_004937_R2_A30P204_FW203_P204_REF_30', 'P204_A30'; ...
           '20261128_005849_R2_K1_FW203_P204_REF0',        'P204_K1'; ...
           '20261128_010149_R2_K2_FW203_P204_REF_15',      'P204_K2'; ...
           '20261128_010454_R2_K3_FW203_P204_REF_30',      'P204_K3'};
SS = struct([]);
for k = 1:size(nombres, 1)
    car = fullfile(base, nombres{k,1});
    D = readtable(fullfile(car, 'datos.csv'));
    oe = detectImportOptions(fullfile(car, 'eventos.csv'));
    oe = setvartype(oe, {'tipo','texto','etapa'}, 'string');
    E = readtable(fullfile(car, 'eventos.csv'), oe);
    seg = uint32(D.seguridad);
    d = table();
    d.number = D.muestra; d.angle = D.ang_h_deg; d.speed = D.gx_dps_corr_esp; d.ramp = D.ref_deg;
    d.output = D.u_us; d.integral = D.i_us; d.pwm1 = D.pwm1_env_us; d.pwm2 = D.pwm2_env_us;
    d.saturated = double(bitget(seg, 6)); d.antiwindup = double(bitget(seg, 9));
    d.ic = double(bitget(seg, 14)); d.cf = double(bitget(seg, 16));
    d.margin_neg_us = d.output + 20; d.margin_pos_us = 20 - d.output;
    d.mode = D.modo;
    % CONTROL
    kc = find(E.tipo == "MODO" & E.texto == "CONTROL", 1);
    kf = find(E.tipo == "MODO" & (1:height(E))' > kc, 1);
    m0 = E.muestra(kc); m1 = E.muestra(kf) - 1;
    kF2 = find(E.tipo == "TEXTO_ESP32" & startsWith(E.texto, "F2: base previa"), 1);
    ref0 = str2double(regexp(E.texto(kF2), 'ref (-?[\d.]+)', 'tokens', 'once'));
    kr = find(E.tipo == "TEXTO_ESP32" & startsWith(E.texto, "REF EN F2"));
    rr = zeros(numel(kr), 1);
    for q = 1:numel(kr), rr(q) = str2double(regexp(E.texto(kr(q)), '-> (-?[\d.]+) grados', 'tokens', 'once')); end
    cam = [m0, ref0; E.muestra(kr), rr];
    d.reference_final = nan(height(d), 1);
    for q = 1:size(cam, 1), d.reference_final(d.number >= cam(q,1)) = cam(q,2); end
    c = struct('m0', m0, 'm1', m1, 'i0', find(d.number >= m0, 1), 'i1', find(d.number <= m1, 1, 'last'), ...
        'cambios', cam, 'f2', E.texto(kF2), 'info', "", 'pwm', "", 'r2', "", 'actuador', "", ...
        'gan', "GAN 1.45 0.70 1.00 (perfil 204, metadatos)", 'rampa', "RAMPA 10", 'fin', "fin de F2");
    s = struct('nombre', nombres{k,2}, 'archivo_datos', fullfile(car, 'datos.csv'), ...
        'archivo_eventos', fullfile(car, 'eventos.csv'), 'sesion', nombres{k,1}(1:15), ...
        'datos', d, 'ev', E, 'fw', "P03B-ID 2.0.4", 'corridas', c, ...
        'conjunto', "Perfil204_u20_28nov");
    SS = [SS, s]; %#ok<AGROW>
end
end

function A = F2A_ejecutar_todo()
%F2A_EJECUTAR_TODO Reproduce TODO el análisis experimental de la Fase 2 (03/12/2026).
%   Uso (sesión de MATLAB existente; no usa clear ni cambia la carpeta actual):
%     addpath('<raíz>\ANALISIS_FASE2_EXPERIMENTAL\scripts'); A = F2A_ejecutar_todo();
%   Requisito previo: los .tar.gz de Datos_Experimentales extraídos en
%   ANALISIS_FASE2_EXPERIMENTAL\datos_extraidos\<nombre del tar>, y T7_Datos_Verificados.zip
%   en datos_extraidos\T7_Datos_Verificados (los originales no se tocan).
%   Duración aproximada: 2 min (la simulación en lazo cerrado es la parte lenta).
%
%   Salidas en resultados\ (CSV + F2A_resultados.mat) y figuras\ (5 PNG).
R = F2A_rutas();
fprintf('1/7 Inventario y calidad...\n');   [A.Tses, A.Tcor, A.SS] = F2A_inventario();
fprintf('2/7 Indicadores (30 µs y 20 µs del 03/12)...\n'); [A.Tt, A.Tp, A.TR] = F2A_metricas(A.SS);
fprintf('3/7 Indicadores del perfil 204 con 20 µs (28/11), mismos criterios...\n');
A.S204 = F2A_cargar_204(); [A.Tt204, ~, A.TR204] = F2A_metricas(A.S204, '_perfil204_u20_28nov');
fprintf('4/7 Modelo: validación en velocidad y márgenes...\n');
[A.Tm, A.Tv, A.Tmg] = F2A_modelo(A.SS, A.S204, A.Tt, A.Tt204);
fprintf('5/7 Modelo: simulación en lazo cerrado [S]...\n');
[A.Tc, A.Ttr, A.SIM] = F2A_modelo_lazo_cerrado(A.SS, A.S204);
fprintf('6/7 Lazo abierto (P03A) y reposo sin motores...\n'); [A.Tla, A.LA, A.Trep] = F2A_lazo_abierto(A.SS);
fprintf('7/7 Tablas resumen y figuras...\n');
A = resumenes(A, R);
A.Tley = F2A_verificar_ley(A.TR, A.TR204);
A.Taw = antiwindup([A.TR, A.TR204], R);
fprintf('   Ensayo T7 sin control (lazo abierto, 25/11)...\n');
A.T7 = F2A_T7(A.Tt, A.Tp);
F2A_figuras(A.TR, A.Tp, A.TR204, A.LA, A.SIM, A.T7);
B = rmfield(A, {'SS', 'S204', 'TR', 'TR204'});   %#ok<NASGU> (las series completas están en los CSV originales)
save(fullfile(R.res, 'F2A_resultados.mat'), '-struct', 'B');
fprintf('Listo: %s\n', R.base);
end

% =========================================================================
function Taw = antiwindup(TR, R)
% Integrador y antiwindup por corrida: fracción de las muestras saturadas con AW activo,
% rango de I frente a los límites de u, y porcentaje de IC y CF activas.
rows = {};
for k = 1:numel(TR)
    d = TR(k).datos; s = logical(d.saturated); aw = logical(d.antiwindup);
    rows(end+1,:) = {TR(k).corrida, sum(s)/100, mean(aw(s)), sum(aw)/100, min(d.integral), max(d.integral), ...
        TR(k).ulo, TR(k).uhi, mean(d.ic)*100, mean(d.cf)*100}; %#ok<AGROW>
end
Taw = cell2table(rows, 'VariableNames', {'corrida','t_saturado_s','frac_AW_durante_sat','t_AW_total_s','I_min_us','I_max_us', ...
    'u_lo','u_hi','IC_pct','CF_pct'});
writetable(Taw, fullfile(R.res, 'F2A_integrador_antiwindup_por_corrida.csv'));
end

function A = resumenes(A, R)
Tt = A.Tt; Tp = A.Tp;
% ---- clasificación de cada corrida F2 (verificada en los registros)
cls = strings(height(A.Tcor), 1); npert = zeros(height(A.Tcor), 1);
for k = 1:height(A.Tcor)
    c = A.Tcor.corrida{k};
    npert(k) = sum(strcmp(Tp.corrida, c));
    cfg = sprintf('PID 1,45/0,70/1,00 activo; u en [%g, %g] µs', A.Tcor.u_lo_trama_us(k), A.Tcor.u_hi_trama_us(k));
    if npert(k) > 0, cls(k) = string(cfg) + "; con perturbaciones detectadas";
    else, cls(k) = string(cfg) + "; sin perturbaciones detectadas"; end
end
A.Tcor.n_perturbaciones_detectadas = npert; A.Tcor.clasificacion_verificada = cls;
writetable(A.Tcor, fullfile(R.res, 'F2A_inventario_corridas.csv'));

% ---- comparación ±30 con 20 µs (28/11) y 30 µs (03/12)
sel30 = {'P204_A30_F1_T1_REF+30','P204_A30_F1_T2_REF-30','P204_K3_F1_T1_REF+30','P204_K3_F1_T2_REF-30'};
sel3n = {'B_SINPERT_F1_T2_REF-30','B_SINPERT_F1_T3_REF+30','B_SINPERT_F2_T1_REF-30','B_SINPERT_F2_T2_REF+30', ...
         'B_SINPERT_F4_T3_REF-30','B_SINPERT_F4_T7_REF+30','C_PERT_F1_T4_REF-30','C_PERT_F1_T8_REF+30'};
cols = {'tramo','u_lo_us','u_hi_us','theta0_deg','salto_deg','duracion_ventana_limpia_s','velocidad_10_90_deg_s', ...
    'primera_entrada_banda_s','asentamiento_05deg_s','asentamiento_05deg_ventana19p5s_s','asentamiento_95pct_en_banda_s','sobreimpulso_deg', ...
    'e_abs_medio_3s_deg','oscilacion_semiamp_5s_deg','pct_en_banda_tras_1a_entrada','sat_racha_max_s', ...
    'u_min_us','u_max_us','u_sosten_5s_us','margen_neg_sosten_us','margen_pos_sosten_us','pwm1_min_us','pwm2_max_us', ...
    't_pwm2_sobre_1158_s','cumple_4_criterios'};
T20 = A.Tt204(ismember(A.Tt204.tramo, sel30), cols); T20 = addvars(T20, repmat("20 µs (28/11, perfil 204)", height(T20), 1), 'Before', 1, 'NewVariableNames', 'configuracion');
T30 = Tt(ismember(Tt.tramo, sel3n), cols); T30 = addvars(T30, repmat("30 µs (03/12, perfil 204)", height(T30), 1), 'Before', 1, 'NewVariableNames', 'configuracion');
A.Tcmp30 = [T20; T30];
writetable(A.Tcmp30, fullfile(R.res, 'F2A_comparacion_REF30_20us_vs_30us.csv'));

% ---- resumen por grupo de tramos limpios con ventana >= 15 s
g = {"20 µs, 28/11 (perfil 204, 9 tramos)", A.Tt204; ...
     "30 µs, 03/12, tramos sin perturbación (B_F3 y B_F4)", Tt(startsWith(Tt.corrida, {'B_SINPERT_F3','B_SINPERT_F4'}), :)};
rows = {};
for k = 1:size(g, 1)
    T = g{k,2}; T = T(T.ventana_suficiente_15s, :);
    rows(end+1,:) = {g{k,1}, height(T), sum(T.cumple_4_criterios), sum(T.cumple_error), sum(T.cumple_asentamiento), ...
        sum(T.cumple_oscilacion), sum(T.cumple_saturacion), median(T.e_abs_medio_3s_deg), max(T.e_abs_medio_3s_deg), ...
        median(T.oscilacion_semiamp_5s_deg), max(T.oscilacion_semiamp_5s_deg), median(T.sobreimpulso_pct, 'omitnan'), ...
        max(T.sobreimpulso_pct), median(T.pct_en_banda_tras_1a_entrada), min(T.pct_en_banda_tras_1a_entrada), ...
        median(T.rms_theta_0p6_1p6Hz_10s_deg), median(T.primera_entrada_banda_s, 'omitnan'), ...
        median(T.asentamiento_95pct_en_banda_s), max(T.sat_racha_max_s), median(T.CF_pct), ...
        sum(~isnan(T.asentamiento_05deg_ventana19p5s_s)), sum(T.asentamiento_05deg_ventana19p5s_s <= 15)}; %#ok<AGROW>
end
A.Tgrupo = cell2table(rows, 'VariableNames', {'grupo','n_tramos','cumplen_4','cumple_error','cumple_asentamiento', ...
    'cumple_oscilacion','cumple_saturacion','e3_mediana_deg','e3_max_deg','osc_mediana_deg','osc_max_deg', ...
    'sobreimpulso_mediana_pct','sobreimpulso_max_pct','pct_banda_mediana','pct_banda_min','rms_0p6_1p6_mediana_deg', ...
    'primera_entrada_mediana_s','asent95_mediana_s','sat_racha_max_s','CF_activa_mediana_pct', ...
    'n_tramos_con_ventana_19p5s','asentamiento_ok_en_19p5s'});
writetable(A.Tgrupo, fullfile(R.res, 'F2A_resumen_por_grupo.csv'));

% ---- resumen de perturbaciones por conjunto
cj = unique(Tp.conjunto, 'stable'); rows = {};
for k = 1:numel(cj)
    P = Tp(Tp.conjunto == cj(k), :);
    Pr = P(P.recuperado & ~P.interrumpido_por_nuevo_impulso, :);
    rows(end+1,:) = {cj(k), height(P), sum(P.interrumpido_por_nuevo_impulso), height(Pr), sum(~P.recuperado & ~P.interrumpido_por_nuevo_impulso), ...
        max(abs(P.desviacion_pico_deg)), median(abs(Pr.desviacion_pico_deg)), median(Pr.t_retorno_2deg_s), ...
        median(Pr.t_recuperacion_05deg_s), min(Pr.t_recuperacion_05deg_s), max(Pr.t_recuperacion_05deg_s), ...
        max(P.sat_racha_max_s), max(P.gx_pico_abs_deg_s), max(P.pwm2_max_us), min(P.pwm1_min_us)}; %#ok<AGROW>
end
A.TpRes = cell2table(rows, 'VariableNames', {'conjunto','eventos','interrumpidos_por_nuevo_impulso','recuperados_completos', ...
    'no_recuperados_en_el_tramo','desviacion_pico_max_deg','desviacion_pico_mediana_deg','t_retorno_2deg_mediana_s', ...
    't_recuperacion_05deg_mediana_s','t_recuperacion_min_s','t_recuperacion_max_s','sat_racha_max_s','gx_pico_max_deg_s', ...
    'pwm2_max_us','pwm1_min_us'});
writetable(A.TpRes, fullfile(R.res, 'F2A_resumen_perturbaciones.csv'));

% ---- sostén frente a la referencia (30 µs, tramos limpios con ventana >= 15 s)
T = Tt(Tt.u_lo_us == -30 & Tt.ventana_suficiente_15s & ~Tt.sat_sostenida, :);
p = polyfit(T.ref_final_deg, T.u_sosten_5s_us, 1);
yh = polyval(p, T.ref_final_deg); r2 = 1 - sum((T.u_sosten_5s_us - yh).^2) / sum((T.u_sosten_5s_us - mean(T.u_sosten_5s_us)).^2);
A.sosten30 = struct('ordenada', p(2), 'pendiente', p(1), 'R2', r2, 'n', height(T));
writetable(table(p(2), p(1), r2, height(T), 'VariableNames', {'ordenada_us','pendiente_us_por_deg','R2','n_tramos'}), ...
    fullfile(R.res, 'F2A_sosten_vs_ref_30us.csv'));
end

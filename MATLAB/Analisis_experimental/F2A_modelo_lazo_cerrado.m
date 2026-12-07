function [Tc, Ttr, SIM] = F2A_modelo_lazo_cerrado(SS, S204)
%F2A_MODELO_LAZO_CERRADO θ medido frente a simulado [S] desde las condiciones iniciales reales.
%   Misma metodología que REVISION_PID_20_GRADOS\scripts\REV20_figura2.m (sin modificarlo):
%   - simulador no lineal DISENO_PID_R2\scripts\R2_simular.m y plantas de R2_plantas.m
%     (FC-S2 nominal de R2, FC-S1 y Hist-aguda), sin cambios;
%   - controlador REAL de cada corrida: perfil 204 = PID 1,45/0,70/1,00, rampa 10 °/s,
%     FF 0,15, IC 2 °/s, CF 3 µs (0,3/0,1, |Gx| <= 0,3), CFD 1;
%   - actuador REAL de cada corrida (leído de la trama):
%       30 µs (03/12): base 1101/1148, u en [-30, 30], PMAX2 1178
%       20 µs (28/11): base 1091/1138, u en [-20, 20], PMAX2 1158
%   - estado inicial medido al entrar en CONTROL (θ0, Gx0, I0); REF con los instantes reales;
%   - un par constante d por planta y corrida, ajustado por rejilla (-10..10 µs, paso 1).
%   Además, sensibilidad a la ganancia (solo FC-S2): K ×1,3 y ×1,6, para explorar si el
%   modo común más alto de la configuración de 30 µs (1124,5 frente a 1114,5 µs) se
%   comporta como una ganancia mayor [H]. Todo lo simulado es [S].
R = F2A_rutas();
dirS = fullfile(R.raiz, 'DISENO_PID_R2', 'scripts');
camino = path; addpath(dirS); lim = onCleanup(@() path(camino));
PL = R2_plantas();
casos = {SS,   'B_SINPERT', 3, '30 µs, REF 0'; ...
         SS,   'B_SINPERT', 4, '30 µs, escalera −10…+30'; ...
         S204, 'P204_A30',  1, '20 µs, +30 → −30 (28/11)'; ...
         S204, 'P204_K3',   1, '20 µs, +30 → −30 (28/11)'};
var = {'FC-S2', 1.0; 'FC-S1', 1.0; 'Hist-aguda', 1.0; 'FC-S2', 1.3; 'FC-S2', 1.6};
dg = (-10:1:10)';
f1 = {}; f2 = {}; SIM = struct([]);
for i = 1:size(casos, 1)
    Sx = casos{i,1}; s = Sx(strcmp({Sx.nombre}, casos{i,2})); c = s.corridas(casos{i,3});
    d = s.datos(c.i0:c.i1, :);
    t = (0:height(d)-1)' * 0.01;
    cam = c.cambios; cam = cam([true; diff(cam(:,2)) ~= 0], :);
    tR = zeros(1, size(cam,1));
    for q = 1:size(cam,1), tR(q) = (find(d.number >= cam(q,1), 1) - 1) * 0.01; end
    ulo = round(median(d.output - d.margin_neg_us)); uhi = round(median(d.output + d.margin_pos_us));
    b1 = mode(round(d.pwm1 - d.output)); b2 = mode(round(d.pwm2 + d.output));
    act = struct('base1', b1, 'base2', b2, 'u_lo', ulo, 'u_hi', uhi, 'pmax', b2 - ulo);
    ct = struct('kp', 1.45, 'ki', 0.70, 'kd', 1.00, 'rampa', 10, 'Ffc', 3, 'fc_on', 0.3, 'fc_off', 0.1, ...
        'fc_vmax', 0.3, 'cff', 0.15, 'vci', 2, 'fc_dir', true);
    th = d.angle; rf = d.reference_final;
    sim = struct('caso', sprintf('%s_F%d', casos{i,2}, casos{i,3}), 'desc', casos{i,4}, 't', t, 'th', th, 'rf', rf, ...
        'tR', tR, 'R', cam(:,2)', 'act', act, 'thsim', [], 'nombres', {{}});
    for j = 1:size(var, 1)
        p = PL(string({PL.nombre}) == var{j,1});
        Pl = struct('K', p.K * var{j,2}, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', p.Fc_us, 'Fs_us', p.Fs_us, 'c1', p.c1, ...
            'H', p.H, 'thr', p.thr, 'ws', p.ws, 'd0_us', dg, 'th0', th(1), 'w0', d.speed(1), 'I0', d.integral(1), 'esc_fase', 0.01);
        Sm = R2_simular(Pl, ct, struct('tR', tR, 'R', cam(:,2)'), T = t(end) + 0.01, act = act, semilla = 3);
        n = min(numel(t), size(Sm.th, 2));
        Er = double(Sm.th(:, 1:n)) - th(1:n)';
        rm = sqrt(mean(Er.^2, 2)); [r, q] = min(rm);
        thsim = nan(numel(t), 1); thsim(1:n) = double(Sm.th(q, 1:n));
        nom = sprintf('%s K×%.1f', var{j,1}, var{j,2});
        sim.thsim(:, j) = thsim; sim.nombres{j} = nom;
        f1{end+1} = table(string(sim.caso), string(casos{i,4}), string(nom), dg(q), r, max(abs(Er(q,:))), mean(Er(q,:)), ...
            'VariableNames', {'corrida','descripcion','planta_simulada','d_opt_us','rmse_theta_deg','max_abs_error_deg','sesgo_medio_deg'}); %#ok<AGROW>
        lt = [tR, t(end) + 0.01];
        for m = 1:numel(lt) - 1
            v = t >= lt(m) & t < lt(m+1); ev = thsim(v) - th(v); tv = t(v) - lt(m);
            T10 = tv >= tv(end) - 10;
            f2{end+1} = table(string(sim.caso), m, cam(m,2), string(nom), sqrt(mean(ev.^2, 'omitnan')), max(abs(ev)), ...
                sqrt(mean(ev(T10).^2, 'omitnan')), 'VariableNames', {'corrida','tramo','ref_deg','planta_simulada', ...
                'rmse_tramo_deg','max_abs_error_tramo_deg','rmse_10s_finales_deg'}); %#ok<AGROW>
        end
    end
    SIM = [SIM, sim]; %#ok<AGROW>
    Ser = table(t, th, rf, 'VariableNames', {'t_control_s','theta_medido_deg','ref_final_deg'});
    for j = 1:size(var, 1), Ser.(matlab.lang.makeValidName("theta_SIM_" + sim.nombres{j})) = sim.thsim(:, j); end
    writetable(Ser, fullfile(R.res, ['F2A_modelo_lc_series_' sim.caso '.csv']));
end
Tc = vertcat(f1{:}); Ttr = vertcat(f2{:});
writetable(Tc, fullfile(R.res, 'F2A_modelo_lazo_cerrado_rmse_corrida.csv'));
writetable(Ttr, fullfile(R.res, 'F2A_modelo_lazo_cerrado_rmse_tramo.csv'));
save(fullfile(R.res, 'F2A_modelo_lazo_cerrado.mat'), 'SIM', 'Tc', 'Ttr');
end

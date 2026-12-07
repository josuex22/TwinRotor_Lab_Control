function R = DP_diseno(etapa)
%DP_DISENO  Diseño del PID robusto del Twin-Rotor 1 GDL (etapas reproducibles).
%   DP_diseno("verificar")   contrasta DP_lineal (allmargin) y DP_simular (lsim) en casos lineales
%   DP_diseno("lineal")      barrido de (Kp, Ki, Kd), pidtune y optimización numérica con restricciones
%                            de márgenes sobre toda la familia -> candidatos
%   DP_diseno("no_lineal")   simulación no lineal de los candidatos (referencias -4, 0, +4; theta0 ±5 y ±9;
%                            perturbación -10..+10 µs; fricción y adherencia; saturación; cuantización)
%   DP_diseno("contraste")   reproduce tramos medidos de lazo cerrado (PID provisional) con cada variante de fricción
%   DP_diseno("refinado")    rejilla local de ganancias redondeadas (firmware 2.0) -> R1
%   DP_diseno("final")       evaluación ampliada de R1 + 4 mejores + provisional (asimetría, ruido, rampa, cambios de
%                            referencia, perturbación en escalón)
%   DP_diseno("variantes")   variantes de firmware opcionales con R1 (integral congelada en rampa, banda de I, rampa 3)
%   DP_diseno("figuras")     Bode, polos, respuestas, comparaciones y PWM
%   DP_diseno("todo")        todas las etapas
%   Resultados en ..\resultados\DP_*.mat; figuras en ..\figuras (se dejan abiertas).
%   No usa clear ni cambia la carpeta actual.

arguments
    etapa (1,1) string {mustBeMember(etapa, ["verificar", "lineal", "contraste", "no_lineal", "final", "refinado", ...
        "variantes", "figuras", "todo"])}
end
raiz = fileparts(fileparts(mfilename('fullpath')));
dirR = fullfile(raiz, 'resultados'); dirF = fullfile(raiz, 'figuras');
if ~isfolder(dirR), mkdir(dirR); end
if ~isfolder(dirF), mkdir(dirF); end
F = DP_familia();
switch etapa
    case "verificar", R = verificar(F, dirR);
    case "lineal",    R = lineal(F, dirR);
    case "contraste", R = contraste(F, dirR);
    case "no_lineal", R = noLineal(F, dirR);
    case "final",     R = final(F, dirR);
    case "refinado",  R = refinado(F, dirR);
    case "variantes", R = variantes(F, dirR);
    case "figuras",   R = figuras(F, dirR, dirF);
    case "todo"
        R.verificar = verificar(F, dirR); R.lineal = lineal(F, dirR); R.contraste = contraste(F, dirR);
        R.no_lineal = noLineal(F, dirR); R.refinado = refinado(F, dirR); R.final = final(F, dirR);
        R.variantes = variantes(F, dirR); R.figuras = figuras(F, dirR, dirF);
end
end

% ============================================================================ verificación
function V = verificar(F, dirR)
    C = F.pid_provisional; s = tf('s');
    sel = [F.miembros([F.miembros.k] == 1 & [F.miembros.L] == 0.09 & [F.miembros.base] == "B"), ...
           F.miembros(1 + find([F.miembros.base] == "FC" & [F.miembros.k] == 1, 1) - 1), ...
           F.miembros([F.miembros.base] == "FCs7")];
    M = DP_lineal(C, sel);
    filas = {};
    for j = 1:numel(sel)
        p = sel(j);
        G = p.K / ((p.tau * s + 1) * s * (s + p.b)); G.InputDelay = p.L;
        Lr = (C(1) + C(2) / s + C(3) * s) * G; am = allmargin(Lr);
        gm = am.GainMargin(am.GainMargin > 1); pm = min(am.PhaseMargin);
        filas{end + 1} = table(p.nombre, M.PM(1, j), pm, M.GMa(1, j), 20 * log10(min(gm)), M.SR(1, j), ...
            'VariableNames', {'miembro', 'PM_DP', 'PM_allmargin', 'GM_DP_dB', 'GM_allmargin_dB', 'polo_dominante'}); %#ok<AGROW>
    end
    V.margenes = vertcat(filas{:});
    % simulador frente a lsim: B nominal, lineal, escalón pequeño (sin saturar), sin ESC ni cuantización
    p = F.B;
    Pl = struct('K', p.K, 'b', p.b, 'tau', 0, 'L', p.L, 'Fc_us', 0, 'Fs_us', 0, 'd0_us', 0, 'dstep_us', 0, ...
        'tdstep', 1e9, 'asim', 0, 'th0', 0, 'esc_fase', 0);
    Ct = struct('kp', C(1), 'ki', C(2), 'kd', C(3), 'tf', 0, 'rampa', 1e6);
    Ref = struct('tR', 0, 'R', 0.5);
    S = DP_simular(Pl, Ct, Ref, T = 20, ruido = false, cuantizar = false, esc = false, h = 0.001, dt = 0.001);
    % lsim: u = kp(r - y) + ki/s (r - y) - kd·s·y  (derivada sobre la medición)
    G = p.K / (s * (s + p.b)); G.InputDelay = p.L; Gp = pade(G, 6);
    Cr = C(1) + C(2) / s; Cy = C(1) + C(2) / s + C(3) * s;
    Tyr = minreal(Gp * Cr / (1 + Gp * Cy), 1e-7);        % y = G·(Cr·r - Cy·y)
    tt = S.t; yl = lsim(Tyr, 0.5 * ones(size(tt)), tt);
    V.lsim_err_max = max(abs(double(S.th(1, :))' - yl));
    V.lsim_y_max = max(abs(yl));
    disp(V.margenes); fprintf('Simulador frente a lsim (Padé 6): error máximo %.4f° (escalón 0,5°)\n', V.lsim_err_max);
    save(fullfile(dirR, 'DP_verificar.mat'), 'V');
end

% ============================================================================ placeholders
function R = lineal(F, dirR)
    fam = F.miembros;
    % 1) barrido
    [KP, KI, KD] = ndgrid(0.5:0.25:5, [0.05 0.1 0.15 0.2 0.25 0.3 0.4 0.5 0.6 0.8 1.0 1.25 1.5], 0.25:0.25:4.5);
    Cg = [KP(:) KI(:) KD(:)];
    tic; M = DP_lineal(Cg, fam); tb = toc;
    R.barrido = table(Cg(:, 1), Cg(:, 2), Cg(:, 3), M.PMmin, M.GMmin, M.GMbmax, M.SRpeor, M.todas_estables, M.WCmin, M.WCmax, ...
        'VariableNames', {'Kp', 'Ki', 'Kd', 'PMmin', 'GMmin_dB', 'GMbajo_dB', 'polo_dom_peor', 'estable', 'wc_min', 'wc_max'});
    fact = R.barrido.estable & R.barrido.PMmin >= 45 & R.barrido.GMmin_dB >= 8;
    R.n_barrido = height(R.barrido); R.n_factibles = nnz(fact); R.t_barrido_s = tb;
    Fz = R.barrido(fact, :);
    % 2) pidtune sobre FC nominal (modelo de diseño conservador) y sobre B
    s = tf('s'); pt = {};
    for base = ["FC", "B"]
        p = F.(base); G = p.K / ((p.tau * s + 1) * s * (s + p.b)); G.InputDelay = p.L;
        for wc = [0.8 1.0 1.25 1.5 2.0 2.5]
            for pmo = [60 65 70]
                try
                    Cc = pidtune(G, 'PID', wc, pidtuneOptions('PhaseMargin', pmo, 'DesignFocus', 'disturbance-rejection'));
                    pt{end + 1} = [Cc.Kp Cc.Ki Cc.Kd wc pmo double(base == "FC")]; %#ok<AGROW>
                catch
                end
            end
        end
    end
    pt = vertcat(pt{:}); pt = pt(all(pt(:, 1:3) > 0, 2), :);
    Mp = DP_lineal(pt(:, 1:3), fam);
    R.pidtune = table(pt(:, 1), pt(:, 2), pt(:, 3), pt(:, 4), pt(:, 5), pt(:, 6), Mp.PMmin, Mp.GMmin, Mp.SRpeor, Mp.todas_estables, ...
        'VariableNames', {'Kp', 'Ki', 'Kd', 'wc_obj', 'PM_obj', 'sobre_FC', 'PMmin', 'GMmin_dB', 'polo_dom_peor', 'estable'});
    % 3) optimización numérica: máxima tasa de decaimiento del peor polo dominante con PMmin >= 47° y GMmin >= 8,5 dB
    %    (0,5 dB y 2° de holgura sobre los requisitos); variante con filtro derivativo Tf en [0, 0.05] s.
    [~, ord] = sort(Fz.polo_dom_peor); ini = Fz{ord(1:min(6, end)), {'Kp', 'Ki', 'Kd'}};
    opt = {}; o = optimset('Display', 'off', 'MaxFunEvals', 400, 'TolX', 1e-3, 'TolFun', 1e-4);
    for i = 1:size(ini, 1)
        for conTf = [false true]
            x0 = log(ini(i, :)); if conTf, x0 = [x0 log(0.01)]; end
            x = fminsearch(@(x) costeLineal(x, fam), x0, o);
            xx = exp(x); if numel(xx) == 3, xx(4) = 0; end
            xx(4) = min(xx(4), 0.05);
            opt{end + 1} = xx; %#ok<AGROW>
        end
    end
    opt = vertcat(opt{:}); Mo = DP_lineal(opt, fam);
    R.optim = table(opt(:, 1), opt(:, 2), opt(:, 3), opt(:, 4), Mo.PMmin, Mo.GMmin, Mo.SRpeor, Mo.todas_estables, Mo.WCmax, ...
        'VariableNames', {'Kp', 'Ki', 'Kd', 'Tf', 'PMmin', 'GMmin_dB', 'polo_dom_peor', 'estable', 'wc_max'});
    % 4) lista de candidatos para la simulación no lineal
    prov = [F.pid_provisional 0];
    Mprov = DP_lineal(prov, fam);
    R.provisional = table(prov(1), prov(2), prov(3), Mprov.PMmin, Mprov.GMmin, Mprov.SRpeor, ...
        'VariableNames', {'Kp', 'Ki', 'Kd', 'PMmin', 'GMmin_dB', 'polo_dom_peor'});
    % factibles: los 12 de decaimiento más rápido + frente de Pareto (decaimiento, PMmin, Kp bajo)
    rapidos = Fz(ord(1:min(12, end)), :);
    par = pareto([-Fz.polo_dom_peor, Fz.PMmin, -Fz.Kp]);
    pf = Fz(par, :); [~, oo] = sort(pf.polo_dom_peor); pf = pf(oo(1:min(12, end)), :);
    ptf = R.pidtune(R.pidtune.estable & R.pidtune.PMmin >= 45 & R.pidtune.GMmin_dB >= 8, :);
    ofa = R.optim(R.optim.estable & R.optim.PMmin >= 45 & R.optim.GMmin_dB >= 8, :);
    C = [prov; rapidos{:, {'Kp', 'Ki', 'Kd'}} zeros(height(rapidos), 1); pf{:, {'Kp', 'Ki', 'Kd'}} zeros(height(pf), 1); ...
         ptf{:, {'Kp', 'Ki', 'Kd'}} zeros(height(ptf), 1); ofa{:, {'Kp', 'Ki', 'Kd', 'Tf'}}];
    origen = ["provisional"; repmat("barrido rápido", height(rapidos), 1); repmat("barrido Pareto", height(pf), 1); ...
              repmat("pidtune", height(ptf), 1); repmat("optimización", height(ofa), 1)];
    [~, iu] = unique(round(C, 3), 'rows', 'stable'); C = C(iu, :); origen = origen(iu);
    Mc = DP_lineal(C, fam);
    R.candidatos = table((1:size(C, 1))', origen, C(:, 1), C(:, 2), C(:, 3), C(:, 4), Mc.PMmin, Mc.GMmin, Mc.SRpeor, ...
        Mc.WCmin, Mc.WCmax, Mc.todas_estables, 'VariableNames', {'id', 'origen', 'Kp', 'Ki', 'Kd', 'Tf', 'PMmin', ...
        'GMmin_dB', 'polo_dom_peor', 'wc_min', 'wc_max', 'estable'});
    R.M_candidatos = Mc;
    fprintf('Barrido: %d combinaciones en %.1f s; %d factibles (PM >= 45°, GM >= 8 dB, estables en %d miembros)\n', ...
        R.n_barrido, tb, R.n_factibles, numel(fam));
    disp(R.provisional); disp(R.optim); disp(R.candidatos);
    save(fullfile(dirR, 'DP_lineal.mat'), 'R');
    writetable(R.candidatos, fullfile(dirR, 'DP_candidatos_lineal.csv'));
    writetable(R.barrido, fullfile(dirR, 'DP_barrido.csv'));
end

function J = costeLineal(x, fam)
    p = exp(x); if numel(p) == 3, p(4) = 0; end
    if p(4) > 0.05, J = 1e3 + p(4); return, end
    M = DP_lineal(p, fam, w = logspace(-2.5, 2.3, 1500));
    if ~M.todas_estables, J = 1e3; return, end
    J = M.SRpeor + 0.2 * max(0, 47 - M.PMmin) + 0.5 * max(0, 8.5 - M.GMmin) + 0.002 * p(1);
end

function k = pareto(X)
    % filas no dominadas (maximizar todas las columnas)
    n = size(X, 1); k = true(n, 1);
    for i = 1:n
        dom = all(X >= X(i, :), 2) & any(X > X(i, :), 2);
        if any(dom), k(i) = false; end
    end
end
function R = noLineal(F, dirR)
    L = load(fullfile(dirR, 'DP_lineal.mat'), 'R'); Cn = L.R.candidatos;
    C = Cn{:, {'Kp', 'Ki', 'Kd', 'Tf'}};
    [~, iu] = unique(round(C, 2), 'rows', 'stable'); Cn = Cn(iu, :); C = C(iu, :);
    E = escenarios(F, "cribado");
    filas = {}; tic;
    for c = 1:size(C, 1)
        Ct = struct('kp', C(c, 1), 'ki', C(c, 2), 'kd', C(c, 3), 'tf', C(c, 4), 'rampa', 5);
        S = DP_simular(E.Pl, Ct, E.Ref, T = 30, act = F.act, semilla = 7);
        T = [E.info, DP_metricas(S)];
        filas{end + 1} = resumenCandidato(Cn(c, :), T); %#ok<AGROW>
        if c == 1, R.detalle_provisional = T; end
        R.detalle{c} = T;
    end
    R.t_s = toc;
    R.tabla = vertcat(filas{:});
    R.tabla = sortrows(R.tabla, {'exito_alcanzables', 'ts_p90_s'}, {'descend', 'ascend'});
    R.escenarios = E.info;
    disp(R.tabla(:, {'id', 'origen', 'Kp', 'Ki', 'Kd', 'PMmin', 'GMmin_dB', 'polo_dom_peor', 'exito_alcanzables', ...
        'n_alcanzables', 'ts_med_s', 'ts_p90_s', 'ess_p90_deg', 'osc_max_deg', 'sobre_p90_deg', 'sat_sost_frac', ...
        'n_no_alcanzables', 'estres_exito', 'estres_ess_p90', 'estres_osc_p90'}));
    fprintf('Cribado no lineal: %d candidatos x %d escenarios en %.0f s\n', size(C, 1), height(E.info), R.t_s);
    save(fullfile(dirR, 'DP_no_lineal.mat'), 'R');
    writetable(R.tabla, fullfile(dirR, 'DP_cribado_no_lineal.csv'));
end

% ============================================================================ contraste con lazo cerrado medido
function R = contraste(F, dirR)
    % Tramos con el PID provisional 1,75/0,25/1,75 (firmware 2.0): se simulan desde el estado medido
    % al inicio del tramo (theta, Gx, integral inicial) con cada variante de fricción y se busca el
    % par constante d (rejilla) que mejor reproduce theta. Indica qué adherencia es compatible.
    raiz = fileparts(dirR); proy = fileparts(raiz);
    addpath(fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'analisis_matlab'));
    lim = onCleanup(@() rmpath(fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'analisis_matlab')));
    dD = fullfile(proy, 'Prueba_03B_Identificacion_Dinamica', 'datos');
    tramos = {"C2 recuperación", '20261126_215348_campana2_A08_T500_NP_B1087', "RECUPERACION"; ...
              "C2 recentrado", '20261126_215348_campana2_A08_T500_NP_B1087', "RECENTRADO"; ...
              "C1b recuperación", '20261126_212138_campana1b_A08_T500_PN_B1087', "RECUPERACION"; ...
              "C1b recentrado", '20261126_212138_campana1b_A08_T500_PN_B1087', "RECENTRADO"; ...
              "C1 recentrado", '20261126_204602_campana1_A08_T500_PN_B1084', "RECENTRADO"; ...
              "P2 recuperación", '20261126_170042_piloto2_A08_T500_PN', "RECUPERACION"};
    var = [struct('nombre', "FC Fs=Fc=2", 'K', F.FC.K, 'b', F.FC.b, 'tau', F.FC.tau, 'L', F.FC.L, 'Fc_us', 2, 'Fs_us', 2), ...
           struct('nombre', "FC Fc2 Fs4", 'K', F.FC.K, 'b', F.FC.b, 'tau', F.FC.tau, 'L', F.FC.L, 'Fc_us', 2, 'Fs_us', 4), ...
           struct('nombre', "FC Fc2 Fs6", 'K', F.FC.K, 'b', F.FC.b, 'tau', F.FC.tau, 'L', F.FC.L, 'Fc_us', 2, 'Fs_us', 6), ...
           struct('nombre', "FCs7 Fc1.92 Fs6.5", 'K', F.FCs7.K, 'b', F.FCs7.b, 'tau', F.FCs7.tau, 'L', F.FCs7.L, 'Fc_us', 1.92, 'Fs_us', 6.5), ...
           struct('nombre', "B lineal", 'K', F.B.K, 'b', F.B.b, 'tau', 0, 'L', F.B.L, 'Fc_us', 0, 'Fs_us', 0)];
    dgrid = -12:0.5:12; filas = {}; R.series = struct();
    for q = 1:size(tramos, 1)
        D = P03B_leer(fullfile(dD, tramos{q, 2}));
        v = find(D.T.modo_txt == tramos{q, 3});
        th = D.T.ang_h_deg(v); gx = D.T.gx_dps_corr_esp(v); b1 = D.T.base1_us(v(1)); b2 = D.T.base2_us(v(1));
        act = F.act; act.base1 = b1; act.base2 = b2;
        act.u_lo = max([-20, 1071 - b1, b2 - 1150]); act.u_hi = min([20, 1150 - b1, b2 - 1065]);
        I0 = D.T.i_us(v(1)) - 0;   % integral registrada en la primera muestra del tramo
        Tq = numel(v) / 100;
        for iv = 1:numel(var)
            p = var(iv); n = numel(dgrid);
            Pl = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', p.Fc_us, 'Fs_us', p.Fs_us, 'd0_us', dgrid(:), ...
                'dstep_us', 0, 'tdstep', 1e9, 'asim', 0, 'th0', th(1), 'esc_fase', 0.01, 'w0', mean(gx(1:3)), 'I0', I0);
            Ct = struct('kp', 1.75, 'ki', 0.25, 'kd', 1.75, 'tf', 0, 'rampa', 5);
            S = DP_simular(Pl, Ct, struct('tR', 0, 'R', 0), T = Tq, act = act, semilla = 3);
            nn = min(numel(th), size(S.th, 2));
            e = double(S.th(:, 1:nn)) - th(1:nn)';
            rm = sqrt(mean(e.^2, 2)); [rmin, k] = min(rm);
            fin_sim = double(S.th(k, nn)); fin_med = th(nn);
            amp_sim = (max(S.th(k, end - 299:end)) - min(S.th(k, end - 299:end))) / 2;
            amp_med = (max(th(end - 299:end)) - min(th(end - 299:end))) / 2;
            filas{end + 1} = table(string(tramos{q, 1}), p.nombre, dgrid(k), rmin, th(1), fin_med, fin_sim, amp_med, double(amp_sim), ...
                'VariableNames', {'tramo', 'variante', 'd_opt_us', 'rmse_theta', 'theta_ini', 'theta_fin_med', 'theta_fin_sim', ...
                'osc_med_3s', 'osc_sim_3s'}); %#ok<AGROW>
            R.series.(sprintf('t%d_v%d', q, iv)) = struct('t', S.t(1:nn), 'med', th(1:nn)', 'sim', double(S.th(k, 1:nn)), ...
                'tramo', string(tramos{q, 1}), 'variante', p.nombre, 'd', dgrid(k));
        end
    end
    R.tabla = vertcat(filas{:});
    R.resumen = groupsummary(R.tabla, 'variante', {'mean', 'max'}, {'rmse_theta'});
    disp(R.tabla); disp(R.resumen);
    save(fullfile(dirR, 'DP_contraste.mat'), 'R');
    writetable(R.tabla, fullfile(dirR, 'DP_contraste_lazo_cerrado.csv'));
end

function E = escenarios(F, tipo)
    % Plantas: FC y FCs7 con fricción (su propia Fc/Fs), B sin fricción (b ya la absorbe).
    ruta = {};
    % Grupo "Fs=Fc": FC/FCs7 con fricción de Coulomb y adherencia igual a Fc (variante compatible con
    %   el lazo cerrado medido, DP_contraste). Grupo "Fs=6 (estrés)": adherencia 6–6,5 µs pedida en los
    %   criterios (su ciclo de pegado y deslizamiento no se observó en C1b/C2). Grupo "B lineal": sin fricción.
    switch tipo
        case "cribado"
            plA = [plantaFC(F, 0.85, 0.145, 0.08, 2, 2), plantaFC(F, 1.0, 0.145, 0.08, 2, 2), ...
                   plantaFC(F, 1.2, 0.10, 0.15, 2, 2), plantaFC(F, 1.0, 0.145, 0.08, 3, 3), plantaFCs7(F, 1.92)];
            dA = [-10 -5 0 5 10];
            plB = [plantaB(F, 0.85, 0.09), plantaB(F, 1.9, 0.14)]; dB = [-10 0 10];
            plS = [plantaFC(F, 1.0, 0.145, 0.08, 2, 6), plantaFC(F, 1.2, 0.10, 0.15, 2, 6), plantaFCs7(F, 6.5)];
            dS = [-10 -5 0 5 10];
        case "final"
            plA = [plantaFC(F, 0.85, 0.145, 0.08, 2, 2), plantaFC(F, 1.0, 0.145, 0.08, 2, 2), ...
                   plantaFC(F, 1.2, 0.145, 0.105, 2, 2), plantaFC(F, 1.2, 0.10, 0.15, 2, 2), plantaFC(F, 1.2, 0.20, 0.05, 2, 2), ...
                   plantaFC(F, 1.0, 0.145, 0.08, 3, 3), plantaFC(F, 1.2, 0.10, 0.15, 3, 3), plantaFCs7(F, 1.92)];
            dA = [-10 -7.5 -5 -2.5 0 2.5 5 7.5 10];
            plB = [plantaB(F, 0.85, 0.06), plantaB(F, 1.0, 0.09), plantaB(F, 1.9, 0.14), plantaB(F, 1.9, 0.06)]; dB = [-10 -5 0 5 10];
            plS = [plantaFC(F, 0.85, 0.145, 0.08, 2, 6), plantaFC(F, 1.0, 0.145, 0.08, 2, 6), plantaFC(F, 1.2, 0.10, 0.15, 2, 6), ...
                   plantaFC(F, 1.0, 0.145, 0.08, 3, 6), plantaFCs7(F, 6.5)];
            dS = [-10 -5 0 5 10];
    end
    refs = [-4 0 4]; th0s = [-9 -5 5 9];
    Pl = struct('K', [], 'b', [], 'tau', [], 'L', [], 'Fc_us', [], 'Fs_us', [], 'd0_us', [], 'dstep_us', [], 'tdstep', [], ...
        'asim', [], 'th0', [], 'esc_fase', []);
    info = {}; R = []; gr = strings(0, 1);
    rs = RandStream('mt19937ar', 'Seed', 11);
    grupos = {plA, dA, "Fs=Fc"; plB, dB, "B lineal"; plS, dS, "Fs=6 (estrés)"};
    for g = 1:3
        P = grupos{g, 1}; D = grupos{g, 2};
        for ip = 1:numel(P)
            for d = D
                for r = refs
                    for t0 = th0s
                        p = P(ip);
                        Pl.K(end + 1, 1) = p.K; Pl.b(end + 1, 1) = p.b; Pl.tau(end + 1, 1) = p.tau; Pl.L(end + 1, 1) = p.L;
                        Pl.Fc_us(end + 1, 1) = p.Fc_us; Pl.Fs_us(end + 1, 1) = p.Fs_us; Pl.d0_us(end + 1, 1) = d;
                        Pl.dstep_us(end + 1, 1) = 0; Pl.tdstep(end + 1, 1) = 1e9; Pl.asim(end + 1, 1) = 0;
                        Pl.th0(end + 1, 1) = t0; Pl.esc_fase(end + 1, 1) = 0.02 * rand(rs);
                        R(end + 1, 1) = r; gr(end + 1, 1) = grupos{g, 3}; %#ok<AGROW>
                        info{end + 1, 1} = table(p.nombre, d, r, t0, 'VariableNames', {'planta', 'd_us', 'ref', 'theta0'}); %#ok<AGROW>
                    end
                end
            end
        end
    end
    E.Pl = Pl; E.Ref = struct('tR', 0, 'R', R); E.info = vertcat(info{:});
    E.info.grupo = categorical(gr, ["Fs=Fc", "B lineal", "Fs=6 (estrés)"]);
end

function p = plantaFC(F, k, tau, L, Fc, Fs)
    p = struct('nombre', sprintf("FC x%.2f tau%.3f L%.3f Fc%g Fs%g", k, tau, L, Fc, Fs), 'K', F.FC.K * k, 'b', F.FC.b, ...
        'tau', tau, 'L', L, 'Fc_us', Fc, 'Fs_us', Fs);
end
function p = plantaFCs7(F, Fs)
    p = struct('nombre', sprintf("FCs7 Fc1.92 Fs%g", Fs), 'K', F.FCs7.K, 'b', F.FCs7.b, 'tau', F.FCs7.tau, 'L', F.FCs7.L, ...
        'Fc_us', F.FCs7.Fc_us, 'Fs_us', Fs);
end
function p = plantaB(F, k, L)
    p = struct('nombre', sprintf("B x%.2f L%.2f", k, L), 'K', F.B.K * k, 'b', F.B.b, 'tau', 0, 'L', L, 'Fc_us', 0, 'Fs_us', 0);
end

function fila = resumenCandidato(cand, T)
    % principal: grupos Fs=Fc y B lineal (escenarios alcanzables); estrés: Fs=6 (alcanzables)
    fila = cand(:, {'id', 'origen', 'Kp', 'Ki', 'Kd', 'Tf', 'PMmin', 'GMmin_dB', 'polo_dom_peor'});
    a = T.alcanzable & T.grupo ~= "Fs=6 (estrés)";
    s = T.alcanzable & T.grupo == "Fs=6 (estrés)";
    fila.n_alcanzables = nnz(a);
    fila.exito_alcanzables = mean(T.cumple(a));
    tsa = T.ts_s(a); tsa(isinf(tsa)) = 60;
    fila.ts_med_s = median(tsa); fila.ts_p90_s = prctile_(tsa, 90);
    fila.ess_max_deg = max(T.ess_deg(a)); fila.ess_p90_deg = prctile_(T.ess_deg(a), 90);
    fila.osc_max_deg = max(T.osc_amp_deg(a)); fila.sobre_p90_deg = prctile_(T.sobre_deg(a), 90);
    fila.sobre_max_deg = max(T.sobre_deg(a));
    fila.sat_sost_frac = mean(T.sat_sostenida(a)); fila.frac_sat_media = mean(T.frac_sat(a));
    fila.exito_no_alcanzables = mean(T.cumple(~T.alcanzable));
    fila.n_no_alcanzables = nnz(~T.alcanzable);
    fila.estres_exito = mean(T.cumple(s)); fila.estres_ess_p90 = prctile_(T.ess_deg(s), 90);
    fila.estres_osc_p90 = prctile_(T.osc_amp_deg(s), 90); fila.estres_osc_max = max(T.osc_amp_deg(s));
end

function y = prctile_(x, p)
    x = sort(x(~isnan(x))); if isempty(x), y = NaN; return, end
    y = x(max(1, min(numel(x), ceil(p / 100 * numel(x)))));
end
function R = final(F, dirR)
    % Cinco mejores: ganador del refinado local (R1) y los cuatro mejores del cribado no lineal por
    % puntuación 0,7·éxito principal + 0,3·éxito en estrés, sin duplicados (#7, #2, #41, #3; el #36 queda
    % fuera por GM 8,29 dB y peor desempeño), más el provisional como referencia.
    Ln = load(fullfile(dirR, 'DP_no_lineal.mat'), 'R'); T = Ln.R.tabla;
    Lr = load(fullfile(dirR, 'DP_refinado.mat'), 'R');
    g1 = Lr.R.tabla{1, {'Kp', 'Ki', 'Kd'}};
    r1 = T(1, :); r1.id = 100; r1.origen = "refinado local"; r1.Kp = g1(1); r1.Ki = g1(2); r1.Kd = g1(3); r1.Tf = 0;
    Cs = [r1; T(T.id == 7, :); T(T.id == 2, :); T(T.id == 41, :); T(T.id == 3, :); T(T.origen == "provisional", :)];
    nC = height(Cs); fam = F.miembros;
    E = escenarios(F, "final");
    s = tf('s');
    res = {}; seg = {}; per = {}; asim = {}; ruido = {}; pert = {}; cambios = {}; R.series_cambio = {};
    for c = 1:nC
        g = Cs{c, {'Kp', 'Ki', 'Kd', 'Tf'}};
        % ---- márgenes exactos (allmargin) en toda la familia
        pm = inf; gm = inf; peorPM = ""; peorGM = "";
        for j = 1:numel(fam)
            p = fam(j); G = p.K / ((p.tau * s + 1) * s * (s + p.b)); G.InputDelay = p.L;
            am = allmargin((g(1) + g(2) / s + g(3) * s / (g(4) * s + 1)) * G);
            pmj = min(am.PhaseMargin); gmj = min(am.GainMargin(am.GainMargin > 1));
            if pmj < pm, pm = pmj; peorPM = p.nombre; end
            if 20 * log10(gmj) < gm, gm = 20 * log10(gmj); peorGM = p.nombre; end
        end
        Mn = DP_lineal(g, [fam([fam.base] == "FC" & [fam.k] == 1 & [fam.L] == 0.08), ...
            fam([fam.base] == "B" & [fam.k] == 1 & [fam.L] == 0.09)]);
        Mf = DP_lineal(g, fam);
        for rampa = [5 2 1]
            Ct = struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', g(4), 'rampa', rampa);
            S = DP_simular(E.Pl, Ct, E.Ref, T = 30, act = F.act, semilla = 21);
            Tm = [E.info, DP_metricas(S)];
            pr = Tm.alcanzable & Tm.grupo ~= "Fs=6 (estrés)"; es = Tm.alcanzable & Tm.grupo == "Fs=6 (estrés)";
            ts = Tm.ts_s; ts(isinf(ts)) = 60;
            fila = table(Cs.id(c), string(Cs.origen(c)), g(1), g(2), g(3), g(4), rampa, pm, gm, peorPM, peorGM, ...
                Mn.SR(1, 1), Mn.SR(1, 2), Mf.SRpeor, mean(Tm.cumple(pr)), median(ts(pr)), prctile_(ts(pr), 90), ...
                prctile_(Tm.ess_deg(pr), 90), max(Tm.ess_deg(pr)), median(Tm.sobre_deg(pr)), prctile_(Tm.sobre_deg(pr), 90), ...
                prctile_(Tm.osc_amp_deg(pr), 90), mean(Tm.sat_sostenida(pr)), mean(Tm.frac_sat(pr)), nnz(~Tm.alcanzable), ...
                mean(Tm.cumple(es)), prctile_(Tm.ess_deg(es), 90), prctile_(Tm.osc_amp_deg(es), 90), ...
                'VariableNames', {'id', 'origen', 'Kp', 'Ki', 'Kd', 'Tf', 'rampa_dps', 'PM_min', 'GM_min_dB', 'peor_PM', 'peor_GM', ...
                'polo_dom_FC', 'polo_dom_B', 'polo_dom_peor', 'exito', 'ts_med', 'ts_p90', 'ess_p90', 'ess_max', 'sobre_med', ...
                'sobre_p90', 'osc_p90', 'sat_sost', 'frac_sat', 'n_no_alcanzables', 'estres_exito', 'estres_ess_p90', 'estres_osc_p90'});
            res{end + 1} = fila; %#ok<AGROW>
            if rampa == 5
                Tm.id = repmat(Cs.id(c), height(Tm), 1);
                seg{end + 1} = Tm; %#ok<AGROW>
                Gp = groupsummary(Tm(pr, :), {'ref'}, {'mean', 'max'}, {'cumple', 'ts_s', 'ess_deg', 'sobre_deg', 'osc_amp_deg'});
                Gp.id = repmat(Cs.id(c), height(Gp), 1); per{end + 1} = Gp; %#ok<AGROW>
            end
        end
        Ct = struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', g(4), 'rampa', 5);
        % ---- asimetría de actuación ±10 % (incertidumbre) en el grupo principal
        pr = E.info.grupo ~= "Fs=6 (estrés)";
        for a = [-0.1 0.1]
            Pa = subPl(E.Pl, pr); Pa.asim(:) = a;
            S = DP_simular(Pa, Ct, struct('tR', 0, 'R', E.Ref.R(pr)), T = 30, act = F.act, semilla = 21);
            Ta = [E.info(pr, :), DP_metricas(S)];
            asim{end + 1} = table(Cs.id(c), a, mean(Ta.cumple(Ta.alcanzable)), prctile_(Ta.ess_deg(Ta.alcanzable), 90), ...
                prctile_(Ta.osc_amp_deg(Ta.alcanzable), 90), 'VariableNames', {'id', 'asim', 'exito', 'ess_p90', 'osc_p90'}); %#ok<AGROW>
        end
        % ---- ruido: tres semillas
        for sem = [101 202 303]
            S = DP_simular(subPl(E.Pl, pr), Ct, struct('tR', 0, 'R', E.Ref.R(pr)), T = 30, act = F.act, semilla = sem);
            Tr = [E.info(pr, :), DP_metricas(S)];
            ruido{end + 1} = table(Cs.id(c), sem, mean(Tr.cumple(Tr.alcanzable)), 'VariableNames', {'id', 'semilla', 'exito'}); %#ok<AGROW>
        end
        % ---- perturbación en escalón con la barra en la referencia (d0 = 0; escalón a t = 10 s)
        P = perturbacion(F); Sd = DP_simular(P.Pl, Ct, P.Ref, T = 30, act = F.act, semilla = 5);
        th = double(Sd.th); e = th - P.Ref.R; v = Sd.t >= 10;
        dmax = max(abs(e(:, v)), [], 2);
        trec = nan(height(P.info), 1);
        for i = 1:height(P.info)
            k = find(abs(e(i, :)) > 0.5 & Sd.t >= 10, 1, 'last');
            if isempty(k), trec(i) = 0; elseif k == numel(Sd.t), trec(i) = Inf; else, trec(i) = Sd.t(k + 1) - 10; end
        end
        P.info.id = repmat(Cs.id(c), height(P.info), 1); P.info.desv_max = dmax; P.info.t_recup = trec;
        P.info.ess_fin = mean(abs(e(:, end - 299:end)), 2);
        pert{end + 1} = P.info; %#ok<AGROW>
        % ---- cambios consecutivos de referencia sin reiniciar (requiere firmware modificado; ver informe)
        Q = cambiosRef(F); Sq = DP_simular(Q.Pl, Ct, Q.Ref, T = 58, act = F.act, semilla = 9);
        for m = 1:numel(Q.Ref.tR)
            Mq = DP_metricas(Sq, tramo = m);
            Mq = [Q.info, Mq]; Mq.id = repmat(Cs.id(c), height(Mq), 1); Mq.tramo = repmat(m, height(Mq), 1);
            Mq.ref_tramo = Q.Ref.R(:, m);
            cambios{end + 1} = Mq; %#ok<AGROW>
        end
        R.series_cambio{c} = struct('id', Cs.id(c), 't', Sq.t, 'th', Sq.th, 'ref', Sq.ref, 'u', Sq.u, 'p1', Sq.p1, 'p2', Sq.p2, ...
            'info', Q.info);
    end
    R.candidatos = Cs;
    R.tabla = vertcat(res{:});
    R.por_ref = vertcat(per{:});
    R.asimetria = vertcat(asim{:});
    R.ruido = vertcat(ruido{:});
    R.perturbacion = vertcat(pert{:});
    R.cambios = vertcat(cambios{:});
    R.detalle = vertcat(seg{:});
    R.escenarios = E.info;
    % resumen de cambios de referencia y perturbación por candidato
    R.cambios_res = groupsummary(R.cambios(R.cambios.grupo ~= "Fs=6 (estrés)", :), 'id', {'mean', 'max'}, ...
        {'cumple', 'ts_s', 'ess_deg', 'sobre_deg', 'osc_amp_deg'});
    R.cambios_estres = groupsummary(R.cambios(R.cambios.grupo == "Fs=6 (estrés)", :), 'id', {'mean', 'max'}, ...
        {'cumple', 'ess_deg', 'osc_amp_deg'});
    R.pert_res = groupsummary(R.perturbacion, {'id', 'grupo'}, {'max', 'mean'}, {'desv_max', 't_recup', 'ess_fin'});
    disp(R.tabla(R.tabla.rampa_dps == 5, :)); disp(R.tabla(R.tabla.rampa_dps ~= 5, {'id', 'rampa_dps', 'exito', 'ts_p90', ...
        'sobre_med', 'sobre_p90', 'ess_p90', 'osc_p90', 'estres_exito', 'estres_osc_p90'}));
    disp(R.asimetria); disp(groupsummary(R.ruido, 'id', {'min', 'max'}, 'exito'));
    disp(R.pert_res); disp(R.cambios_res); disp(R.cambios_estres);
    save(fullfile(dirR, 'DP_final.mat'), 'R', '-v7.3');
    writetable(R.tabla, fullfile(dirR, 'DP_final_candidatos.csv'));
    writetable(R.por_ref, fullfile(dirR, 'DP_final_por_referencia.csv'));
    writetable(R.perturbacion, fullfile(dirR, 'DP_final_perturbacion.csv'));
    writetable(R.cambios, fullfile(dirR, 'DP_final_cambios_referencia.csv'));
end

% ============================================================================ refinado local (firmware 2.0)
function R = refinado(F, dirR)
    % Rejilla local entre los candidatos 7 (1,5/0,4/1,0) y 41 (1,43/0,485/1,0), con ganancias redondeadas
    % (implementables con GAN). Índice combinado: éxito principal, estrés (oscilación), cambios de referencia
    % y sobreimpulso con |d| <= 5 µs. Solo se aceptan PMmin >= 46° y GMmin >= 8,3 dB (holgura sobre 45/8).
    [KP, KI, KD] = ndgrid([1.30 1.40 1.45 1.50 1.60], [0.35 0.40 0.45 0.50], [0.90 1.00 1.10 1.20]);
    C = [KP(:) KI(:) KD(:)]; M = DP_lineal(C, F.miembros);
    ok = M.todas_estables & M.PMmin >= 46 & M.GMmin >= 8.3;
    C = C(ok, :); M = DP_lineal(C, F.miembros);
    E = escenarios(F, "final"); Q = cambiosRef(F);
    filas = {};
    for c = 1:size(C, 1)
        Ct = struct('kp', C(c, 1), 'ki', C(c, 2), 'kd', C(c, 3), 'tf', 0, 'rampa', 5);
        S = DP_simular(E.Pl, Ct, E.Ref, T = 30, act = F.act, semilla = 21);
        Tm = [E.info, DP_metricas(S)];
        pr = Tm.alcanzable & Tm.grupo ~= "Fs=6 (estrés)"; es = Tm.alcanzable & Tm.grupo == "Fs=6 (estrés)";
        d5 = pr & abs(Tm.d_us) <= 5;
        Sq = DP_simular(Q.Pl, Ct, Q.Ref, T = 58, act = F.act, semilla = 9);
        cq = []; cqs = []; sq = [];
        for m = 2:4
            Mq = [Q.info, DP_metricas(Sq, tramo = m)];
            cq = [cq; Mq.cumple(Mq.grupo ~= "Fs=6 (estrés)")]; %#ok<AGROW>
            cqs = [cqs; Mq.cumple(Mq.grupo == "Fs=6 (estrés)")]; %#ok<AGROW>
            sq = [sq; Mq.sobre_deg(Mq.grupo ~= "Fs=6 (estrés)")]; %#ok<AGROW>
        end
        ts = Tm.ts_s; ts(isinf(ts)) = 60;
        filas{end + 1} = table(C(c, 1), C(c, 2), C(c, 3), M.PMmin(c), M.GMmin(c), M.SRpeor(c), mean(Tm.cumple(pr)), ...
            prctile_(ts(pr), 90), median(Tm.sobre_deg(d5)), prctile_(Tm.sobre_deg(d5), 90), prctile_(Tm.ess_deg(pr), 90), ...
            mean(Tm.cumple(es)), prctile_(Tm.osc_amp_deg(es), 90), mean(cq), mean(cqs), median(sq), ...
            'VariableNames', {'Kp', 'Ki', 'Kd', 'PMmin', 'GMmin_dB', 'polo_dom_peor', 'exito', 'ts_p90', 'sobre_med_d5', ...
            'sobre_p90_d5', 'ess_p90', 'estres_exito', 'estres_osc_p90', 'cambios_exito', 'cambios_estres_exito', 'cambios_sobre_med'}); %#ok<AGROW>
    end
    R.tabla = vertcat(filas{:});
    R.tabla.indice = 0.45 * R.tabla.exito + 0.20 * R.tabla.cambios_exito + 0.15 * R.tabla.estres_exito + ...
        0.10 * max(0, 1 - R.tabla.estres_osc_p90 / 0.5) + 0.10 * max(0, 1 - R.tabla.sobre_p90_d5 / 4);
    R.tabla = sortrows(R.tabla, 'indice', 'descend');
    disp(R.tabla);
    save(fullfile(dirR, 'DP_refinado.mat'), 'R');
    writetable(R.tabla, fullfile(dirR, 'DP_refinado.csv'));
end

% ============================================================================ variantes de firmware (propuesta opcional)
function R = variantes(F, dirR)
    Lr = load(fullfile(dirR, 'DP_refinado.mat'), 'R'); g = Lr.R.tabla{1, {'Kp', 'Ki', 'Kd'}};
    E = escenarios(F, "final"); Q = cambiosRef(F);
    V = {"2.0 (rampa 5, sin cambios)", 5, false, 0; "rampa 3", 3, false, 0; "rampa 5 + I congelada en rampa", 5, true, 0; ...
         "rampa 3 + I congelada en rampa", 3, true, 0; "rampa 5 + banda I 0,25°", 5, false, 0.25; ...
         "rampa 3 + I congelada + banda I 0,25°", 3, true, 0.25};
    filas = {};
    for v = 1:size(V, 1)
        Ct = struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', 0, 'rampa', V{v, 2}, 'congela_rampa', V{v, 3}, 'banda_I', V{v, 4});
        S = DP_simular(E.Pl, Ct, E.Ref, T = 30, act = F.act, semilla = 21);
        Tm = [E.info, DP_metricas(S)];
        pr = Tm.alcanzable & Tm.grupo ~= "Fs=6 (estrés)"; es = Tm.alcanzable & Tm.grupo == "Fs=6 (estrés)";
        d5 = pr & abs(Tm.d_us) <= 5; ts = Tm.ts_s; ts(isinf(ts)) = 60;
        Sq = DP_simular(Q.Pl, Ct, Q.Ref, T = 58, act = F.act, semilla = 9);
        cq = []; sq = []; cqs = [];
        for m = 2:4
            Mq = [Q.info, DP_metricas(Sq, tramo = m)];
            cq = [cq; Mq.cumple(Mq.grupo ~= "Fs=6 (estrés)")]; sq = [sq; Mq.sobre_deg(Mq.grupo ~= "Fs=6 (estrés)")]; %#ok<AGROW>
            cqs = [cqs; Mq.cumple(Mq.grupo == "Fs=6 (estrés)")]; %#ok<AGROW>
        end
        filas{end + 1} = table(string(V{v, 1}), mean(Tm.cumple(pr)), median(ts(pr)), prctile_(ts(pr), 90), ...
            median(Tm.sobre_deg(d5)), prctile_(Tm.sobre_deg(d5), 90), prctile_(Tm.ess_deg(pr), 90), ...
            mean(Tm.cumple(es)), prctile_(Tm.osc_amp_deg(es), 90), mean(cq), median(sq), mean(cqs), ...
            'VariableNames', {'variante', 'exito', 'ts_med', 'ts_p90', 'sobre_med_d5', 'sobre_p90_d5', 'ess_p90', ...
            'estres_exito', 'estres_osc_p90', 'cambios_exito', 'cambios_sobre_med', 'cambios_estres_exito'}); %#ok<AGROW>
    end
    R.ganancias = g; R.tabla = vertcat(filas{:});
    disp(g); disp(R.tabla);
    save(fullfile(dirR, 'DP_variantes.mat'), 'R');
    writetable(R.tabla, fullfile(dirR, 'DP_variantes_firmware.csv'));
end

function P2 = subPl(P, sel)
    f = fieldnames(P); P2 = P;
    for i = 1:numel(f), P2.(f{i}) = P.(f{i})(sel); end
end

function P = perturbacion(F)
    % barra en la referencia (theta0 = ref), d0 = 0, escalón de d a t = 10 s
    pl = [plantaFC(F, 1.0, 0.145, 0.08, 2, 2), plantaFC(F, 1.2, 0.10, 0.15, 2, 2), plantaB(F, 1.0, 0.09), ...
          plantaFC(F, 1.0, 0.145, 0.08, 2, 6)];
    gr = ["Fs=Fc", "Fs=Fc", "B lineal", "Fs=6 (estrés)"];
    Pl = struct('K', [], 'b', [], 'tau', [], 'L', [], 'Fc_us', [], 'Fs_us', [], 'd0_us', [], 'dstep_us', [], 'tdstep', [], ...
        'asim', [], 'th0', [], 'esc_fase', []); R = []; info = {};
    for ip = 1:numel(pl)
        for ds = [-10 -5 5 10]
            for r = [-4 0 4]
                p = pl(ip);
                Pl.K(end+1,1) = p.K; Pl.b(end+1,1) = p.b; Pl.tau(end+1,1) = p.tau; Pl.L(end+1,1) = p.L;
                Pl.Fc_us(end+1,1) = p.Fc_us; Pl.Fs_us(end+1,1) = p.Fs_us; Pl.d0_us(end+1,1) = 0; Pl.dstep_us(end+1,1) = ds;
                Pl.tdstep(end+1,1) = 10; Pl.asim(end+1,1) = 0; Pl.th0(end+1,1) = r; Pl.esc_fase(end+1,1) = 0.007;
                R(end+1,1) = r; %#ok<AGROW>
                info{end+1,1} = table(p.nombre, gr(ip), ds, r, 'VariableNames', {'planta', 'grupo', 'escalon_us', 'ref'}); %#ok<AGROW>
            end
        end
    end
    P.Pl = Pl; P.Ref = struct('tR', 0, 'R', R); P.info = vertcat(info{:});
end

function Q = cambiosRef(F)
    % 0 -> +4 -> -4 -> 0 a los 0, 15, 30 y 45 s (58 s: dentro del límite de 60 s con motores)
    pl = [plantaFC(F, 1.0, 0.145, 0.08, 2, 2), plantaFC(F, 1.2, 0.10, 0.15, 2, 2), plantaFC(F, 0.85, 0.145, 0.08, 2, 2), ...
          plantaB(F, 1.0, 0.09), plantaFC(F, 1.0, 0.145, 0.08, 2, 6)];
    gr = ["Fs=Fc", "Fs=Fc", "Fs=Fc", "B lineal", "Fs=6 (estrés)"];
    Pl = struct('K', [], 'b', [], 'tau', [], 'L', [], 'Fc_us', [], 'Fs_us', [], 'd0_us', [], 'dstep_us', [], 'tdstep', [], ...
        'asim', [], 'th0', [], 'esc_fase', []); info = {};
    for ip = 1:numel(pl)
        for d = [-5 0 5]
            for t0 = [-6 6]
                p = pl(ip);
                Pl.K(end+1,1) = p.K; Pl.b(end+1,1) = p.b; Pl.tau(end+1,1) = p.tau; Pl.L(end+1,1) = p.L;
                Pl.Fc_us(end+1,1) = p.Fc_us; Pl.Fs_us(end+1,1) = p.Fs_us; Pl.d0_us(end+1,1) = d; Pl.dstep_us(end+1,1) = 0;
                Pl.tdstep(end+1,1) = 1e9; Pl.asim(end+1,1) = 0; Pl.th0(end+1,1) = t0; Pl.esc_fase(end+1,1) = 0.013;
                info{end+1,1} = table(p.nombre, categorical(gr(ip), ["Fs=Fc", "B lineal", "Fs=6 (estrés)"]), d, t0, ...
                    'VariableNames', {'planta', 'grupo', 'd_us', 'theta0'}); %#ok<AGROW>
            end
        end
    end
    n = numel(Pl.K);
    Q.Pl = Pl; Q.Ref = struct('tR', [0 15 30 45], 'R', repmat([0 4 -4 0], n, 1)); Q.info = vertcat(info{:});
end
function R = figuras(F, dirR, dirF)
    h = findall(0, 'Type', 'figure'); for i = 1:numel(h), if startsWith(h(i).Name, 'DP_'), close(h(i)); end, end
    Lf = load(fullfile(dirR, 'DP_final.mat'), 'R'); Rf = Lf.R;
    Ll = load(fullfile(dirR, 'DP_lineal.mat'), 'R'); Rl = Ll.R;
    Lc = load(fullfile(dirR, 'DP_contraste.mat'), 'R'); Rc = Lc.R;
    Cs = Rf.candidatos; fam = F.miembros;
    g1 = Cs{1, {'Kp', 'Ki', 'Kd', 'Tf'}}; gp = [F.pid_provisional 0];
    nomC = compose("%s %.2f/%.3f/%.2f", string(Cs.origen), Cs.Kp, Cs.Ki, Cs.Kd);
    col = lines(height(Cs));
    % ---------------- 1) Bode sobre la familia
    f = figure('Name', 'DP_bode_familia', 'NumberTitle', 'off', 'Color', 'w', 'Position', [30 30 1300 760]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, 'Lazo abierto L = C·G sobre los 33 miembros de la familia (B ×0,85–1,9, L 0,06–0,14; FC ×0,85–1,2, L+τ <= 0,25; FCs7)');
    w = logspace(-2, 2, 800); jw = 1i * w;
    for q = 1:2
        if q == 1, g = g1; tt = "Recomendado R1 1,45/0,40/1,00"; else, g = gp; tt = "Provisional 1,75/0,25/1,75"; end
        a1 = nexttile(tl, q); a2 = nexttile(tl, q + 2); hold(a1, 'on'); hold(a2, 'on'); grid(a1, 'on'); grid(a2, 'on');
        Cw = g(1) + g(2) ./ jw + g(3) * jw;
        for j = 1:numel(fam)
            p = fam(j); Gw = p.K * exp(-jw * p.L) ./ ((p.tau * jw + 1) .* jw .* (jw + p.b)); Lw = Cw .* Gw;
            c = [0.2 0.4 0.8]; if p.base ~= "B", c = [0.85 0.3 0.1]; end
            semilogx(a1, w, 20 * log10(abs(Lw)), 'Color', [c 0.35]);
            semilogx(a2, w, unwrap(angle(Lw)) * 180 / pi, 'Color', [c 0.35]);
        end
        set(a1, 'XScale', 'log'); set(a2, 'XScale', 'log'); yline(a1, 0, 'k'); yline(a2, -180, 'k'); yline(a2, -135, 'k:');
        ylim(a2, [-360 -90]); ylim(a1, [-40 60]);
        M = DP_lineal(g, fam);
        title(a1, sprintf('%s: PM mín. %.1f°, GM mín. %.1f dB', tt, M.PMmin, M.GMmin)); ylabel(a1, '|L| (dB)');
        ylabel(a2, 'fase (°)'); xlabel(a2, '\omega (rad/s)');
    end
    guardarFig(f, dirF);
    % ---------------- 2) mapa de polos en lazo cerrado
    f = figure('Name', 'DP_polos', 'NumberTitle', 'off', 'Color', 'w', 'Position', [60 60 1250 560]);
    tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
    title(tl, 'Polos en lazo cerrado (Padé 4) sobre la familia; línea discontinua: polo dominante del provisional (-0,18 s^{-1})');
    for q = 1:2
        if q == 1, g = g1; tt = "R1 1,45/0,40/1,00"; else, g = gp; tt = "Provisional 1,75/0,25/1,75"; end
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        for j = 1:numel(fam)
            p = fam(j); [nP, dP] = pade(p.L, 4);
            denG = conv(conv([1 0], [1 p.b]), [p.tau 1]);
            car = polyadd(conv([0 1 0], conv(denG, dP)), conv([g(3), g(1), g(2)], p.K * nP));
            r = roots(car); c = [0.2 0.4 0.8]; if p.base ~= "B", c = [0.85 0.3 0.1]; end
            plot(ax, real(r), imag(r), 'x', 'Color', c, 'MarkerSize', 6);
        end
        xline(ax, -0.18, 'k--'); xline(ax, 0, 'k'); xlim(ax, [-8 0.5]); ylim(ax, [-8 8]);
        M = DP_lineal(g, fam); title(ax, sprintf('%s: peor polo dominante %.3f s^{-1}', tt, M.SRpeor));
        xlabel(ax, 'Re (s^{-1})'); ylabel(ax, 'Im (rad/s)');
        axes('Position', ax.Position .* [1 1 0.35 0.35] + [ax.Position(3) * 0.6 ax.Position(4) * 0.6 0 0]); hold on; grid on; box on
        for j = 1:numel(fam)
            p = fam(j); [nP, dP] = pade(p.L, 4); denG = conv(conv([1 0], [1 p.b]), [p.tau 1]);
            r = roots(polyadd(conv([0 1 0], conv(denG, dP)), conv([g(3), g(1), g(2)], p.K * nP)));
            plot(real(r), imag(r), 'kx', 'MarkerSize', 4);
        end
        xline(-0.18, 'r--'); xlim([-1.2 0.05]); ylim([-1.5 1.5]); title('zoom', 'FontSize', 7);
    end
    guardarFig(f, dirF);
    % ---------------- 3) optimización: barrido y candidatos
    f = figure('Name', 'DP_optimizacion', 'NumberTitle', 'off', 'Color', 'w', 'Position', [90 90 1100 520]);
    ax = axes(f); hold(ax, 'on'); grid(ax, 'on');
    B = Rl.barrido; st = B.estable;
    scatter(ax, -B.polo_dom_peor(st), B.PMmin(st), 6, B.GMmin_dB(st), 'filled', 'MarkerFaceAlpha', 0.4);
    colormap(ax, parula); cb = colorbar(ax); cb.Label.String = 'GM mín. (dB)'; clim(ax, [0 12]);
    yline(ax, 45, 'r--', 'PM 45°'); xline(ax, 0.18, 'k:', 'provisional');
    for c = 1:height(Cs)
        plot(ax, -Rf.tabla.polo_dom_peor(Rf.tabla.id == Cs.id(c) & Rf.tabla.rampa_dps == 5), ...
            Rf.tabla.PM_min(Rf.tabla.id == Cs.id(c) & Rf.tabla.rampa_dps == 5), 'p', 'MarkerSize', 14, ...
            'MarkerFaceColor', col(c, :), 'MarkerEdgeColor', 'k', 'DisplayName', nomC(c));
    end
    xlabel(ax, 'tasa del peor polo dominante, -max Re (s^{-1})'); ylabel(ax, 'PM mínimo en la familia (°)');
    title(ax, sprintf('Barrido de %d combinaciones (%d factibles con PM >= 45° y GM >= 8 dB) y candidatos', ...
        Rl.n_barrido, Rl.n_factibles));
    ylim(ax, [0 80]); xlim(ax, [0 0.8]); legend(ax, findobj(ax, 'Type', 'line'), 'Location', 'southwest', 'FontSize', 7);
    guardarFig(f, dirF);
    % ---------------- 4) respuestas del recomendado: ref, theta, error, u, PWM1, PWM2
    p = plantaFC(F, 1.0, 0.145, 0.08, 2, 2); refs = [-4 0 4]; th0s = [-9 -5 5 9];
    [Pl, Rr] = rejilla(p, 0, refs, th0s);
    Ct = struct('kp', g1(1), 'ki', g1(2), 'kd', g1(3), 'tf', 0, 'rampa', 5);
    S = DP_simular(Pl, Ct, struct('tR', 0, 'R', Rr), T = 30, act = F.act, semilla = 4);
    f = figure('Name', 'DP_respuestas_R1', 'NumberTitle', 'off', 'Color', 'w', 'Position', [20 20 1400 900]);
    tl = tiledlayout(f, 5, 3, 'TileSpacing', 'tight');
    title(tl, 'R1 (1,45/0,40/1,00), firmware 2.0 (rampa 5 °/s), FC nominal con Fc = Fs = 2 µs, d = 0; \theta_0 = -9, -5, +5, +9°');
    cc = lines(4);
    for ir = 1:3
        ax = gobjects(5, 1); for q = 1:5, ax(q) = nexttile(tl, (q - 1) * 3 + ir); hold(ax(q), 'on'); grid(ax(q), 'on'); end
        for it = 1:4
            i = find(Rr == refs(ir) & Pl.th0 == th0s(it));
            plot(ax(1), S.t, S.th(i, :), 'Color', cc(it, :), 'DisplayName', sprintf('\\theta_0 %+d°', th0s(it)));
            plot(ax(1), S.t, S.refInst(i, :), ':', 'Color', cc(it, :), 'HandleVisibility', 'off');
            plot(ax(2), S.t, S.th(i, :) - refs(ir), 'Color', cc(it, :));
            plot(ax(3), S.t, S.u(i, :), 'Color', cc(it, :));
            plot(ax(4), S.t, S.p1(i, :), 'Color', cc(it, :)); plot(ax(5), S.t, S.p2(i, :), 'Color', cc(it, :));
        end
        yline(ax(2), [-0.5 0.5], 'k:'); yline(ax(3), [F.act.u_lo F.act.u_hi], 'r:'); yline(ax(4), 1071, 'r:'); yline(ax(5), 1150, 'r:');
        title(ax(1), sprintf('ref = %+d°', refs(ir))); xlabel(ax(5), 't (s)');
        if ir == 1
            ylabel(ax(1), '\theta, ref (°)'); ylabel(ax(2), 'error (°)'); ylabel(ax(3), 'u (µs)');
            ylabel(ax(4), 'PWM1 der. (µs)'); ylabel(ax(5), 'PWM2 izq. (µs)'); legend(ax(1), 'Location', 'best', 'FontSize', 7);
        end
        ylim(ax(2), [-3 3]);
    end
    guardarFig(f, dirF);
    % ---------------- 5) comparación entre controladores
    f = figure('Name', 'DP_comparacion', 'NumberTitle', 'off', 'Color', 'w', 'Position', [40 40 1400 820]);
    tl = tiledlayout(f, 3, 3, 'TileSpacing', 'compact');
    title(tl, 'Comparación de los 5 mejores y el provisional (firmware 2.0, rampa 5 °/s; FC nominal Fc = Fs = 2 µs)');
    casos = [9 0 5; -5 4 -5; 5 -4 0];
    for k = 1:3
        a1 = nexttile(tl, k); a2 = nexttile(tl, k + 3); hold(a1, 'on'); hold(a2, 'on'); grid(a1, 'on'); grid(a2, 'on');
        for c = 1:height(Cs)
            g = Cs{c, {'Kp', 'Ki', 'Kd', 'Tf'}};
            P1 = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', p.Fc_us, 'Fs_us', p.Fs_us, 'd0_us', casos(k, 3), ...
                'dstep_us', 0, 'tdstep', 1e9, 'asim', 0, 'th0', casos(k, 1), 'esc_fase', 0.01);
            S1 = DP_simular(P1, struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', 0, 'rampa', 5), struct('tR', 0, 'R', casos(k, 2)), ...
                T = 30, act = F.act, semilla = 4);
            lw = 1; if c == 1, lw = 2.2; end
            plot(a1, S1.t, S1.th, 'Color', col(c, :), 'LineWidth', lw, 'DisplayName', nomC(c));
            plot(a2, S1.t, S1.u, 'Color', col(c, :), 'LineWidth', lw);
        end
        yline(a1, casos(k, 2) + [-0.5 0.5], 'k:', 'HandleVisibility', 'off');
        title(a1, sprintf('\\theta_0 %+d° -> ref %+d°, d = %+d µs', casos(k, :))); ylabel(a1, '\theta (°)'); ylabel(a2, 'u (µs)');
        xlabel(a2, 't (s)'); if k == 1, legend(a1, 'Location', 'best', 'FontSize', 7); end
    end
    T5 = Rf.tabla(Rf.tabla.rampa_dps == 5, :);
    ax = nexttile(tl, 7); bar(ax, categorical(nomC, nomC), 100 * T5.exito); ylabel(ax, 'éxito (%)'); title(ax, 'Escenarios principales alcanzables');
    ax = nexttile(tl, 8); bar(ax, categorical(nomC, nomC), [T5.ts_med T5.ts_p90]); ylabel(ax, 't_s (s)'); legend(ax, 'mediana', 'p90');
    yline(ax, 15, 'r--'); title(ax, 'Asentamiento ±0,5°');
    ax = nexttile(tl, 9); bar(ax, categorical(nomC, nomC), [T5.PM_min T5.GM_min_dB * 5]); yline(ax, 45, 'r--');
    legend(ax, 'PM mín. (°)', 'GM mín. (dB) ×5'); title(ax, 'Márgenes en la familia');
    guardarFig(f, dirF);
    % ---------------- 6) cambios consecutivos de referencia (requiere firmware modificado)
    Q = cambiosRef(F); sel = find(Q.info.planta == p.nombre & Q.info.theta0 == 6 & ismember(Q.info.d_us, [0 5]));
    f = figure('Name', 'DP_cambios_ref', 'NumberTitle', 'off', 'Color', 'w', 'Position', [60 60 1300 820]);
    tl = tiledlayout(f, 4, 2, 'TileSpacing', 'compact');
    title(tl, 'R1: cambios 0 -> +4 -> -4 -> 0° sin reiniciar el controlador (FC nominal, \theta_0 = +6°). Requiere permitir REF en marcha');
    for vv = 1:2
        Ct = struct('kp', g1(1), 'ki', g1(2), 'kd', g1(3), 'tf', 0, 'rampa', 5, 'congela_rampa', vv == 2, 'banda_I', 0);
        Sq = DP_simular(subPl(Q.Pl, sel), Ct, struct('tR', Q.Ref.tR, 'R', Q.Ref.R(sel, :)), T = 58, act = F.act, semilla = 9);
        ax = gobjects(4, 1); for q = 1:4, ax(q) = nexttile(tl, (q - 1) * 2 + vv); hold(ax(q), 'on'); grid(ax(q), 'on'); end
        for i = 1:numel(sel)
            plot(ax(1), Sq.t, Sq.th(i, :), 'DisplayName', sprintf('d = %+g µs', Q.info.d_us(sel(i))));
            plot(ax(2), Sq.t, Sq.u(i, :)); plot(ax(3), Sq.t, Sq.p1(i, :)); plot(ax(4), Sq.t, Sq.p2(i, :));
        end
        stairs(ax(1), [0 15 30 45 58], [0 4 -4 0 0], 'k--', 'DisplayName', 'ref');
        if vv == 1, title(ax(1), 'pasoPid de 2.0 (solo cambia la admisión de REF)'); else, title(ax(1), '+ integral congelada durante la rampa'); end
        ylabel(ax(1), '\theta (°)'); ylabel(ax(2), 'u (µs)'); ylabel(ax(3), 'PWM1 der.'); ylabel(ax(4), 'PWM2 izq.'); xlabel(ax(4), 't (s)');
        legend(ax(1), 'Location', 'best', 'FontSize', 7);
    end
    guardarFig(f, dirF);
    % ---------------- 7) perturbación en escalón
    f = figure('Name', 'DP_perturbacion', 'NumberTitle', 'off', 'Color', 'w', 'Position', [80 80 1200 600]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, 'Barra en la referencia 0°, escalón de perturbación a t = 10 s (FC nominal, Fc = Fs = 2 µs)');
    for k = 1:2
        ds = [5 -10]; ds = ds(k);
        a1 = nexttile(tl, k); a2 = nexttile(tl, k + 2); hold(a1, 'on'); hold(a2, 'on'); grid(a1, 'on'); grid(a2, 'on');
        for c = [1 height(Cs)]
            g = Cs{c, {'Kp', 'Ki', 'Kd', 'Tf'}};
            P1 = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', 2, 'Fs_us', 2, 'd0_us', 0, 'dstep_us', ds, ...
                'tdstep', 10, 'asim', 0, 'th0', 0, 'esc_fase', 0.01);
            S1 = DP_simular(P1, struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', 0, 'rampa', 5), struct('tR', 0, 'R', 0), ...
                T = 30, act = F.act, semilla = 4);
            plot(a1, S1.t, S1.th, 'Color', col(c, :), 'LineWidth', 1.5, 'DisplayName', nomC(c)); plot(a2, S1.t, S1.u, 'Color', col(c, :));
        end
        yline(a1, [-0.5 0.5], 'k:', 'HandleVisibility', 'off'); title(a1, sprintf('escalón d = %+g µs', ds));
        ylabel(a1, '\theta (°)'); ylabel(a2, 'u (µs)'); xlabel(a2, 't (s)'); legend(a1, 'Location', 'best', 'FontSize', 7);
    end
    guardarFig(f, dirF);
    % ---------------- 8) caso de estrés Fs = 6 µs
    f = figure('Name', 'DP_estres_Fs6', 'NumberTitle', 'off', 'Color', 'w', 'Position', [100 100 1200 560]);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
    title(tl, 'Estrés: adherencia Fs = 6 µs (FC nominal, Fc = 2 µs, d = 0, \theta_0 = +5° -> ref 0°). Ki alta: ciclo de pegado y deslizamiento');
    a1 = nexttile(tl); a2 = nexttile(tl); hold(a1, 'on'); hold(a2, 'on'); grid(a1, 'on'); grid(a2, 'on');
    for c = 1:height(Cs)
        g = Cs{c, {'Kp', 'Ki', 'Kd', 'Tf'}};
        P1 = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', 2, 'Fs_us', 6, 'd0_us', 0, 'dstep_us', 0, 'tdstep', 1e9, ...
            'asim', 0, 'th0', 5, 'esc_fase', 0.01);
        S1 = DP_simular(P1, struct('kp', g(1), 'ki', g(2), 'kd', g(3), 'tf', 0, 'rampa', 5), struct('tR', 0, 'R', 0), T = 30, act = F.act, semilla = 4);
        lw = 1; if c == 1, lw = 2.2; end
        plot(a1, S1.t, S1.th, 'Color', col(c, :), 'LineWidth', lw, 'DisplayName', nomC(c)); plot(a2, S1.t, S1.u, 'Color', col(c, :), 'LineWidth', lw);
    end
    yline(a1, [-0.5 0.5], 'k:', 'HandleVisibility', 'off'); ylabel(a1, '\theta (°)'); ylabel(a2, 'u (µs)'); xlabel(a2, 't (s)');
    legend(a1, 'Location', 'best', 'FontSize', 7);
    guardarFig(f, dirF);
    % ---------------- 9) contraste con el lazo cerrado medido
    f = figure('Name', 'DP_contraste_medido', 'NumberTitle', 'off', 'Color', 'w', 'Position', [120 60 1250 760]);
    tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
    title(tl, 'PID provisional medido (negro) frente a la simulación con el mejor d constante por variante de fricción');
    fn = fieldnames(Rc.series); tramos = unique(string(cellfun(@(k) Rc.series.(k).tramo, fn, 'UniformOutput', false)), 'stable');
    for q = 1:numel(tramos)
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); primero = true;
        for k = 1:numel(fn)
            Z = Rc.series.(fn{k}); if Z.tramo ~= tramos(q), continue, end
            if primero, plot(ax, Z.t, Z.med, 'k', 'LineWidth', 1.8, 'DisplayName', 'medido'); primero = false; end
            plot(ax, Z.t, Z.sim, 'DisplayName', sprintf('%s (d %+g)', Z.variante, Z.d));
        end
        title(ax, tramos(q)); ylabel(ax, '\theta (°)'); xlabel(ax, 't (s)'); legend(ax, 'Location', 'best', 'FontSize', 6);
    end
    guardarFig(f, dirF);
    % ---------------- 10) éxito de R1 por perturbación y por referencia / theta0; autoridad
    D = Rf.detalle(Rf.detalle.id == Cs.id(1), :);
    f = figure('Name', 'DP_mapa_R1', 'NumberTitle', 'off', 'Color', 'w', 'Position', [140 80 1300 520]);
    tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
    title(tl, 'R1 (firmware 2.0): fracción de escenarios que cumplen los criterios');
    for q = 1:3
        gq = ["Fs=Fc", "B lineal", "Fs=6 (estrés)"]; gq = gq(q);
        Dq = D(D.grupo == gq, :);
        G = groupsummary(Dq, {'d_us', 'theta0'}, 'mean', 'cumple');
        ds = unique(Dq.d_us); ts0 = unique(Dq.theta0); Z = nan(numel(ds), numel(ts0));
        for i = 1:height(G), Z(ds == G.d_us(i), ts0 == G.theta0(i)) = G.mean_cumple(i); end
        ax = nexttile(tl); imagesc(ax, ts0, ds, Z); colorbar(ax); clim(ax, [0 1]); axis(ax, 'xy');
        xticks(ax, ts0); yticks(ax, ds); xlabel(ax, '\theta_0 (°)'); ylabel(ax, 'd (µs)'); title(ax, gq + " (media sobre ref y plantas)");
    end
    guardarFig(f, dirF);
    % resumen del recomendado para el informe
    R.R1_por_d = groupsummary(D(D.grupo ~= "Fs=6 (estrés)" & D.alcanzable, :), 'd_us', 'mean', {'cumple', 'ts_s', 'ess_deg', 'sobre_deg'});
    R.R1_por_ref = groupsummary(D(D.grupo ~= "Fs=6 (estrés)" & D.alcanzable, :), {'ref'}, {'mean', 'max'}, ...
        {'cumple', 'ts_s', 'ess_deg', 'sobre_deg', 'osc_amp_deg', 'frac_sat'});
    R.R1_d5_por_ref = groupsummary(D(D.grupo ~= "Fs=6 (estrés)" & D.alcanzable & abs(D.d_us) <= 5, :), {'ref', 'theta0'}, ...
        'mean', {'cumple', 'ts_s', 'ess_deg', 'sobre_deg'});
    R.no_alcanzables = D(~D.alcanzable, {'planta', 'd_us', 'ref', 'theta0', 'margen_autoridad_us', 'cumple'});
    disp(R.R1_por_d); disp(R.R1_por_ref); disp(R.R1_d5_por_ref); disp(groupsummary(R.no_alcanzables, {'planta', 'd_us'}, 'mean', 'cumple'));
    save(fullfile(dirR, 'DP_figuras_resumen.mat'), 'R');
end

function [Pl, R] = rejilla(p, d, refs, th0s)
    Pl = struct('K', [], 'b', [], 'tau', [], 'L', [], 'Fc_us', [], 'Fs_us', [], 'd0_us', [], 'dstep_us', [], 'tdstep', [], ...
        'asim', [], 'th0', [], 'esc_fase', []); R = [];
    for r = refs
        for t0 = th0s
            Pl.K(end+1,1) = p.K; Pl.b(end+1,1) = p.b; Pl.tau(end+1,1) = p.tau; Pl.L(end+1,1) = p.L; Pl.Fc_us(end+1,1) = p.Fc_us;
            Pl.Fs_us(end+1,1) = p.Fs_us; Pl.d0_us(end+1,1) = d; Pl.dstep_us(end+1,1) = 0; Pl.tdstep(end+1,1) = 1e9;
            Pl.asim(end+1,1) = 0; Pl.th0(end+1,1) = t0; Pl.esc_fase(end+1,1) = 0.01; R(end+1,1) = r; %#ok<AGROW>
        end
    end
end

function guardarFig(f, dirF)
    savefig(f, fullfile(dirF, [f.Name '.fig']));
    exportgraphics(f, fullfile(dirF, [f.Name '.png']), 'Resolution', 130);
end

function p = polyadd(a, b)
    n = max(numel(a), numel(b));
    p = [zeros(1, n - numel(a)) a] + [zeros(1, n - numel(b)) b];
end

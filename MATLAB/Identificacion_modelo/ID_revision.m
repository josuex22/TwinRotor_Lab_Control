function V = ID_revision(etapa, opciones)
%ID_REVISION  Comprobación de las observaciones del revisor independiente sobre la identificación
%   preliminar (sin ensayos nuevos). Lee resultados/ID_resultados.mat y los datos originales.
%
%   V = ID_revision("fs")         ajuste FCs: fricción estática Fs separada de la dinámica Fc
%   V = ID_revision("cv")         validación cruzada con estimaciones de d que NO usan salidas reservadas
%   V = ID_revision("lazo")       simulación en lazo cerrado (PID provisional) de P03A (7) y P03B (4 tramos)
%   V = ID_revision("margenes")   Bode del lazo, márgenes y polos en lazo cerrado
%   V = ID_revision("dobletes")   excursión prevista de dobletes candidatos (A, T, orden, d)
%   V = ID_revision("figuras")
%
%   Modelos: B y FC del ajuste conjunto (ID_P03B) y FCs (nuevo): como FC pero con adherencia si
%   theta' = 0 y |K xa + d| <= Fs, y fricción en movimiento Fc (Fs >= Fc).

    arguments
        etapa (1,1) string {mustBeMember(etapa, ["fs", "cv", "lazo", "margenes", "dobletes", "figuras"])}
        opciones.salida (1,:) char = fileparts(mfilename('fullpath'))
    end
    dirRes = fullfile(opciones.salida, 'resultados'); dirFig = fullfile(opciones.salida, 'figuras');
    arch = fullfile(dirRes, 'ID_revision.mat');
    if isfile(arch), V = load(arch); else, V = struct(); end
    R = load(fullfile(dirRes, 'ID_resultados.mat'));
    V.E = R.E;
    if isfield(V, 'mod') && isfield(V.mod, 'FCs'), V.mod = rmfield(V.mod, 'FCs'); end
    V.mod.B = modeloDe(R, 'B'); V.mod.FC = modeloDe(R, 'FC');
    switch etapa
        case "fs", V = ajusteFs(V);
        case "cv", V = validacionCruzada(V, R);
        case "lazo", V = lazoCerrado(V);
        case "margenes", V = margenes(V);
        case "dobletes", V = dobletes(V);
        case "figuras", V = figuras(V, dirFig);
    end
    save(arch, '-struct', 'V');
end

% ============================================================== modelos y simulación
function m = modeloDe(R, nombre)
    F = R.ajustes(strcmp({R.ajustes.modelo}, nombre) & [R.ajustes.conjunto] == "P1+P2" & [R.ajustes.con_retardo]);
    g = @(n) valorPar(F, n);
    m = struct('nombre', nombre, 'K', g('K'), 'b', g('b'), 'tau', g('tau'), 'Fc', g('Fc'), 'Fs', g('Fc'), 'L', F.L, ...
        'd', F.d(:)');
    if isnan(m.tau), m.tau = 0; end
    if isnan(m.Fc), m.Fc = 0; m.Fs = 0; end
end

function v = valorPar(F, n)
    k = find(strcmp(F.pn, n)); if isempty(k), v = NaN; else, v = F.p(k); end
end

function P = preparar(m, dt)
    % Paso de 10 ms: exacto para el lineal (B o C sin fricción), subpasos de 2 ms con fricción
    P = m; P.dt = dt; P.nL = round(m.L / dt);
    P.lin = m.Fc == 0 && m.Fs == 0;
    if P.lin
        if m.tau > 0
            Ac = [0 1 0; 0 -m.b m.K; 0 0 -1 / m.tau]; Bc = [0 0; 0 1; 1 / m.tau 0];
        else
            Ac = [0 1; 0 -m.b]; Bc = [0 0; m.K 1];
        end
        n = size(Ac, 1); Mx = expm([Ac Bc; zeros(2, n + 2)] * dt);
        P.Ad = Mx(1:n, 1:n); P.Bd = Mx(1:n, n + 1:end); P.n = n;
    else
        P.n = 2 + (m.tau > 0); P.sub = 5; P.h = dt / P.sub;
        if m.tau > 0, P.ea = 1 - exp(-P.h / m.tau); end
    end
end

function x = paso(P, x, ud, d)
    % x = [theta; omega] (+ xa). ud = entrada ya retrasada, constante durante el paso.
    if P.lin, x = P.Ad * x + P.Bd * [ud; d]; return, end
    th = x(1); w = x(2); if P.n == 3, xa = x(3); end
    for q = 1:P.sub
        if P.n == 3, xa = xa + P.ea * (ud - xa); f = P.K * xa + d; else, f = P.K * ud + d; end
        if w == 0 && abs(f) <= P.Fs, continue, end                 % adherencia (estática)
        s = sign(w); if s == 0, s = sign(f); end
        wn = w + P.h * (f - P.b * w - P.Fc * s);                    % fricción dinámica
        if w ~= 0 && sign(wn) ~= sign(w), wn = 0; end
        th = th + P.h * (w + wn) / 2; w = wn;
    end
    x = [th; w]; if P.n == 3, x = [x; xa]; end
end

function X = simAbierto(m, d, u, th0, w0, dt)
    P = preparar(m, dt); N = numel(u);
    ud = [repmat(u(1), P.nL, 1); u(1:end - P.nL)];
    x = [th0; w0]; if P.n == 3, x = [x; ud(1)]; end
    X = zeros(N, 2);
    for k = 1:N, X(k, :) = x(1:2)'; x = paso(P, x, ud(k), d); end
end

function f = ajusteP(y, yh), f = 100 * (1 - norm(y - yh) / norm(y - mean(y))); end
function r = rmse(e), r = sqrt(mean(e.^2)); end

% ============================================================== 2) Fs separada de Fc
function V = ajusteFs(V)
    E = V.E; dt = 0.01;
    base = V.mod.FC;
    % q = [K b tau Fc dF d1 d2], Fs = Fc + dF
    lb = [0.3 0 0.02 0 0 -20 -20]; ub = [10 10 0.6 15 40 20 20];
    inicios = {[base.K base.b base.tau base.Fc 0 base.d], ...
               [2.4 1.2 0.2 2 * 2.4 4.5 * 2.4 base.d], ...      % ~2 us dinámica, ~6.5 us estática (revisor)
               [2.0 0.8 0.15 1.5 6 0 0]};
    o = optimoptions('lsqnonlin', 'Display', 'off', 'FiniteDifferenceStepSize', 1e-3, 'MaxFunctionEvaluations', 3000);
    mejor = struct('ssr', inf);
    for L = [0.06 0.08 0.10]
        for s = 1:numel(inicios)
            [q, ssr] = lsqnonlin(@(q) residuoFs(q, L, E, dt), inicios{s}, lb, ub, o);
            if ssr < mejor.ssr, mejor = struct('ssr', ssr, 'q', q, 'L', L); end
        end
        fprintf('FCs L=%.2f: mejor ssr hasta ahora %.1f\n', L, mejor.ssr);
    end
    [q2, ssr2] = fminsearch(@(q) sum(residuoFs(min(max(q, lb), ub), mejor.L, E, dt).^2), mejor.q, ...
        optimset('MaxFunEvals', 2500, 'MaxIter', 2500, 'TolX', 1e-5, 'TolFun', 1e-6));
    if ssr2 < mejor.ssr, mejor.q = min(max(q2, lb), ub); mejor.ssr = ssr2; end
    q = mejor.q;
    m = struct('nombre', 'FCs', 'K', q(1), 'b', q(2), 'tau', q(3), 'Fc', q(4), 'Fs', q(4) + q(5), 'L', mejor.L, 'd', q(6:7));
    % Incertidumbre por jacobiano numérico (aprox.; coste no suave)
    r0 = residuoFs(q, m.L, E, dt); J = zeros(numel(r0), numel(q));
    for i = 1:numel(q), h = 1e-3 * max(abs(q(i)), 1); qi = q; qi(i) = qi(i) + h; J(:, i) = (residuoFs(qi, m.L, E, dt) - r0) / h; end
    s2 = sum(r0.^2) / (numel(r0) - numel(q)); C = s2 * pinv(J' * J); se = sqrt(diag(C))';
    rho = sum(r0(1:end - 1) .* r0(2:end)) / sum(r0.^2);
    m.se = se; m.se_inflado = se * sqrt((1 + rho) / (1 - rho)); m.corr = C ./ (sqrt(diag(C)) * sqrt(diag(C))');
    m.ssr = mejor.ssr; m.Fc_us = m.Fc / m.K; m.Fs_us = m.Fs / m.K;
    % Por piloto (L fijo en el conjunto) para la dispersión
    for j = 1:2
        qj = lsqnonlin(@(q) residuoFs([q(1:5) q(6) q(6)], m.L, E(j), dt), [q(1:5) q(5 + j)], lb([1:5 6]), ub([1:5 6]), o);
        m.por_piloto(j, :) = [qj(1:4), qj(4) + qj(5), qj(6)];
    end
    m.pn = {'K', 'b', 'tau', 'Fc', 'dF(=Fs-Fc)', 'd_P1', 'd_P2'};
    V.FCs_libre = m;     % converge a Fs = Fc (= FC): no se usa como modelo aparte
    % Perfil con Fs fijado en unidades equivalentes (Fs = Fs_us * K), resto reajustado (Fc <= Fs)
    rej = [2.1 3 4 5 6 6.5 7 8]; ssrP = nan(size(rej)); parP = nan(numel(rej), 6);
    lb6 = [0.3 0 0.02 0 -20 -20]; ub6 = [10 10 0.6 15 20 20]; q0 = [m.K m.b m.tau m.Fc m.d];
    for i = 1:numel(rej)
        fsu = rej(i);
        f = @(q) residuoFs([q(1:4) max(0, fsu * q(1) - q(4)) q(5:6)], m.L, E, dt);
        q0(4) = min(q0(4), fsu * q0(1));
        [qi, si] = lsqnonlin(f, q0, lb6, ub6, o);
        [q2, s2] = fminsearch(@(q) sum(f(min(max(q, lb6), ub6)).^2), qi, optimset('MaxFunEvals', 1200, 'TolX', 1e-5, 'TolFun', 1e-6));
        if s2 < si, qi = min(max(q2, lb6), ub6); si = s2; end
        ssrP(i) = si; parP(i, :) = qi; q0 = qi;
        fprintf('  Fs = %.1f us: ssr %.1f, K %.2f b %.2f tau %.3f Fc %.2f (%.2f us)\n', fsu, si, qi(1), qi(2), qi(3), qi(4), qi(4) / qi(1));
    end
    V.perfilFs = struct('Fs_us', rej, 'ssr', ssrP, 'p', parP);
    q7 = parP(rej == 6.5, :);
    V.mod.FCs7 = struct('nombre', 'FCs7', 'K', q7(1), 'b', q7(2), 'tau', q7(3), 'Fc', q7(4), 'Fs', 6.5 * q7(1), ...
        'L', m.L, 'd', q7(5:6));
    fprintf('FCs: K %.3f b %.3f tau %.3f Fc %.2f (%.2f us) Fs %.2f (%.2f us) L %.2f ssr %.1f (FC: %.1f)\n', ...
        m.K, m.b, m.tau, m.Fc, m.Fc_us, m.Fs, m.Fs_us, m.L, m.ssr, 456.49);
end

function r = residuoFs(q, L, E, dt)
    m = struct('K', q(1), 'b', q(2), 'tau', q(3), 'Fc', q(4), 'Fs', q(4) + q(5), 'L', L);
    r = [];
    for j = 1:numel(E)
        X = simAbierto(m, q(5 + j), E(j).u, E(j).th0, E(j).w0, dt);
        r = [r; X(:, 2) - E(j).w]; %#ok<AGROW>
    end
end

% ============================================================== 1) validación cruzada sin salidas reservadas
function V = validacionCruzada(V, R)
    E = V.E; dt = 0.01;
    % u media del último 1 s de recentrado (entrada registrada antes de la ventana; no es salida)
    uRec = [0.2671, -3.2783];   % trama DOBLETE INICIO de P1 y P2 (u_media_rec_us)
    nombres = ["B", "FC"]; if isfield(V.mod, 'FCs7'), nombres(end + 1) = "FCs7"; end
    filas = {};
    for nm = nombres
        for par = [1 2; 2 1]'
            % parámetros ajustados SOLO con el piloto de ajuste
            m = ajusteSolo(V, R, nm, par(1));
            Ev = E(par(2)); k0 = find(Ev.post, 1); post = Ev.post;
            ws = smoothdata(Ev.w, 'sgolay', 11);
            est = struct('nombre', {}, 'd', {}, 'desde', {}, 'usa_salidas', {});
            est(end + 1) = struct('nombre', "pre (original)", 'd', dPre(m, Ev, dt), 'desde', 1, 'usa_salidas', "t<0");
            est(end + 1) = struct('nombre', "d=0 desde t=-2", 'd', 0, 'desde', 1, 'usa_salidas', "no");
            est(end + 1) = struct('nombre', "d=0 desde t=0", 'd', 0, 'desde', k0, 'usa_salidas', "solo theta0, omega0");
            est(end + 1) = struct('nombre', "d=-K*u_rec desde t=0", 'd', -m.K * uRec(par(2)), 'desde', k0, ...
                'usa_salidas', "solo theta0, omega0 (d de la u previa)");
            est(end + 1) = struct('nombre', "ORACULO (d con t>=0)", 'd', NaN, 'desde', k0, 'usa_salidas', "SI (solo referencia)");
            for e = est
                d = e.d; kk = e.desde:numel(Ev.t);
                if isnan(d)
                    d = fminbnd(@(d) sum((simAbierto(m, d, Ev.u(kk), Ev.th(kk(1)), ws(kk(1)), dt) * [0; 1] - Ev.w(kk)).^2), -20, 20);
                end
                X = simAbierto(m, d, Ev.u(kk), Ev.th(kk(1)), ws(kk(1)), dt);
                v = post(kk);
                filas{end + 1} = table(nm, E(par(1)).nombre, Ev.nombre, e.nombre, e.usa_salidas, d, ...
                    ajusteP(Ev.w(kk(v)), X(v, 2)), ajusteP(Ev.th(kk(v)), X(v, 1)), rmse(Ev.w(kk(v)) - X(v, 2)), ...
                    rmse(Ev.th(kk(v)) - X(v, 1)), 'VariableNames', {'modelo', 'ajustado_con', 'validado_en', ...
                    'estimacion_d', 'usa_salidas', 'd', 'fit_w', 'fit_th', 'rmse_w', 'rmse_th'}); %#ok<AGROW>
            end
        end
    end
    V.cv = vertcat(filas{:});
    disp(V.cv(:, [1 2 3 4 6 7 8 9 10]));
end

function m = ajusteSolo(V, R, nm, j)
    E = V.E;
    if nm == "FCs7"
        % Fs fijado en 6,5 us equivalentes; resto ajustado solo con el piloto j
        base = V.mod.FCs7; q0 = [base.K base.b base.tau base.Fc base.d(j)];
        lb = [0.3 0 0.02 0 -20]; ub = [10 10 0.6 15 20];
        o = optimoptions('lsqnonlin', 'Display', 'off', 'FiniteDifferenceStepSize', 1e-3, 'MaxFunctionEvaluations', 3000);
        f = @(q) residuoFs([q(1:4) max(0, 6.5 * q(1) - q(4)) q(5) q(5)], base.L, E(j), 0.01);
        q = lsqnonlin(f, q0, lb, ub, o);
        [q2, s2] = fminsearch(@(q) sum(f(min(max(q, lb), ub)).^2), q, optimset('MaxFunEvals', 1500, 'TolX', 1e-5, 'TolFun', 1e-6));
        if s2 < sum(f(q).^2), q = min(max(q2, lb), ub); end
        m = struct('nombre', 'FCs7', 'K', q(1), 'b', q(2), 'tau', q(3), 'Fc', q(4), 'Fs', 6.5 * q(1), 'L', base.L);
    else
        F = R.ajustes(strcmp({R.ajustes.modelo}, char(nm)) & [R.ajustes.conjunto] == E(j).nombre & [R.ajustes.con_retardo]);
        g = @(n) valorPar(F, n);
        m = struct('nombre', char(nm), 'K', g('K'), 'b', g('b'), 'tau', g('tau'), 'Fc', g('Fc'), 'Fs', g('Fc'), 'L', F.L);
        if isnan(m.tau), m.tau = 0; end
        if isnan(m.Fc), m.Fc = 0; m.Fs = 0; end
    end
end

function d = dPre(m, Ev, dt)
    v = Ev.pre;
    d = fminbnd(@(d) sum((simAbierto(m, d, Ev.u(v), Ev.th0, Ev.w0, dt) * [0; 1] - Ev.w(v)).^2), -20, 20);
end

% ============================================================== 3) lazo cerrado con el PID provisional
function V = lazoCerrado(V)
    raiz = fileparts(fileparts(mfilename('fullpath')));
    r03A = fullfile(fileparts(raiz), 'Prueba_03A_Punto_Operacion', 'datos');
    tr = {};
    L = [dir(fullfile(r03A, '20261125_210023_prueba03A*')); dir(fullfile(r03A, '20261126_*_rep*'))];
    L = L([L.isdir]);
    for k = 1:numel(L)
        [T, meta] = leer(fullfile(L(k).folder, L(k).name));
        pc = meta.parametros_control;
        c = struct('fw', "P03A", 'base1', pc.base1, 'base2', pc.base2, 'kp', pc.kp, 'ki', pc.ki, 'kd', pc.kd, ...
            'uLo', -pc.u_max, 'uHi', pc.u_max, 'ref', pc.ref_final, 'rampa', pc.rampa_ref);
        if c.kp == 0, c.kp = 1.75; c.ki = 0.25; c.kd = 1.75; end   % GAN 0 0 0 fijado al terminar cada prueba
        if c.uHi == 0, c.uLo = -20; c.uHi = 20; end
        nom = "P03A_" + string(regexp(L(k).name, '(rep\d_\w+|prueba03A)', 'match', 'once'));
        tr{end + 1} = tramo(T, ["CONTROL", "CONGELADO"], c, nom); %#ok<AGROW>
    end
    for j = 1:2
        [T, meta] = leer(fullfile(raiz, 'datos', char(V.E(j).carpeta)));
        p = meta.parametros;
        c = struct('fw', "P03B", 'base1', p.base1, 'base2', p.base2, 'kp', p.kp, 'ki', p.ki, 'kd', p.kd, ...
            'uLo', p.u_lo, 'uHi', p.u_hi, 'ref', p.ref_final, 'rampa', p.rampa_ref);
        if c.kp == 0   % el metadato final puede tener GAN 0 0 0 (fijado tras la prueba): usar las del ensayo
            c.kp = 1.75; c.ki = 0.25; c.kd = 1.75;
        end
        tr{end + 1} = tramo(T, "RECENTRADO", c, V.E(j).nombre + "_recentrado"); %#ok<AGROW>
        tr{end + 1} = tramo(T, "RECUPERACION", c, V.E(j).nombre + "_recuperacion"); %#ok<AGROW>
    end
    mods = string(fieldnames(V.mod))';
    res = {};
    for i = 1:numel(tr)
        t = tr{i};
        for nm = mods
            m = V.mod.(nm);
            S0 = simLazo(m, t, 0);
            dopt = fminbnd(@(d) rmse(simLazo(m, t, d).th - t.th), -12, 12);   % mejor caso (1 parámetro)
            S1 = simLazo(m, t, dopt);
            tr{i}.sim.(nm) = struct('d0', S0, 'dopt', S1, 'd', dopt);
            res{end + 1} = table(t.nombre, nm, rmse(S0.th - t.th), ajusteP(t.th, S0.th), rmse(S0.u - t.u), ...
                dopt, rmse(S1.th - t.th), ajusteP(t.th, S1.th), rmse(S1.u - t.u), t.uCongMed, S0.uCong, S1.uCong, ...
                t.tEntrada, S0.tEntrada, S1.tEntrada, 'VariableNames', {'tramo', 'modelo', 'rmse_th_d0', 'fit_th_d0', ...
                'rmse_u_d0', 'd_opt', 'rmse_th_dopt', 'fit_th_dopt', 'rmse_u_dopt', 'u_cong_med', 'u_cong_sim_d0', ...
                'u_cong_sim_dopt', 't_entrada_1grado_med', 't_entrada_sim_d0', 't_entrada_sim_dopt'}); %#ok<AGROW>
        end
    end
    V.lazo = tr; V.tabla_lazo = vertcat(res{:});
    disp(V.tabla_lazo(:, 1:9));
    disp(groupsummary(V.tabla_lazo, 'modelo', 'median', {'rmse_th_d0', 'fit_th_d0', 'rmse_th_dopt', 'fit_th_dopt', 'rmse_u_dopt'}));
end

function [T, meta] = leer(carpeta)
    f = fullfile(carpeta, 'datos.csv'); o = detectImportOptions(f, 'Delimiter', ',');
    o = setvartype(o, intersect(o.VariableNames, {'etapa', 'eventos', 'modo_txt', 'banderas_txt', 'seguridad_txt'}), 'string');
    T = readtable(f, o);
    if ~ismember('ang_h_deg', T.Properties.VariableNames), T.ang_h_deg = T.ang_rel_deg; end
    meta = jsondecode(fileread(fullfile(carpeta, 'metadatos.json')));
end

function t = tramo(T, modos, c, nombre)
    v = find(ismember(T.modo_txt, modos)); v = (v(1):v(end))';
    t.nombre = nombre; t.c = c; t.modo = T.modo_txt(v);
    t.tt = (T.t_us(v) - T.t_us(v(1))) * 1e-6;
    t.th = T.ang_h_deg(v); t.u = T.u_us(v); t.w = T.gx_dps_corr_pc(v);
    t.ws0 = smoothdata(T.gx_dps_corr_pc(max(1, v(1) - 10):v(1) + 10), 'sgolay', 11); t.ws0 = t.ws0(min(11, v(1)));
    t.u_prev = (T.pwm1_env_us(v(1) - 1) - T.pwm2_env_us(v(1) - 1) + 47) / 2;   % entrada efectiva previa
    kc = find(t.modo == "CONGELADO", 1);
    if isempty(kc), t.uCongMed = NaN; else, t.uCongMed = t.u(kc); end
    t.tEntrada = tEntrada(t.tt, t.th, c.ref);
end

function te = tEntrada(tt, th, ref)
    k = find(abs(th - ref) <= 1, 1); if isempty(k), te = NaN; else, te = tt(k); end
end

function S = simLazo(m, t, d)
    % Réplica de la lógica del firmware (P03A 1.x / P03B 2.0) en cada muestra de 10 ms:
    %   ref en rampa (5 °/s) desde el ángulo medido al entrar; e = ref - theta; u = Kp e + I - Kd omega;
    %   integración condicional; u acotada a [uLo, uHi]; CONGELADO: u = media del último 1 s.
    %   Planta: entrada efectiva ue = (PWM1 - PWM2 + 47)/2 = u + (base1 - base2 + 47)/2.
    dt = 0.01; c = t.c; P = preparar(m, dt); N = numel(t.tt);
    off = (c.base1 - c.base2 + 47) / 2;
    buf = repmat(t.u_prev, P.nL + 1, 1);
    x = [t.th(1); t.ws0]; if P.n == 3, x = [x; t.u_prev]; end
    refI = t.th(1); I = 0; hist = zeros(100, 1); nh = 0; ih = 0; uC = NaN;
    S.th = zeros(N, 1); S.u = S.th; S.w = S.th;
    for k = 1:N
        th = x(1); w = x(2); S.th(k) = th; S.w(k) = w;
        if t.modo(k) == "CONGELADO"
            if isnan(uC), uC = mean(hist(1:nh)); end
            u = uC;
        else
            paso_ = c.rampa * dt;
            if refI < c.ref, refI = min(c.ref, refI + paso_); elseif refI > c.ref, refI = max(c.ref, refI - paso_); end
            e = refI - th; uP = c.kp * e; uD = -c.kd * w; uPr = uP + I + uD; dI = c.ki * e * dt;
            if c.fw == "P03A"
                sat = abs(uPr) > c.uHi;
                if ~sat || (dI > 0) ~= (uPr > 0), I = min(max(I + dI, c.uLo), c.uHi); end
            else
                if ~((uPr > c.uHi && dI > 0) || (uPr < c.uLo && dI < 0)), I = min(max(I + dI, c.uLo), c.uHi); end
            end
            u = min(max(uP + I + uD, c.uLo), c.uHi);
            ih = mod(ih, 100) + 1; hist(ih) = u; nh = min(nh + 1, 100);
        end
        S.u(k) = u;
        buf = [buf(2:end); u + off];
        x = paso(P, x, buf(1), d);
    end
    S.uCong = uC; S.tEntrada = tEntrada(t.tt, S.th, c.ref);
end

% ============================================================== 4) márgenes y polos
function V = margenes(V)
    s = tf('s'); C = 1.75 + 0.25 / s + 1.75 * s;      % u = -(Kp + Ki/s + Kd s) theta  (r = 0)
    mods = string(fieldnames(V.mod))';
    filas = {};
    for nm = mods
        m = V.mod.(nm);
        G = m.K / (s * (s + m.b)); if m.tau > 0, G = G / (m.tau * s + 1); end
        G.InputDelay = m.L;
        for kg = [0.75 1 1.5 1.9]
            for dL = [0 0.05]
                Gk = kg * G; Gk.InputDelay = m.L + dL;
                Lp = C * Gk;
                [Gm, Pm, Wcg, Wcp] = margin(Lp);
                Gp = pade(Gk, 4); T = feedback(C * Gp, 1); p = pole(T);
                p = p(abs(real(p)) < 30);                         % fuera los polos rápidos de Padé
                [~, i] = max(real(p)); pd = p(i);
                filas{end + 1} = table(nm, kg, m.L + dL, 20 * log10(Gm), Pm, Wcg, Wcp, real(pd), abs(imag(pd)), ...
                    -real(pd) / abs(pd), string(mat2str(round(p.', 2))), 'VariableNames', {'modelo', 'factor_K', 'L_s', ...
                    'MG_dB', 'MF_grados', 'w_180', 'w_cruce', 'Re_dom', 'Im_dom', 'zeta_dom', 'polos_lento'}); %#ok<AGROW>
            end
        end
        V.G.(nm) = G;
    end
    V.C = C; V.tabla_margenes = vertcat(filas{:});
    disp(V.tabla_margenes(:, 1:10));
end

% ============================================================== 6) dobletes candidatos
function V = dobletes(V)
    mods = string(fieldnames(V.mod))'; dt = 0.01; filas = {};
    for nm = mods
        m = V.mod.(nm);
        for A = [8 11 14], for T = [0.5 0.7 1.0], for o = [1 -1], for d = [-3 0 3]
            n = round(T / dt); u = [zeros(50, 1); o * A * ones(n, 1); -o * A * ones(n, 1); zeros(500, 1)];
            X = simAbierto(m, d, u, 0, 0, dt);
            v = 51:numel(u); e = X(v, 1);
            [~, i] = max(abs(e));
            filas{end + 1} = table(nm, A, T, o, d, max(abs(e)), e(i), e(end), 'VariableNames', ...
                {'modelo', 'A_us', 'T_s', 'orden', 'd', 'exc_max', 'exc_signo', 'resid_fin'}); %#ok<AGROW>
        end, end, end, end
    end
    V.tabla_dobletes = vertcat(filas{:});
    % Comprobación con lo medido (P1: A8 T1 PN -> 7,97°; P2: A8 T0,5 PN -> 2,28°)
    for nm = mods
        m = V.mod.(nm);
        for j = 1:2
            E = V.E(j); X = simAbierto(m, m.d(j), E.u, E.th0, E.w0, dt);
            fprintf('%s %s: excursión simulada %.2f (medida %.2f)\n', nm, E.nombre, max(abs(X(E.post, 1) - X(find(E.post, 1), 1))), ...
                max(abs(E.th(E.post) - E.th(find(E.post, 1)))));
        end
    end
    T = V.tabla_dobletes;
    disp(unstack(T(T.d == 0 & T.orden == -1, {'modelo', 'A_us', 'T_s', 'exc_max'}), 'exc_max', 'modelo'));
end

% ============================================================== figuras
function V = figuras(V, dirFig)
    close(findall(0, 'Type', 'figure', '-regexp', 'Name', '^ID_rev_'));
    col = struct('B', [0 0.45 0.74], 'FC', [0.93 0.69 0.13], 'FCs', [0.64 0.08 0.18], 'FCs7', [0.47 0.67 0.19]);
    mods = string(fieldnames(V.mod))';
    % --- lazo cerrado: theta medido frente a simulado (d = 0 continuo; d óptimo discontinuo)
    f = figure('Name', 'ID_rev_lazo_cerrado', 'NumberTitle', 'off', 'Color', 'w', 'Position', [30 30 1400 860]);
    tl = tiledlayout(f, 3, 4, 'TileSpacing', 'compact');
    title(tl, '[C] Lazo cerrado con el PID provisional: \theta medido (negro) y simulado (continuo: d = 0; discontinuo: d óptimo)');
    for i = 1:numel(V.lazo)
        t = V.lazo{i}; ax = nexttile(tl); plot(ax, t.tt, t.th, 'k', 'LineWidth', 1.2); hold(ax, 'on');
        for nm = mods
            plot(ax, t.tt, t.sim.(nm).d0.th, '-', 'Color', col.(nm));
            plot(ax, t.tt, t.sim.(nm).dopt.th, '--', 'Color', col.(nm));
        end
        kc = find(t.modo == "CONGELADO", 1); if ~isempty(kc), xline(ax, t.tt(kc), ':', 'congelado'); end
        grid(ax, 'on'); title(ax, strrep(t.nombre, '_', '\_'), 'FontSize', 8); ylabel(ax, '\theta [°]');
    end
    ax = nexttile(tl); hold(ax, 'on'); plot(ax, nan, nan, 'k', 'DisplayName', 'medido');
    for nm = mods, plot(ax, nan, nan, 'Color', col.(nm), 'DisplayName', nm); end
    legend(ax, 'Location', 'west'); axis(ax, 'off');
    guardar(f, dirFig);
    % --- márgenes: Bode del lazo y polos en lazo cerrado
    f = figure('Name', 'ID_rev_margenes', 'NumberTitle', 'off', 'Color', 'w', 'Position', [60 60 1300 620]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, '[C] Lazo L(s) = (1,75 + 0,25/s + 1,75 s)\cdotG(s) (factor de K = 1)');
    w = logspace(-1, 1.6, 400); axm = nexttile(tl, 1); axf = nexttile(tl, 3); axp = nexttile(tl, [2 1]);
    hold([axm axf axp], 'on');
    for nm = mods
        Lp = V.C * V.G.(nm); [mg, ph] = bode(Lp, w); mg = squeeze(mg); ph = squeeze(ph);
        ph = ph - 360 * round((ph(end) + 180) / 360);
        T = V.tabla_margenes(V.tabla_margenes.modelo == nm & V.tabla_margenes.factor_K == 1 & abs(V.tabla_margenes.L_s - V.mod.(nm).L) < 1e-9, :);
        semilogx(axm, w, 20 * log10(mg), 'Color', col.(nm), 'DisplayName', sprintf('%s: MF %.0f°, MG %.1f dB', nm, T.MF_grados, T.MG_dB));
        semilogx(axf, w, ph, 'Color', col.(nm));
        for kg = [0.75 1 1.5 1.9]
            Gk = kg * V.G.(nm); p = pole(feedback(V.C * pade(Gk, 4), 1)); p = p(abs(real(p)) < 30);
            plot(axp, real(p), imag(p), 'x', 'Color', col.(nm), 'MarkerSize', 4 + 3 * kg, 'HandleVisibility', 'off');
        end
    end
    set([axm axf], 'XScale', 'log'); grid([axm axf axp], 'on'); yline(axm, 0, 'k:'); yline(axf, -180, 'k:');
    ylabel(axm, '|L| [dB]'); ylabel(axf, 'fase [°]'); xlabel(axf, '\omega [rad/s]'); legend(axm, 'Location', 'southwest');
    xline(axp, 0, 'k'); xlabel(axp, 'Re'); ylabel(axp, 'Im');
    title(axp, 'Polos en lazo cerrado (Padé 4), factor de K 0,75 / 1 / 1,5 / 1,9 (marcas mayores)');
    guardar(f, dirFig);
    % --- dobletes: excursión prevista
    f = figure('Name', 'ID_rev_dobletes', 'NumberTitle', 'off', 'Color', 'w', 'Position', [90 90 1300 480]);
    tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
    title(tl, '[S] Excursión máxima prevista de dobletes desde el reposo (barras: d de -3 a +3 °/s^2); límite 8°');
    T = V.tabla_dobletes; Ts = [0.5 0.7 1.0];
    for iT = 1:3
        ax = nexttile(tl); hold(ax, 'on');
        for nm = mods
            for o = [1 -1]
                sel = T.modelo == nm & T.T_s == Ts(iT) & T.orden == o;
                A = unique(T.A_us(sel)); lo = zeros(size(A)); hi = lo; c0 = lo;
                for a = 1:numel(A)
                    x = T.exc_max(sel & T.A_us == A(a)); lo(a) = min(x); hi(a) = max(x); c0(a) = T.exc_max(sel & T.A_us == A(a) & T.d == 0);
                end
                dx = 0.25 * (o > 0) - 0.25 * (o < 0) + 0.08 * (find(mods == nm) - 2);
                errorbar(ax, A + dx, c0, c0 - lo, hi - c0, 'o-', 'Color', col.(nm), ...
                    'MarkerFaceColor', col.(nm) * (o > 0) + [1 1 1] * (o < 0), 'DisplayName', sprintf('%s %s', nm, ordenTxt(o)));
            end
        end
        yline(ax, 8, 'r--', 'HandleVisibility', 'off'); yline(ax, 6, 'r:', 'HandleVisibility', 'off');
        if iT == 3, plot(ax, 8, 7.97, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'DisplayName', 'P1 medido (PN)'); end
        if iT == 1, plot(ax, 8, 2.28, 'kp', 'MarkerSize', 12, 'MarkerFaceColor', 'k', 'DisplayName', 'P2 medido (PN)'); end
        grid(ax, 'on'); xlabel(ax, 'A [\mus]'); ylabel(ax, 'max |\theta - \theta_0| [°]'); title(ax, sprintf('T = %.1f s', Ts(iT)));
        legend(ax, 'Location', 'northwest', 'FontSize', 7); xlim(ax, [6.5 15.5]);
    end
    guardar(f, dirFig);
end

function s = ordenTxt(o), if o > 0, s = 'PN'; else, s = 'NP'; end, end

function guardar(f, dirFig)
    savefig(f, fullfile(dirFig, [f.Name '.fig'])); exportgraphics(f, fullfile(dirFig, [f.Name '.png']), 'Resolution', 110);
end

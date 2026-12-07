function R = ID_P03B(etapa, opciones)
%ID_P03B  Identificación preliminar de la planta (Twin-Rotor 1 GDL) con los datos de P03B y P03A.
%
%   R = ID_P03B("ajuste")      ajustes por error de salida (pilotos 1, 2 y conjunto) -> resultados/ID_ajustes.mat
%   R = ID_P03B("validacion")  validación cruzada, perfiles, procest, predicción a horizonte (P03A y lazo cerrado)
%   R = ID_P03B("figuras")     figuras (ID_*) y tablas de texto
%   R = ID_P03B("todo")
%
%   Entrada:  u = (PWM1_env - PWM2_env + 47)/2  [us]  (= u del firmware con base 1079/1126; con la
%             base 1075/1130 de P03A equivale a u_P03A - 4).  Salida principal: Gx corregido [°/s].
%   Ecuaciones (theta en grados, t en s; d = par constante desconocido por ensayo, en °/s²):
%     A : theta'' = K u(t-L) + d                                    G(s) = K e^{-Ls} / s^2
%     B : theta'' = K u(t-L) - b theta' + d                         G(s) = K e^{-Ls} / (s (s+b))
%     Bk: theta'' = K u(t-L) - b theta' - k theta + d               G(s) = K e^{-Ls} / (s^2 + b s + k)
%     C : tau xa' = u(t-L) - xa ; theta'' = K xa - b theta' + d     G(s) = K e^{-Ls} / ((tau s+1) s (s+b))
%     FB: B con fricción de Coulomb  - Fc sign(theta'), adherencia si theta'=0 y |K u + d| <= Fc
%     FC: C con fricción de Coulomb (misma regla de adherencia, con K xa)
%   Ajuste: lsqnonlin sobre e = omega_sim - Gx (error de salida, sin derivar Gx); L en rejilla
%   0:0.01:0.15 s (L = 0 es la variante "sin retardo"). theta solo se usa para comprobar coherencia.
%   No modifica datos. Funciones en vez de scripts; figuras con prefijo ID_ (solo se cierran las propias).

    arguments
        etapa (1,1) string {mustBeMember(etapa, ["ajuste", "validacion", "figuras", "todo"])} = "todo"
        opciones.salida (1,:) char = fileparts(mfilename('fullpath'))
        opciones.solo string = strings(0)      % etapa "ajuste": limitar a estos modelos y fusionar con lo guardado
    end
    dirRes = fullfile(opciones.salida, 'resultados'); dirFig = fullfile(opciones.salida, 'figuras');
    if ~isfolder(dirRes), mkdir(dirRes); end
    if ~isfolder(dirFig), mkdir(dirFig); end
    archivo = fullfile(dirRes, 'ID_resultados.mat');
    if etapa == "todo"
        ID_P03B("ajuste", salida=opciones.salida); ID_P03B("validacion", salida=opciones.salida);
        R = ID_P03B("figuras", salida=opciones.salida); return
    end
    if etapa == "ajuste"
        R = struct();
        if ~isempty(opciones.solo) && isfile(archivo), R = load(archivo); end
        R.fecha = string(datetime('now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
        R.E = cargarPilotos();
        R.modelos = definirModelos();
        R.Lrejilla = 0:0.01:0.15; LrejFric = 0:0.02:0.14;
        conj = {1, 2, [1 2]}; nomConj = ["P1", "P2", "P1+P2"];
        if ~isfield(R, 'ajustes'), R.ajustes = struct([]); end
        for im = 1:numel(R.modelos)
            if ~isempty(opciones.solo) && ~ismember(R.modelos(im).nombre, opciones.solo), continue, end
            if ~isempty(R.ajustes), R.ajustes(strcmp({R.ajustes.modelo}, R.modelos(im).nombre)) = []; end
            Lr = R.Lrejilla; if strcmp(R.modelos(im).tipo, 'fric'), Lr = LrejFric; end
            for ic = 1:3
                for conL = [false true]
                    F = ajustar(R.modelos(im), R.E(conj{ic}), Lr, conL);
                    F.conjunto = nomConj(ic); F.idx = conj{ic}; F.con_retardo = conL;
                    if isempty(R.ajustes), R.ajustes = F; else, R.ajustes(end + 1) = F; end
                    fprintf('%-3s %-6s L%s: L=%.2f p=%s ssr=%.4g\n', R.modelos(im).nombre, nomConj(ic), ...
                        string(conL), F.L, mat2str(F.p', 4), F.ssr);
                end
            end
        end
        save(archivo, '-struct', 'R');
        return
    end
    R = load(archivo);
    if etapa == "validacion"
        R = validacion(R);
        save(archivo, '-struct', 'R');
        return
    end
    R = figurasYTablas(R, dirFig, dirRes);
    save(archivo, '-struct', 'R');
end

% ======================================================================== datos
function E = cargarPilotos()
    raiz = fileparts(fileparts(mfilename('fullpath')));
    c = {'20261126_162405_piloto1_A08_T1000_PN', 'P1'; '20261126_170042_piloto2_A08_T500_PN', 'P2'};
    for j = 1:2
        T = leerCsv(fullfile(raiz, 'datos', c{j, 1}));
        m = T.modo_txt;
        iB = find(m == "BASE_REPOSO"); iD = find(m == "DOBLETE_1", 1); iO = find(m == "OBSERVACION");
        k0 = iB(1) + 100; kf = iO(end);                       % 1 s después de entrar en la base (xa ~ 0)
        Ej = ventana(T, k0, kf, iD, c{j, 2}, c{j, 1});
        Ej.completo = registro(T, ["RECENTRADO", "RECUPERACION"]);
        E(j) = Ej; %#ok<AGROW>
    end
end

function T = leerCsv(carpeta)
    f = fullfile(carpeta, 'datos.csv');
    o = detectImportOptions(f, 'Delimiter', ',');
    o = setvartype(o, intersect(o.VariableNames, {'etapa', 'eventos', 'modo_txt', 'banderas_txt', 'seguridad_txt'}), 'string');
    T = readtable(f, o);
    if ~ismember('ang_h_deg', T.Properties.VariableNames), T.ang_h_deg = T.ang_rel_deg; end   % P03A
end

function E = ventana(T, k0, kf, kD, nombre, carpeta)
    v = (k0:kf)';
    t = (T.t_us(v) - T.t_us(kD)) * 1e-6;
    E.nombre = string(nombre); E.carpeta = string(carpeta); E.dt = 0.01;
    E.t = t; E.u = (T.pwm1_env_us(v) - T.pwm2_env_us(v) + 47) / 2;
    E.w = T.gx_dps_corr_pc(v); E.th = T.ang_h_deg(v); E.modo = T.modo_txt(v);
    ws = smoothdata(E.w, 'sgolay', 11); E.w0 = ws(1); E.th0 = E.th(1);
    E.pre = t < 0; E.post = t >= 0;
end

function C = registro(T, modos)
    % Tramos contiguos de los modos indicados (lazo cerrado o u congelada) para predicción a horizonte
    C.t = (T.t_us - T.t_us(1)) * 1e-6; C.u = (T.pwm1_env_us - T.pwm2_env_us + 47) / 2;
    C.w = T.gx_dps_corr_pc; C.th = T.ang_h_deg; C.ws = smoothdata(C.w, 'sgolay', 11);
    C.valido = ismember(T.modo_txt, modos) & T.pwm1_env_us > 1000 & T.pwm2_env_us > 1000;
end

% ======================================================================== modelos
function M = definirModelos()
    M = struct('nombre', {}, 'tipo', {}, 'pn', {}, 'lb', {}, 'ub', {}, 'p0', {});
    M(end + 1) = struct('nombre', 'A', 'tipo', 'lin', 'pn', {{'K'}}, 'lb', 0.05, 'ub', 20, 'p0', {{1, 2, 3}});
    M(end + 1) = struct('nombre', 'B', 'tipo', 'lin', 'pn', {{'K', 'b'}}, 'lb', [0.05 0], 'ub', [20 20], ...
        'p0', {{[1 0.5], [2 1.5], [3 3]}});
    M(end + 1) = struct('nombre', 'Bk', 'tipo', 'lin', 'pn', {{'K', 'b', 'k'}}, 'lb', [0.05 0 -20], 'ub', [20 20 60], ...
        'p0', {{[1 0.5 0], [2 1.5 5], [2 1 20]}});
    M(end + 1) = struct('nombre', 'C', 'tipo', 'lin', 'pn', {{'K', 'b', 'tau'}}, 'lb', [0.05 0 0.005], 'ub', [20 20 1], ...
        'p0', {{[1.5 0.5 0.05], [2.5 1.2 0.2], [4 2 0.4]}});
    M(end + 1) = struct('nombre', 'FB', 'tipo', 'fric', 'pn', {{'K', 'b', 'Fc'}}, 'lb', [0.05 0 0], 'ub', [20 20 15], ...
        'p0', {{[1.2 0.5 1], [2 1 2], [3 0.5 4]}});
    M(end + 1) = struct('nombre', 'FC', 'tipo', 'fric', 'pn', {{'K', 'b', 'tau', 'Fc'}}, 'lb', [0.05 0 0.005 0], ...
        'ub', [20 20 1 15], 'p0', {{[1.5 0.5 0.05 1], [2.5 1.2 0.2 1.8], [3.5 1.5 0.3 3]}});
end

function mod = preparar(m, p, dt)
    mod.lin = strcmp(m.tipo, 'lin'); mod.dt = dt; mod.nombre = m.nombre;
    K = p(1); b = 0; if numel(p) > 1, b = p(2); end
    switch m.nombre
        case 'A',  Ac = [0 1; 0 0]; Bc = [0 0; K 1];
        case 'B',  Ac = [0 1; 0 -b]; Bc = [0 0; K 1];
        case 'Bk', Ac = [0 1; -p(3) -b]; Bc = [0 0; K 1];
        case 'C',  Ac = [0 1 0; 0 -b K; 0 0 -1 / p(3)]; Bc = [0 0; 0 1; 1 / p(3) 0];
        case 'FB', mod.K = K; mod.b = b; mod.tau = 0; mod.Fc = p(3);
        case 'FC', mod.K = K; mod.b = b; mod.tau = p(3); mod.Fc = p(4);
    end
    if mod.lin
        n = size(Ac, 1);
        Mx = expm([Ac Bc; zeros(2, n + 2)] * dt);
        mod.Ad = Mx(1:n, 1:n); mod.Bd = Mx(1:n, n + 1:end); mod.n = n;
    else
        mod.n = 2 + (mod.tau > 0);
    end
end

function ud = retrasar(u, L, dt)
    n = round(L / dt);
    ud = [repmat(u(1), n, 1); u(1:end - n)];
end

function X = simTramo(mod, d, ud, x0)
    % Estados: [theta; omega] (+ xa en C/FC). Entrada ZOH entre muestras.
    N = numel(ud); X = zeros(N, mod.n); x = x0(:);
    if mod.lin
        Ad = mod.Ad; Bd = mod.Bd;
        for k = 1:N
            X(k, :) = x';
            x = Ad * x + Bd * [ud(k); d];
        end
        return
    end
    sub = 5; h = mod.dt / sub; K = mod.K; b = mod.b; Fc = mod.Fc; tau = mod.tau;
    th = x(1); w = x(2); xa = 0; if tau > 0, xa = x(3); ea = 1 - exp(-h / tau); end
    for k = 1:N
        if tau > 0, X(k, :) = [th w xa]; else, X(k, :) = [th w]; end
        for q = 1:sub
            if tau > 0, xa = xa + ea * (ud(k) - xa); f = K * xa + d; else, f = K * ud(k) + d; end
            if w == 0 && abs(f) <= Fc, continue, end            % adherencia
            s = sign(w); if s == 0, s = sign(f); end
            wn = w + h * (f - b * w - Fc * s);
            if w ~= 0 && sign(wn) ~= sign(w), wn = 0; end       % la fricción no invierte el movimiento
            th = th + h * (w + wn) / 2; w = wn;
        end
    end
end

function x0 = estadoInicial(mod, E, ud)
    x0 = [E.th0; E.w0];
    if mod.n == 3, x0 = [x0; ud(1)]; end
end

function [X, ud] = simVentana(m, p, d, L, E)
    mod = preparar(m, p, E.dt);
    ud = retrasar(E.u, L, E.dt);
    X = simTramo(mod, d, ud, estadoInicial(mod, E, ud));
end

% ======================================================================== ajuste
function F = ajustar(m, E, Lrej, conL)
    if ~conL, Lrej = 0; end
    J = numel(E); np = numel(m.lb);
    lb = [m.lb, -20 * ones(1, J)]; ub = [m.ub, 20 * ones(1, J)];
    o = optimoptions('lsqnonlin', 'Display', 'off', 'MaxFunctionEvaluations', 4000, 'MaxIterations', 400, ...
        'FunctionTolerance', 1e-10, 'StepTolerance', 1e-9);
    if strcmp(m.tipo, 'fric'), o = optimoptions(o, 'FiniteDifferenceStepSize', 1e-3); end
    mejor = struct('ssr', inf); perfilL = nan(size(Lrej)); qPrev = [];
    for iL = 1:numel(Lrej)
        L = Lrej(iL);
        inicios = cellfun(@(p) [p, zeros(1, J)], m.p0, 'UniformOutput', false);
        if ~isempty(qPrev)                                          % continuación en L
            if strcmp(m.tipo, 'fric'), inicios = {qPrev}; else, inicios = [{qPrev}, inicios(2)]; end
        end
        bestL = struct('ssr', inf);
        for s = 1:numel(inicios)
            f = @(q) residuo(m, q(1:np), q(np + 1:end), L, E);
            try
                [q, ssr, ~, ~, ~, ~, Jac] = lsqnonlin(f, inicios{s}, lb, ub, o);
            catch err
                fprintf('  aviso: arranque %d de %s con L=%.2f falló: %s\n', s, m.nombre, L, err.message);
                continue
            end
            if ssr < bestL.ssr, bestL = struct('ssr', ssr, 'q', q, 'Jac', Jac); end
        end
        perfilL(iL) = bestL.ssr; qPrev = bestL.q;
        if bestL.ssr < mejor.ssr, mejor = bestL; mejor.L = L; end
    end
    F.refinado = false;
    if strcmp(m.tipo, 'fric')
        % El coste con adherencia no es suave: refinamiento sin derivadas en el L óptimo
        % (Nelder-Mead sobre parámetros acotados por proyección) y nuevo jacobiano en el resultado.
        cl = @(q) min(max(q, lb), ub);
        fs = @(q) sum(residuo(m, subv(cl(q), 1:np), subv(cl(q), np + 1:np + J), mejor.L, E).^2);
        [q2, ssr2] = fminsearch(fs, mejor.q, optimset('MaxFunEvals', 2500, 'MaxIter', 2500, 'TolX', 1e-5, 'TolFun', 1e-6));
        q2 = cl(q2);
        if ssr2 < mejor.ssr
            [q3, ssr3, ~, ~, ~, ~, Jac3] = lsqnonlin(@(q) residuo(m, q(1:np), q(np + 1:end), mejor.L, E), q2, lb, ub, o);
            if ssr3 <= ssr2, mejor.q = q3; mejor.ssr = ssr3; mejor.Jac = Jac3;
            else, mejor.q = q2; mejor.ssr = ssr2; mejor.Jac = jacobianoNum(m, q2, np, mejor.L, E); end
            F.refinado = true;
        end
    end
    q = mejor.q; F.modelo = m.nombre; F.pn = m.pn; F.p = q(1:np)'; F.d = q(np + 1:end)'; F.L = mejor.L;
    F.ssr = mejor.ssr; F.perfilL = perfilL; F.Lrej = Lrej;
    r = residuo(m, F.p, F.d, F.L, E); N = numel(r); nq = numel(q);
    F.N = N; F.s2 = F.ssr / (N - nq);
    rho = sum(r(1:end - 1) .* r(2:end)) / sum(r.^2);            % autocorrelación de orden 1 del residuo
    F.rho1 = rho; F.inflado = sqrt((1 + rho) / max(1 - rho, 1e-3));
    Jm = full(mejor.Jac);
    C = F.s2 * pinv(Jm' * Jm);
    F.cov = C; F.se = sqrt(diag(C))'; F.se_inflado = F.se * F.inflado;
    D = sqrt(diag(C)); F.corr = C ./ (D * D');
    F.cond = cond(Jm' * Jm);
    F.metricas = metricasAjuste(m, F, E);
end

function v = subv(x, i), v = x(i); end

function Jm = jacobianoNum(m, q, np, L, E)
    r0 = residuo(m, q(1:np), q(np + 1:end), L, E); Jm = zeros(numel(r0), numel(q));
    for i = 1:numel(q)
        h = 1e-3 * max(abs(q(i)), 1); qi = q; qi(i) = qi(i) + h;
        Jm(:, i) = (residuo(m, qi(1:np), qi(np + 1:end), L, E) - r0) / h;
    end
end

function r = residuo(m, p, d, L, E)
    r = [];
    for j = 1:numel(E)
        X = simVentana(m, p, d(j), L, E(j));
        r = [r; X(:, 2) - E(j).w]; %#ok<AGROW>
    end
end

function S = metricasAjuste(m, F, E)
    S = struct('exp', {}, 'fit_w_post', {}, 'fit_th_post', {}, 'rmse_w_post', {}, 'rmse_th_post', {}, ...
        'fit_w_todo', {}, 'rmse_w_todo', {});
    for j = 1:numel(E)
        X = simVentana(m, F.p, F.d(j), F.L, E(j));
        S(j) = metricas(E(j), X);
    end
end

function S = metricas(E, X)
    v = E.post; a = true(size(E.t));
    S.exp = E.nombre;
    S.fit_w_post = ajusteP(E.w(v), X(v, 2)); S.fit_th_post = ajusteP(E.th(v), X(v, 1));
    S.rmse_w_post = rmse(E.w(v) - X(v, 2)); S.rmse_th_post = rmse(E.th(v) - X(v, 1));
    S.fit_w_todo = ajusteP(E.w(a), X(a, 2)); S.rmse_w_todo = rmse(E.w(a) - X(a, 2));
end

function f = ajusteP(y, yh), f = 100 * (1 - norm(y - yh) / norm(y - mean(y))); end
function r = rmse(e), r = sqrt(mean(e.^2)); end

% ======================================================================== validación
function R = validacion(R)
    E = R.E; M = R.modelos;
    % 1) Validación cruzada P1 -> P2 y P2 -> P1: parámetros del otro piloto; solo se estima d con t < 0
    R.cruzada = struct('modelo', {}, 'con_retardo', {}, 'de', {}, 'a', {}, 'L', {}, 'p', {}, 'd', {}, 'met', {});
    for im = 1:numel(M)
        for conL = [false true]
            for par = [1 2; 2 1]'
                F = buscar(R, M(im).nombre, E(par(1)).nombre, conL);
                Ev = E(par(2));
                d = estimarD(M(im), F.p, F.L, Ev);
                X = simVentana(M(im), F.p, d, F.L, Ev);
                R.cruzada(end + 1) = struct('modelo', M(im).nombre, 'con_retardo', conL, 'de', E(par(1)).nombre, ...
                    'a', Ev.nombre, 'L', F.L, 'p', F.p, 'd', d, 'met', metricas(Ev, X));
            end
        end
    end
    % 2) Perfiles del ajuste conjunto: tau (C, FC) con L libre en rejilla gruesa
    % (L fijo en el óptimo conjunto de cada modelo; el perfil de L se obtiene en el propio ajuste)
    R.perfilTau = struct();
    rejTau = [0.01 0.02 0.04 0.06 0.08 0.10 0.13 0.16 0.20 0.25 0.30 0.40 0.50];
    for nm = ["C", "FC"]
        m = M(strcmp({M.nombre}, nm)); it = find(strcmp(m.pn, 'tau'));
        F0 = buscar(R, nm, "P1+P2", true);
        ssr = nan(size(rejTau)); pars = nan(numel(rejTau), numel(m.lb));
        for k = 1:numel(rejTau)
            mf = m; mf.lb(it) = rejTau(k) * (1 - 1e-9); mf.ub(it) = rejTau(k) * (1 + 1e-9);
            mf.p0 = {setElem(F0.p', it, rejTau(k))};
            F = ajustar(mf, E, F0.L, true);
            ssr(k) = F.ssr; pars(k, :) = F.p;
        end
        R.perfilTau.(nm) = struct('tau', rejTau, 'ssr', ssr, 'p', pars, 'L', F0.L);
        fprintf('perfil tau %s (L=%.2f): %s\n', nm, F0.L, mat2str(ssr ./ min(ssr), 4));
    end
    % 3) Contraste independiente con procest (System Identification): omega/u
    R.procest = struct();
    try
        dat = [];
        for j = 1:2
            dj = iddata(E(j).w, E(j).u, E(j).dt, 'ExperimentName', char(E(j).nombre));
            if isempty(dat), dat = dj; else, dat = merge(dat, dj); end
        end
        op = procestOptions('InitialCondition', 'estimate', 'InputOffset', [0; 0]);
        try
            op = procestOptions('InitialCondition', 'estimate', 'InputOffset', 'estimate');
        catch
        end
        for ty = ["P1D", "P2D"]
            sys = procest(dat, char(ty), op);
            R.procest.(ty) = struct('sys', sys, 'fit', sys.Report.Fit.FitPercent, 'Kp', sys.Kp, 'Tp1', sys.Tp1, ...
                'Tp2', getfieldOr(sys, 'Tp2'), 'Td', sys.Td);
            fprintf('procest %s: Kp %.3f Tp1 %.3f Tp2 %.3f Td %.3f fit %.1f\n', ty, sys.Kp, sys.Tp1, ...
                getfieldOr(sys, 'Tp2'), sys.Td, sys.Report.Fit.FitPercent);
        end
    catch err
        R.procest.error = string(err.message); fprintf('procest: %s\n', err.message);
    end
    % 4) Predicción a horizonte H (0,5 s) en datos no usados para ajustar
    R.prediccion = prediccionHorizonte(R, 0.5);
end

function p = setElem(p, i, v), p(i) = v; end
function v = getfieldOr(s, f)
    try, v = s.(f); catch, v = NaN; end
    if isempty(v), v = NaN; end
end

function F = buscar(R, nombre, conjunto, conL)
    k = find(strcmp({R.ajustes.modelo}, nombre) & [R.ajustes.conjunto] == conjunto & [R.ajustes.con_retardo] == conL, 1);
    F = R.ajustes(k);
end

function d = estimarD(m, p, L, E)
    % Solo con la parte previa al doblete (t < 0): no se usan los datos que se van a predecir
    Epre = E; v = E.pre;
    Epre.t = E.t(v); Epre.u = E.u(v); Epre.w = E.w(v); Epre.th = E.th(v); Epre.modo = E.modo(v);
    o = optimoptions('lsqnonlin', 'Display', 'off');
    if strcmp(m.tipo, 'fric'), o = optimoptions(o, 'FiniteDifferenceStepSize', 1e-3); end
    d = lsqnonlin(@(d) colW(m, p, d, L, Epre), 0, -20, 20, o);
end

function r = colW(m, p, d, L, E)
    X = simVentana(m, p, d, L, E); r = X(:, 2) - E.w;
end

function P = prediccionHorizonte(R, H)
    % Registros: P03A (F1 del 25/11 y 6 repeticiones: CONTROL + CONGELADO), y los tramos en lazo
    % cerrado de los pilotos (RECENTRADO, RECUPERACION). Parámetros del ajuste conjunto P1+P2 con
    % retardo. d se estima por registro (1 parámetro) minimizando el error de predicción.
    raiz03A = fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))), 'Prueba_03A_Punto_Operacion', 'datos');
    regs = {};
    T = leerCsv(fullfile(raiz03A, '20261125_210023_prueba03A'));
    regs{end + 1} = struct('nombre', "P03A_F1", 'C', registro(T, ["BASE_PRE", "PERTURBACION", "BASE_OBS"]));
    regs{end + 1} = struct('nombre', "P03A_F2_25nov", 'C', registro(T, ["CONTROL", "CONGELADO"]));
    L = dir(fullfile(raiz03A, '20261126_*_rep*'));
    for k = 1:numel(L)
        T = leerCsv(fullfile(L(k).folder, L(k).name));
        regs{end + 1} = struct('nombre', "P03A_" + string(regexp(L(k).name, 'rep\d_\w+', 'match', 'once')), ...
            'C', registro(T, ["CONTROL", "CONGELADO"])); %#ok<AGROW>
    end
    for j = 1:2
        regs{end + 1} = struct('nombre', R.E(j).nombre + "_lazo_cerrado", 'C', R.E(j).completo); %#ok<AGROW>
    end
    nH = round(H / 0.01);
    P = struct('registro', {}, 'modelo', {}, 'n', {}, 'rmse_w', {}, 'rmse_th', {}, 'rmse_w_base', {}, ...
        'rmse_th_base', {}, 'mejora_w', {}, 'mejora_th', {}, 'd', {});
    for ir = 1:numel(regs)
        C = regs{ir}.C;
        ini = inicios(C.valido, nH);
        if isempty(ini), continue, end
        % Predictor de referencia: velocidad constante
        thB = C.th(ini) + C.ws(ini) * H; wB = C.ws(ini);
        for im = 1:numel(R.modelos)
            m = R.modelos(im);
            F = buscar(R, m.nombre, "P1+P2", true);
            ud = retrasar(C.u, F.L, 0.01);
            mod = preparar(m, F.p, 0.01);
            xa = [];
            if mod.n == 3
                tau = F.p(strcmp(m.pn, 'tau')); a = 1 - exp(-0.01 / tau);
                xa = filter(a, [1, -(1 - a)], ud, (1 - a) * ud(1));
            end
            fobj = @(d) errPred(mod, d, C, ud, xa, ini, nH);
            d = fminbnd(@(d) sum(fobj(d).^2), -15, 15);
            [e, thP, wP] = errPred(mod, d, C, ud, xa, ini, nH); %#ok<ASGLU>
            ew = C.w(ini + nH) - wP; et = C.th(ini + nH) - thP;
            P(end + 1) = struct('registro', regs{ir}.nombre, 'modelo', string(m.nombre), 'n', numel(ini), ...
                'rmse_w', rmse(ew), 'rmse_th', rmse(et), 'rmse_w_base', rmse(C.w(ini + nH) - wB), ...
                'rmse_th_base', rmse(C.th(ini + nH) - thB), 'mejora_w', 1 - rmse(ew) / rmse(C.w(ini + nH) - wB), ...
                'mejora_th', 1 - rmse(et) / rmse(C.th(ini + nH) - thB), 'd', d); %#ok<AGROW>
        end
    end
end

function ini = inicios(valido, nH)
    % Comienzos de horizontes no solapados, completamente dentro de tramos válidos
    ini = [];
    k = 1; N = numel(valido);
    while k + nH <= N
        if all(valido(k:k + nH)), ini(end + 1, 1) = k; k = k + nH; else, k = k + 1; end %#ok<AGROW>
    end
end

function [e, thP, wP] = errPred(mod, d, C, ud, xa, ini, nH)
    thP = zeros(numel(ini), 1); wP = thP;
    for i = 1:numel(ini)
        k = ini(i);
        x0 = [C.th(k); C.ws(k)];
        if mod.n == 3, x0 = [x0; xa(k)]; end
        X = simTramo(mod, d, ud(k:k + nH), x0);
        thP(i) = X(end, 1); wP(i) = X(end, 2);
    end
    e = C.w(ini + nH) - wP;
end

% ======================================================================== figuras y tablas
function R = figurasYTablas(R, dirFig, dirRes)
    close(findall(0, 'Type', 'figure', '-regexp', 'Name', '^ID_'));
    E = R.E; M = R.modelos; nm = {M.nombre};
    col = struct('A', [0.5 0.5 0.5], 'B', [0 0.45 0.74], 'Bk', [0.47 0.67 0.19], 'C', [0.85 0.33 0.1], ...
        'FB', [0.49 0.18 0.56], 'FC', [0.93 0.69 0.13]);
    mostrar = ["A", "B", "C", "FC"];
    % --- F1: validación cruzada (parámetros del otro piloto), omega y theta
    f = figure('Name', 'ID_validacion_cruzada', 'NumberTitle', 'off', 'Color', 'w', 'Position', [40 40 1250 800]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, '[C] Validación cruzada: parámetros ajustados con el OTRO piloto (con retardo); d estimado solo con t < 0');
    for j = 1:2
        ax1 = nexttile(tl, (j - 1) * 2 + 1); ax2 = nexttile(tl, (j - 1) * 2 + 2);
        plot(ax1, E(j).t, E(j).w, 'k', 'DisplayName', 'Gx medido'); hold(ax1, 'on');
        plot(ax2, E(j).t, E(j).th, 'k', 'DisplayName', '\theta_h medido'); hold(ax2, 'on');
        for mm = mostrar
            k = find(strcmp({R.cruzada.modelo}, mm) & [R.cruzada.con_retardo] & [R.cruzada.a] == E(j).nombre, 1);
            V = R.cruzada(k); X = simVentana(M(strcmp(nm, mm)), V.p, V.d, V.L, E(j));
            nmL = sprintf('%s (fit %.0f %%)', mm, V.met.fit_w_post);
            plot(ax1, E(j).t, X(:, 2), 'Color', col.(mm), 'LineWidth', 1.1, 'DisplayName', nmL);
            plot(ax2, E(j).t, X(:, 1), 'Color', col.(mm), 'LineWidth', 1.1, 'DisplayName', sprintf('%s (fit %.0f %%)', mm, V.met.fit_th_post));
        end
        for ax = [ax1 ax2], grid(ax, 'on'); xline(ax, 0, ':', 'HandleVisibility', 'off'); legend(ax, 'Location', 'best', 'FontSize', 7); end
        ylabel(ax1, '\omega [°/s]'); ylabel(ax2, '\theta_h [°]');
        title(ax1, sprintf('%s predicho con parámetros de %s', E(j).nombre, E(3 - j).nombre));
        xlabel(ax1, 't desde el inicio del doblete [s]'); xlabel(ax2, 't desde el inicio del doblete [s]');
    end
    guardar(f, dirFig);
    % --- F2: residuos del ajuste conjunto (omega) y su autocorrelación / correlación con u
    f = figure('Name', 'ID_residuos', 'NumberTitle', 'off', 'Color', 'w', 'Position', [60 60 1250 760]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, '[C] Residuos del ajuste conjunto P1+P2 (con retardo): e = Gx - \omega_{sim}');
    axR = [nexttile(tl, 1), nexttile(tl, 2)]; axA = nexttile(tl, 3); axX = nexttile(tl, 4);
    maxl = 150; lag = (0:maxl) * 0.01; lagx = (-maxl:maxl) * 0.01;
    for mm = mostrar
        F = buscar(R, mm, "P1+P2", true); m = M(strcmp(nm, mm));
        ea = []; ua = [];
        for j = 1:2
            X = simVentana(m, F.p, F.d(j), F.L, E(j)); e = E(j).w - X(:, 2);
            plot(axR(j), E(j).t, e, 'Color', col.(mm), 'DisplayName', mm); hold(axR(j), 'on');
            ea = [ea; e - mean(e)]; ua = [ua; E(j).u - mean(E(j).u)]; %#ok<AGROW>
        end
        ac = xcorr(ea, maxl, 'coeff'); plot(axA, lag, ac(maxl + 1:end), 'Color', col.(mm), 'DisplayName', mm); hold(axA, 'on');
        cc = xcorr(ea, ua, maxl, 'coeff'); plot(axX, lagx, cc, 'Color', col.(mm), 'DisplayName', mm); hold(axX, 'on');
    end
    N = numel(ea); lim = 2.58 / sqrt(N);
    for j = 1:2, grid(axR(j), 'on'); ylabel(axR(j), 'e_\omega [°/s]'); xlabel(axR(j), 't [s]'); title(axR(j), E(j).nombre); legend(axR(j), 'FontSize', 7); end
    grid(axA, 'on'); yline(axA, [-lim lim], 'k:'); xlabel(axA, 'retardo [s]'); title(axA, 'Autocorrelación del residuo'); legend(axA, 'FontSize', 7);
    grid(axX, 'on'); yline(axX, [-lim lim], 'k:'); xlabel(axX, 'retardo [s]'); title(axX, 'Correlación residuo - u (99 % si fuera blanco)'); legend(axX, 'FontSize', 7);
    guardar(f, dirFig);
    % --- F3: identificabilidad: perfiles L y tau, matriz de correlación de C y FC
    f = figure('Name', 'ID_identificabilidad', 'NumberTitle', 'off', 'Color', 'w', 'Position', [80 80 1250 720]);
    tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
    title(tl, '[C] Identificabilidad (ajuste conjunto P1+P2)');
    ax = nexttile(tl, 1); hold(ax, 'on');
    for mm = ["A", "B", "C", "FB", "FC"]
        F = buscar(R, mm, "P1+P2", true);
        plot(ax, F.Lrej, F.perfilL / min(F.perfilL), '-o', 'Color', col.(mm), 'DisplayName', mm, 'MarkerSize', 3);
    end
    grid(ax, 'on'); xlabel(ax, 'L [s]'); ylabel(ax, 'SSR / SSR_{min} (propio)'); title(ax, 'Perfil del retardo L'); legend(ax, 'FontSize', 7);
    ax = nexttile(tl, 2); hold(ax, 'on');
    for mm = ["C", "FC"]
        if ~isfield(R.perfilTau, mm), continue, end
        P = R.perfilTau.(mm); plot(ax, P.tau, P.ssr / min(P.ssr), '-o', 'Color', col.(mm), 'DisplayName', mm);
    end
    grid(ax, 'on'); xlabel(ax, '\tau fijo [s]'); ylabel(ax, 'SSR / SSR_{min}'); title(ax, 'Perfil de \tau (resto reajustado)'); legend(ax, 'FontSize', 7);
    for i = 1:2
        mm = ["C", "FC"]; F = buscar(R, mm(i), "P1+P2", true);
        ax = nexttile(tl, 2 + i); nmp = [F.pn, {'d_{P1}', 'd_{P2}'}];
        imagesc(ax, F.corr, [-1 1]); colormap(ax, redblue()); colorbar(ax);
        set(ax, 'XTick', 1:numel(nmp), 'XTickLabel', nmp, 'YTick', 1:numel(nmp), 'YTickLabel', nmp);
        for a = 1:numel(nmp), for b = 1:numel(nmp), text(ax, b, a, sprintf('%.2f', F.corr(a, b)), 'HorizontalAlignment', 'center', 'FontSize', 8); end, end
        title(ax, sprintf('Correlación de parámetros, modelo %s', mm(i)));
    end
    guardar(f, dirFig);
    % --- F4: predicción a 0,5 s en datos no usados (P03A y lazo cerrado de P03B)
    f = figure('Name', 'ID_prediccion_horizonte', 'NumberTitle', 'off', 'Color', 'w', 'Position', [100 100 1250 520]);
    tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
    title(tl, '[C] Predicción a 0,5 s (parámetros P1+P2 con retardo): mejora del RMSE frente a "velocidad constante"');
    P = struct2table(R.prediccion); regs = unique(P.registro, 'stable'); mods = string(nm);
    for i = 1:2
        ax = nexttile(tl); campo = ["mejora_w", "mejora_th"]; Z = nan(numel(regs), numel(mods));
        for a = 1:numel(regs), for b = 1:numel(mods)
            k = P.registro == regs(a) & P.modelo == mods(b); if any(k), Z(a, b) = 100 * P.(campo(i))(k); end
        end, end
        bh = bar(ax, categorical(regs, regs), Z); grid(ax, 'on');
        for b = 1:numel(mods), bh(b).FaceColor = col.(mods(b)); bh(b).DisplayName = mods(b); end
        ylabel(ax, 'mejora [%]'); legend(ax, 'Location', 'best', 'FontSize', 7); ylim(ax, [max(-100, min(Z(:)) - 5), 100]);
        titulos = ["\omega al final del horizonte", "\theta al final del horizonte"];
        title(ax, titulos(i)); ax.TickLabelInterpreter = 'none';
    end
    guardar(f, dirFig);
    % --- tablas
    R.tabla_ajustes = tablaAjustes(R);
    R.tabla_cruzada = tablaCruzada(R);
    R.tabla_prediccion = P;
    writetable(R.tabla_ajustes, fullfile(dirRes, 'ID_ajustes.csv'));
    writetable(R.tabla_cruzada, fullfile(dirRes, 'ID_validacion_cruzada.csv'));
    writetable(P, fullfile(dirRes, 'ID_prediccion_horizonte.csv'));
end

function T = tablaAjustes(R)
    A = R.ajustes; c = cell(numel(A), 16);
    for i = 1:numel(A)
        F = A(i); g = @(n) valorPar(F, n);
        met = F.metricas; fw = mean([met.fit_w_post]); ft = mean([met.fit_th_post]);
        rw = mean([met.rmse_w_post]); rt = mean([met.rmse_th_post]);
        c(i, :) = {string(F.modelo), F.conjunto, F.con_retardo, F.L, g('K'), g('b'), g('tau'), g('k'), g('Fc'), ...
            mat2str(F.d', 3), fw, ft, rw, rt, F.ssr, F.rho1};
    end
    T = cell2table(c, 'VariableNames', {'modelo', 'conjunto', 'con_retardo', 'L_s', 'K', 'b', 'tau', 'k', 'Fc', 'd', ...
        'fit_w_post', 'fit_th_post', 'rmse_w_post', 'rmse_th_post', 'ssr', 'rho1'});
end

function T = tablaCruzada(R)
    V = R.cruzada; c = cell(numel(V), 9);
    for i = 1:numel(V)
        c(i, :) = {string(V(i).modelo), V(i).con_retardo, V(i).de, V(i).a, V(i).L, V(i).met.fit_w_post, ...
            V(i).met.fit_th_post, V(i).met.rmse_w_post, V(i).met.rmse_th_post};
    end
    T = cell2table(c, 'VariableNames', {'modelo', 'con_retardo', 'ajustado_con', 'validado_en', 'L_s', 'fit_w', 'fit_th', ...
        'rmse_w', 'rmse_th'});
end

function v = valorPar(F, n)
    k = find(strcmp(F.pn, n)); if isempty(k), v = NaN; else, v = F.p(k); end
end

function guardar(f, dirFig)
    savefig(f, fullfile(dirFig, [f.Name '.fig'])); exportgraphics(f, fullfile(dirFig, [f.Name '.png']), 'Resolution', 110);
end

function c = redblue()
    n = 64; x = linspace(0, 1, n)';
    c = [[x; ones(n, 1)], [x; flipud(x)], [ones(n, 1); flipud(x)]];
end

function R = R2_modelo(etapa, opciones)
%R2_MODELO  Actualización del modelo de la planta con los datos existentes (sin pruebas nuevas).
%
%   Modelo (θ en °, u en µs, ω en °/s):
%     dω/dt = K·(u_act - d_j - c1·θ - z) - b·ω - K·Fc·sgn(ω)
%     u_act = actuador de primer orden (τ) con retardo L sobre ue = (PWM1 - PWM2 + 47)/2
%     z     = par de histéresis dependiente del sentido de movimiento (modelo de Dahl, independiente
%             de la velocidad): dz/dθ = (H/θr)·(1 - (z/H)·sign(dθ)), |z| <= H.
%             Al subir, z -> +H (hace falta más u); al bajar, z -> -H. θr = ángulo característico.
%     c1·θ  = par de sostén dependiente de la posición (u necesaria para mantener θ, en µs/°).
%     d_j   = par constante por registro (molestia: cambia entre sesiones y bases) [C/H].
%   K, τ y L se fijan en los valores identificados con los dobletes (FC y B); b se fija (S0–S3) o se
%   reestima (S4), porque b y Fc no se separaban con los dobletes (ρ ≈ -0,99).
%
%   Estructuras: S0 (solo Fc), S1 (+c1), S2 (+Dahl), S3 (+c1 +Dahl), S4 (S3 con b libre),
%   S5 (S1 + Stribeck: fricción Fc + Fe·exp(-(ω/ωs)²), es decir, Fs = Fc + Fe en reposo), S6 (S2 + Stribeck).
%   Ajuste: error de salida en ventanas de 2 s (paso 1 s) sobre Gx y θ, con ω inicial medido y θ
%   integrado dentro de la ventana; z se calcula con el θ medido (suavizado) del registro completo.
%   z es afín en H y en z0: z = H·g(θr) + z0·p(θr) (se precalcula por θr).
%   Validación cruzada: dejar fuera un grupo (P03A, P03B_DOB, VP); en el grupo reservado solo se
%   reestiman d_j y z0_j (no los parámetros globales).
%
%   R2_modelo("ajuste") | R2_modelo("cv") | R2_modelo("todo")
arguments
    etapa (1,1) string = "todo"
    opciones.bases (1,:) string = ["FC", "B"]
    opciones.estructuras (1,:) string = ["S0", "S1", "S2", "S3", "S4", "S5", "S6"]
    opciones.estructuras_cv (1,:) string = ["S0", "S1", "S3", "S4"]
    opciones.guardar (1,1) logical = true
end
aqui = fileparts(mfilename('fullpath')); dirRes = fullfile(fileparts(aqui), 'resultados');
fRes = fullfile(dirRes, 'R2_modelo.mat');
if isfile(fRes), S = load(fRes); R = S.R; else, R = struct(); end
if ~isfield(R, 'E'), R.E = R2_datos(); end
R.base.FC = struct('K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08);
R.base.B  = struct('K', 1.282, 'b', 0.670, 'tau', 0,     'L', 0.09);
if any(etapa == ["ajuste", "todo"])
    filas = {};
    for bn = opciones.bases
        P = preparar(R.E, R.base.(bn));
        for s = opciones.estructuras
            t0 = tic; F = ajustar(P, s, 1:numel(R.E), []);
            R.ajuste.(bn).(s) = F;
            filas{end + 1} = filaTabla(bn, s, F); %#ok<AGROW>
            fprintf('%s %s: c1 %.3f, H %.2f, thr %.2f, Fc %.2f, b %.3f | RMSE w %.3f, th(2 s) %.3f, fit w %.1f %% (%.0f s)\n', ...
                bn, s, F.c1, F.H, F.thr, F.Fc, F.b, F.rmse_w, F.rmse_th, F.fit_w, toc(t0));
        end
    end
    R.tabla_ajuste = vertcat(filas{:});
end
if any(etapa == ["cv", "todo"])
    grupos = unique([R.E.grupo]); filas = {};
    for bn = opciones.bases
        P = preparar(R.E, R.base.(bn));
        for s = opciones.estructuras_cv
            for g = grupos
                ent = find([R.E.grupo] ~= g); val = find([R.E.grupo] == g);
                F = ajustar(P, s, ent, []);
                V = ajustar(P, s, val, F);           % globales fijos; solo d_j y z0_j
                filas{end + 1} = table(bn, s, g, F.c1, F.H, F.thr, F.Fc, F.b, F.Fe, F.ws, V.rmse_w, V.rmse_th, V.fit_w, ...
                    'VariableNames', {'base', 'estructura', 'reservado', 'c1', 'H', 'thr', 'Fc', 'b', 'Fe', 'ws', 'rmse_w_val', ...
                    'rmse_th_val', 'fit_w_val'}); %#ok<AGROW>
                fprintf('CV %s %s sin %s: c1 %.2f H %.2f thr %.2f Fc %.2f b %.2f -> val RMSE w %.3f th %.3f fit %.1f\n', ...
                    bn, s, g, F.c1, F.H, F.thr, F.Fc, F.b, V.rmse_w, V.rmse_th, V.fit_w);
            end
        end
    end
    R.tabla_cv = vertcat(filas{:});
end
if opciones.guardar
    if ~isfolder(dirRes), mkdir(dirRes); end
    save(fRes, 'R');
    if isfield(R, 'tabla_ajuste'), writetable(R.tabla_ajuste, fullfile(dirRes, 'R2_modelo_ajuste.csv')); end
    if isfield(R, 'tabla_cv'), writetable(R.tabla_cv, fullfile(dirRes, 'R2_modelo_validacion_cruzada.csv')); end
end
end

% ======================================================================= preparación
function P = preparar(E, m)
    dt = 0.01; nL = round(m.L / dt); Nw = 200; paso = 100;
    P.m = m; P.dt = dt; P.nE = numel(E);
    P.exp = struct('ths', {}, 'xa', {}, 'w', {}, 'th', {}, 'ini', {}, 'ws', {}, 'dth', {});
    for j = 1:numel(E)
        e = E(j);
        uall = [e.ue_prev; e.ue];
        ud = uall((numel(e.ue_prev) + 1:numel(uall)) - nL);
        if m.tau > 0
            a = 1 - exp(-dt / m.tau); xa = filter(a, [1, a - 1], ud, (1 - a) * ud(1));
        else
            xa = ud;
        end
        ths = movmean(e.th, 5);
        ws = smoothdata(e.w, 'sgolay', 11);
        ini = (31:paso:numel(e.t) - Nw)';
        ok = arrayfun(@(k) all(e.valido(k - 30:k + Nw)), ini);   % incluye 0,3 s previos (retardo y actuador)
        P.exp(j) = struct('ths', ths, 'xa', xa, 'w', e.w, 'th', e.th, 'ini', ini(ok), 'ws', ws, 'dth', [0; diff(ths)]);
    end
    P.Nw = Nw;
end

% ======================================================================= ajuste
function F = ajustar(P, s, cuales, Fglob)
    % q = [c1 H thr Fc b Fe ws | d_j (n) | z0_j (n)], z0 como fracción de H; Fe = Fs - Fc (Stribeck)
    n = numel(cuales); ng = 7;
    lb = [-3 0 0.05 0 0.05 0 0.1, -25 * ones(1, n), -ones(1, n)]; ub = [3 15 30 10 4 10 10, 25 * ones(1, n), ones(1, n)];
    q0 = [0.3 3 2 3 P.m.b 0 1, zeros(1, n), zeros(1, n)];
    fijo = false(1, ng + 2 * n); fijo(5:7) = true;
    switch s
        case "S0", fijo(1:3) = true; q0(1:3) = [0 0 1];
        case "S1", fijo(2:3) = true; q0(2:3) = [0 1];
        case "S2", fijo(1) = true; q0(1) = 0;
        case "S4", fijo(5) = false;
        case "S5", fijo(2:3) = true; q0(2:3) = [0 1]; fijo(6:7) = false; q0([4 6]) = [2 3];
        case "S6", fijo(1) = true; q0(1) = 0; fijo(6:7) = false; q0([4 6]) = [2 3];
    end
    if ~ismember(s, ["S2", "S3", "S4", "S6"]), fijo(ng + n + (1:n)) = true; end   % sin histéresis no hay z0
    if ~isempty(Fglob)
        q0(1:ng) = [Fglob.c1 Fglob.H Fglob.thr Fglob.Fc Fglob.b Fglob.Fe Fglob.ws]; fijo(1:ng) = true;
    end
    lib = ~fijo;
    % patrón del Jacobiano: d_j y z0_j solo afectan a su registro
    nres = zeros(n, 1);
    for jj = 1:n, nres(jj) = 2 * numel(P.exp(cuales(jj)).ini) * (P.Nw - 1); end
    fila = repelem((1:n)', nres);
    Jp = sparse(numel(fila), ng + 2 * n);
    Jp(:, 1:ng) = 1;
    Jp = Jp + sparse(1:numel(fila), ng + fila, 1, numel(fila), ng + 2 * n) + ...
        sparse(1:numel(fila), ng + n + fila, 1, numel(fila), ng + 2 * n);
    Jp = spones(Jp(:, lib));
    cache = containers.Map('KeyType', 'double', 'ValueType', 'any');
    fun = @(x) residuo(P, cuales, expandir(x, q0, lib), cache);
    op = optimoptions('lsqnonlin', 'Display', 'off', 'MaxIterations', 150, 'FunctionTolerance', 1e-8, ...
        'StepTolerance', 1e-7, 'FiniteDifferenceStepSize', 1e-4, 'JacobPattern', Jp, 'Algorithm', 'trust-region-reflective');
    [x, ~, res, ~, ~, ~, J] = lsqnonlin(fun, q0(lib), lb(lib), ub(lib), op);
    q = expandir(x, q0, lib);
    [~, wsim, wmed, thsim, thmed, Z] = residuo(P, cuales, q, cache);
    F.c1 = q(1); F.H = q(2); F.thr = q(3); F.Fc = q(4); F.b = q(5); F.Fe = q(6); F.ws = q(7); F.Fs = q(4) + q(6); F.d = q(ng + 1:ng + n); F.z0 = q(ng + n + 1:end) * q(2);
    F.cuales = cuales; F.estructura = s; F.q = q; F.libres = lib; F.z = Z;
    F.rmse_w = sqrt(mean((wsim - wmed).^2)); F.rmse_th = sqrt(mean((thsim - thmed).^2));
    F.fit_w = 100 * (1 - norm(wsim - wmed) / norm(wmed - mean(wmed)));
    F.n_muestras = numel(wmed); F.n_par = nnz(lib);
    F.aic = numel(res) * log(sum(res.^2) / numel(res)) + 2 * nnz(lib);
    % error típico (Jacobiano; subestima por la autocorrelación de los residuos: ver la validación cruzada)
    try
        J = full(J(:, 1:nnz(lib(1:ng)))); s2 = sum(res.^2) / max(1, numel(res) - nnz(lib));
        se = sqrt(abs(diag(s2 * pinv(J' * J))))';
        sg = nan(1, ng); sg(lib(1:ng)) = se; F.se = sg;
    catch
        F.se = nan(1, ng);
    end
end

function q = expandir(x, q0, lib), q = q0; q(lib) = x; end

function [r, wsim, wmed, thsim, thmed, Z] = residuo(P, cuales, q, cache)
    m = P.m; dt = P.dt; n = numel(cuales); Nw = P.Nw; ng = 7;
    c1 = q(1); H = q(2); thr = q(3); Fc = q(4); b = q(5); Fe = q(6); ws = q(7);
    R = cell(n, 1); WS = R; WM = R; TS = R; TM = R; Z = R;
    clave = round(thr * 1e9) / 1e9;
    if isKey(cache, clave), GP = cache(clave);
    else
        GP = cell(P.nE, 1);
        for j = 1:P.nE, [GP{j}.g, GP{j}.p] = dahlBase(P.exp(j).dth, thr); end
        if cache.Count > 50, remove(cache, keys(cache)); end
        cache(clave) = GP;
    end
    for jj = 1:n
        j = cuales(jj); e = P.exp(j); d = q(ng + jj); z0 = q(ng + n + jj) * H;
        z = H * GP{j}.g + z0 * GP{j}.p; Z{jj} = z;
        ini = e.ini; if isempty(ini), continue, end
        nw = numel(ini);
        w = e.ws(ini); th = e.th(ini);
        Wm = zeros(nw, Nw); Ws = Wm; Tm = Wm; Ts = Wm;
        for k = 1:Nw
            idx = ini + k - 1;
            Ws(:, k) = w; Ts(:, k) = th; Wm(:, k) = e.w(idx); Tm(:, k) = e.th(idx);
            acc = m.K * (e.xa(idx) - d - c1 * e.ths(idx) - z(idx) - (Fc + Fe * exp(-(w / ws).^2)) .* tanh(w / 0.1)) - b * w;
            th = th + dt * w; w = w + dt * acc;
        end
        WS{jj} = Ws(:, 2:end); WM{jj} = Wm(:, 2:end); TS{jj} = Ts(:, 2:end); TM{jj} = Tm(:, 2:end);
        R{jj} = [reshape(Ws(:, 2:end) - Wm(:, 2:end), [], 1); reshape(Ts(:, 2:end) - Tm(:, 2:end), [], 1)];
    end
    r = vertcat(R{:});
    if nargout > 1
        wsim = cell2mat(cellfun(@(x) x(:), WS, 'UniformOutput', false)); wmed = cell2mat(cellfun(@(x) x(:), WM, 'UniformOutput', false));
        thsim = cell2mat(cellfun(@(x) x(:), TS, 'UniformOutput', false)); thmed = cell2mat(cellfun(@(x) x(:), TM, 'UniformOutput', false));
    end
end

function [g, p] = dahlBase(dth, thr)
    % z_k = a_k·z_{k-1} + sign(dθ_k)·(1 - a_k)·H, a_k = exp(-|dθ_k|/θr)  ->  z = H·g + z0·p
    a = exp(-abs(dth) / thr); bk = sign(dth) .* (1 - a);
    g = zeros(size(dth)); p = ones(size(dth)); gk = 0; pk = 1;
    for k = 2:numel(dth)
        gk = a(k) * gk + bk(k); pk = a(k) * pk; g(k) = gk; p(k) = pk;
    end
end

function T = filaTabla(bn, s, F)
    T = table(bn, s, F.c1, F.se(1), F.H, F.se(2), F.thr, F.se(3), F.Fc, F.se(4), F.b, F.se(5), F.Fe, F.ws, F.rmse_w, F.rmse_th, ...
        F.fit_w, F.aic, F.n_par, mean(F.d), std(F.d), 'VariableNames', {'base', 'estructura', 'c1', 'se_c1', 'H', 'se_H', ...
        'thr', 'se_thr', 'Fc', 'se_Fc', 'b', 'se_b', 'Fe', 'ws', 'rmse_w', 'rmse_th_2s', 'fit_w', 'aic', 'n_par', 'd_media', 'd_std'});
end

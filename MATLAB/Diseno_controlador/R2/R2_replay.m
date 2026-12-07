function Q = R2_replay(opciones)
%R2_REPLAY  Contraste en LAZO CERRADO COMPLETO de los modelos actualizados con los tramos medidos.
%   Cada tramo se simula con R2_simular desde su estado inicial medido (θ, Gx, I = 0, refInst = θ),
%   con las ganancias, la base y los límites del ensayo, y se compara con lo medido (θ, u, error final,
%   asentamiento). Tramos: CONTROL de VP 1–3 (R1), CONTROL de P03A rep 1–6 (PID provisional, firmware
%   P03A) y RECENTRADO de pilotos y campaña (PID provisional).
%   Modelos: FC anterior (Fc = Fs = 2, d constante) y los ajustes de R2_modelo (S1: c1 absoluto;
%   S2: histéresis de Dahl), con Fs = Fc. Dos versiones del par constante:
%     "d_ajuste": el d_j (y z0) del ajuste por ventanas de 2 s (sin reajustar al lazo cerrado);
%     "d_opt": el d que minimiza el RMSE de θ en el tramo (1 parámetro, como en DP).
arguments
    opciones.guardar (1,1) logical = true
    opciones.bases (1,:) string = ["FC", "B"]
    opciones.estructuras (1,:) string = ["S1", "S2", "S5", "S6"]
end
aqui = fileparts(mfilename('fullpath')); raiz = fileparts(fileparts(aqui));
dirRes = fullfile(fileparts(aqui), 'resultados');
S = load(fullfile(dirRes, 'R2_modelo.mat')); R = S.R; E = R.E;
tramos = definirTramos(E, raiz);
mods = struct('nombre', {}, 'p', {}, 'F', {});
mods(end + 1) = struct('nombre', "FC anterior (Fc=Fs=2, d cte)", 'p', struct('K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08, 'Fc_us', 2, 'Fs_us', 2, 'c1', 0, 'H', 0, 'thr', 1), 'F', []);
mods(1).p.ws = 0;
for bn = opciones.bases
    for s = opciones.estructuras
        F = R.ajuste.(bn).(s); b = R.base.(bn);
        mods(end + 1) = struct('nombre', bn + " " + s, 'p', struct('K', b.K, 'b', F.b, 'tau', b.tau, 'L', b.L, ...
            'Fc_us', F.Fc, 'Fs_us', F.Fs, 'c1', F.c1, 'H', F.H, 'thr', F.thr, 'ws', F.ws), 'F', F); %#ok<AGROW>
    end
end
filas = {}; Q.sim = struct();
dgrid = (-14:0.5:14)';
for it = 1:numel(tramos)
    tr = tramos(it);
    for im = 1:numel(mods)
        md = mods(im); p = md.p;
        if isempty(md.F), dfit = NaN; z0 = 0;
        else, dfit = -md.F.d(tr.j) + tr.off; z0 = md.F.z{tr.j}(tr.k0); end
        dset = [dfit; dgrid + tr.off];
        if isnan(dfit), dset(1) = tr.off; end
        Pl = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', p.Fc_us, 'Fs_us', p.Fs_us, 'c1', p.c1, ...
            'H', p.H, 'thr', p.thr, 'ws', p.ws, 'z0', z0, 'd0_us', dset, 'th0', tr.th(1), 'w0', tr.w0, 'I0', 0, ...
            'esc_fase', 0.01, 'u_prev', tr.u_prev - tr.off);
        Sm = R2_simular(Pl, tr.ct, struct('tR', 0, 'R', tr.ref), T = tr.t(end) + 0.01, act = tr.act, semilla = 3);
        n = min(numel(tr.th), size(Sm.th, 2));
        Er = double(Sm.th(:, 1:n)) - tr.th(1:n)'; rm = sqrt(mean(Er.^2, 2));
        [~, kb] = min(rm(2:end)); kb = kb + 1;
        Ms = R2_metricas(Sm);
        for q = [1 kb]
            if q == 1, cual = "d_ajuste"; else, cual = "d_opt"; end
            if q == 1 && isempty(md.F), cual = "d_0"; end
            uS = double(Sm.u(q, 1:n))';
            filas{end + 1} = table(tr.nombre, md.nombre, cual, dset(q) - tr.off, rm(q), sqrt(mean((uS - tr.u(1:n)).^2)), ...
                Ms.ess_deg(q), tr.M.ess_deg, Ms.e_media(q), tr.M.e_media, Ms.ts_s(q), tr.M.ts_s, Ms.u_media_fin(q), tr.M.u_fin, ...
                'VariableNames', {'tramo', 'modelo', 'd_tipo', 'd_us', 'rmse_th', 'rmse_u', 'ess_sim', 'ess_med', ...
                'e_media_sim', 'e_media_med', 'ts_sim', 'ts_med', 'u_fin_sim', 'u_fin_med'}); %#ok<AGROW>
            Q.sim.(sprintf('t%02d_m%d_%s', it, im, cual)) = struct('t', Sm.t(1:n), 'th', double(Sm.th(q, 1:n)), ...
                'u', double(Sm.u(q, 1:n)), 'modelo', md.nombre, 'tipo', cual, 'tramo', tr.nombre);
        end
    end
end
Q.tabla = vertcat(filas{:}); Q.tramos = tramos; Q.modelos = mods;
Q.resumen = groupsummary(Q.tabla, {'modelo', 'd_tipo'}, {'median', 'mean'}, {'rmse_th', 'rmse_u'});
disp(Q.resumen);
if opciones.guardar
    save(fullfile(dirRes, 'R2_replay.mat'), 'Q');
    writetable(Q.tabla, fullfile(dirRes, 'R2_replay_lazo_cerrado.csv'));
    figura(Q, fullfile(fileparts(aqui), 'figuras'));
end
end

function tr = definirTramos(E, raiz)
    tr = struct('nombre', {}, 'j', {}, 'k0', {}, 't', {}, 'th', {}, 'u', {}, 'w0', {}, 'u_prev', {}, 'ref', {}, ...
        'ct', {}, 'act', {}, 'off', {}, 'M', {});
    for j = 1:numel(E)
        e = E(j);
        if e.grupo == "VP", modos = "CONTROL"; gan = [1.45 0.40 1.00]; fw = "P03B";
        elseif e.grupo == "P03A", modos = "CONTROL"; gan = [1.75 0.25 1.75]; fw = "P03A";
        else, modos = "RECENTRADO"; gan = [1.75 0.25 1.75]; fw = "P03B";
        end
        if e.nombre == "20261125_210023_prueba03A", continue, end
        k = find(e.modo == modos); if isempty(k), continue, end
        k = (k(1):k(end))'; k = k(e.modo(k) == modos);
        if numel(k) < 400, continue, end
        % parámetros del ensayo
        if fw == "P03A"
            mt = jsondecode(fileread(fullfile(raiz, 'Prueba_03A_Punto_Operacion', 'datos', char(e.nombre), 'metadatos.json')));
            pc = mt.parametros_control; b1 = pc.base1; b2 = pc.base2; um = pc.u_max; if um == 0, um = 20; end
            act = struct('base1', b1, 'base2', b2, 'u_lo', -um, 'u_hi', um, 'pmax', 1150); ref = pc.ref_final;
        else
            mt = jsondecode(fileread(fullfile(raiz, 'Prueba_03B_Identificacion_Dinamica', 'datos', char(e.nombre), 'metadatos.json')));
            pp = mt.parametros; b1 = pp.base1; b2 = pp.base2;
            if ~isfield(pp, 'pmin1') || pp.pmin1 == 0, pp.pmin1 = 1071; end
            if ~isfield(pp, 'pmin2') || pp.pmin2 == 0, pp.pmin2 = 1065; end
            act = struct('base1', b1, 'base2', b2, 'u_lo', max([-20, pp.pmin1 - b1, b2 - 1150]), ...
                'u_hi', min([20, 1150 - b1, b2 - pp.pmin2]), 'pmax', 1150); ref = pp.ref_final;
            if e.grupo == "VP", ref = refVP(e.nombre); else, ref = 0; end
        end
        off = (b1 - b2 + 47) / 2;        % entrada del modelo (u_id) = u del ensayo + off
        t = e.t(k) - e.t(k(1)); th = e.th(k); u = e.ue(k) - off;
        M.ess_deg = mean(abs(th(t >= t(end) - 3) - ref)); M.e_media = mean(th(t >= t(end) - 3) - ref);
        fu = find(abs(th - ref) > 0.5, 1, 'last');
        if isempty(fu), M.ts_s = 0; elseif fu == numel(th), M.ts_s = Inf; else, M.ts_s = t(fu + 1); end
        M.u_fin = mean(u(t >= t(end) - 3));
        ct = struct('kp', gan(1), 'ki', gan(2), 'kd', gan(3), 'tf', 0, 'rampa', 5);
        if k(1) > 1, up = e.ue(k(1) - 1); else, up = e.ue_prev(end); end
        tr(end + 1) = struct('nombre', e.nombre, 'j', j, 'k0', k(1), 't', t, 'th', th, 'u', u, ...
            'w0', mean(e.w(k(1):k(1) + 2)), 'u_prev', up, 'ref', ref, 'ct', ct, 'act', act, 'off', off, 'M', M); %#ok<AGROW>
    end
end

function r = refVP(nombre)
    if contains(nombre, "REF0"), r = 0; elseif contains(nombre, "REF_4"), r = 4; else, r = -4; end
end

function figura(Q, dirFig)
    fn = 'R2_replay_lazo_cerrado';
    h = findall(0, 'Type', 'figure', 'Name', fn); if ~isempty(h), close(h); end
    nt = numel(Q.tramos);
    f = figure('Name', fn, 'NumberTitle', 'off', 'Color', 'w', 'Position', [30 30 1500 950]);
    tl = tiledlayout(f, ceil(nt / 3), 3, 'TileSpacing', 'compact');
    title(tl, 'Lazo cerrado medido (negro) frente a modelos con el d del ajuste por ventanas (sin reajustar)');
    cc = lines(numel(Q.modelos));
    for it = 1:nt
        ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
        tr = Q.tramos(it);
        plot(ax, tr.t, tr.th, 'k', 'LineWidth', 1.6);
        for im = 1:numel(Q.modelos)
            nm = sprintf('t%02d_m%d_%s', it, im, "d_ajuste"); if im == 1, nm = sprintf('t%02d_m%d_%s', it, im, "d_0"); end
            if isfield(Q.sim, nm), Z = Q.sim.(nm); plot(ax, Z.t, Z.th, 'Color', cc(im, :)); end
        end
        yline(ax, tr.ref, 'k:');
        title(ax, strrep(extractAfter(tr.nombre, 16), '_', ' '), 'FontSize', 8);
        if it == 1, legend(ax, ["medido", string({Q.modelos.nombre})], 'FontSize', 6, 'Location', 'best'); end
    end
    savefig(f, fullfile(dirFig, [fn '.fig'])); exportgraphics(f, fullfile(dirFig, [fn '.png']), 'Resolution', 120);
end

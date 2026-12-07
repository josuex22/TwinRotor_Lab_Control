function S = ID_resumen_tf(opciones)
%ID_RESUMEN_TF  Funciones de transferencia, polos, incertidumbre y respuesta en frecuencia de los
%   modelos identificados por ID_P03B (lee resultados/ID_resultados.mat; no reajusta nada).
%
%   S = ID_resumen_tf()
%   Para FB/FC (con fricción) la FT es la de su parte lineal (fricción excluida).
%   Incertidumbre: (i) error típico por jacobiano, inflado por la autocorrelación del residuo
%   (factor sqrt((1+rho)/(1-rho))); (ii) dispersión entre ajustes P1, P2 y P1+P2.

    arguments
        opciones.salida (1,:) char = fileparts(mfilename('fullpath'))
    end
    R = load(fullfile(opciones.salida, 'resultados', 'ID_resultados.mat'));
    s = tf('s');
    mods = ["A", "B", "C", "FB", "FC"];
    S = struct('modelo', {}, 'conjunto', {}, 'G', {}, 'polos', {}, 'p', {}, 'pn', {}, 'L', {}, 'se', {}, ...
        'se_inflado', {}, 'corr', {}, 'K_sobre_b', {}, 'cond', {});
    for mm = mods
        for cj = ["P1", "P2", "P1+P2"]
            F = R.ajustes(strcmp({R.ajustes.modelo}, mm) & [R.ajustes.conjunto] == cj & [R.ajustes.con_retardo]);
            g = @(n) valor(F, n);
            K = g('K'); b = g('b'); tau = g('tau'); if isnan(b), b = 0; end
            G = K / (s * (s + b));
            if ~isnan(tau), G = G / (tau * s + 1); end
            G.InputDelay = F.L;
            S(end + 1) = struct('modelo', mm, 'conjunto', cj, 'G', G, 'polos', pole(G)', 'p', F.p', 'pn', {F.pn}, ...
                'L', F.L, 'se', F.se(1:numel(F.p)), 'se_inflado', F.se_inflado(1:numel(F.p)), ...
                'corr', F.corr(1:numel(F.p), 1:numel(F.p)), 'K_sobre_b', K / b, 'cond', F.cond); %#ok<AGROW>
        end
    end
    % Respuesta en frecuencia (parte lineal), con los tres ajustes de cada modelo
    nombre = 'ID_bode_candidatos';
    close(findall(0, 'Type', 'figure', 'Name', nombre));
    f = figure('Name', nombre, 'NumberTitle', 'off', 'Color', 'w', 'Position', [120 80 1100 720]);
    tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact');
    title(tl, '[C] Respuesta en frecuencia \theta/u (parte lineal; P1+P2 continua, P1 y P2 discontinuas)');
    w = logspace(-1, 1.5, 300);
    col = struct('A', [0.5 0.5 0.5], 'B', [0 0.45 0.74], 'C', [0.85 0.33 0.1], 'FB', [0.49 0.18 0.56], 'FC', [0.93 0.69 0.13]);
    ax1 = nexttile(tl); ax2 = nexttile(tl); hold(ax1, 'on'); hold(ax2, 'on');
    for i = 1:numel(S)
        [mg, ph] = bode(S(i).G, w); mg = squeeze(mg); ph = squeeze(ph);
        ph = ph - 360 * round((ph(1) + 180) / 360);   % fase continua desde -180
        if S(i).conjunto == "P1+P2", ls = '-'; lw = 1.5; vis = 'on'; else, ls = '--'; lw = 0.8; vis = 'off'; end
        semilogx(ax1, w, 20 * log10(mg), ls, 'Color', col.(S(i).modelo), 'LineWidth', lw, 'DisplayName', S(i).modelo, 'HandleVisibility', vis);
        semilogx(ax2, w, ph, ls, 'Color', col.(S(i).modelo), 'LineWidth', lw, 'HandleVisibility', 'off');
    end
    set([ax1 ax2], 'XScale', 'log'); grid(ax1, 'on'); grid(ax2, 'on');
    ylabel(ax1, '|G| [dB] (° por \mus)'); ylabel(ax2, 'fase [°]'); xlabel(ax2, '\omega [rad/s]');
    xline(ax1, [1 3], ':', {'1 rad/s', '3 rad/s'}, 'HandleVisibility', 'off'); xline(ax2, [1 3], ':', 'HandleVisibility', 'off');
    legend(ax1, 'Location', 'southwest'); ylim(ax2, [-300 -90]);
    savefig(f, fullfile(opciones.salida, 'figuras', [nombre '.fig']));
    exportgraphics(f, fullfile(opciones.salida, 'figuras', [nombre '.png']), 'Resolution', 110);
    save(fullfile(opciones.salida, 'resultados', 'ID_funciones_transferencia.mat'), 'S');
end

function v = valor(F, n)
    k = find(strcmp(F.pn, n)); if isempty(k), v = NaN; else, v = F.p(k); end
end

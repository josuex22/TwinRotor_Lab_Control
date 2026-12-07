function R2_figuras()
%R2_FIGURAS  Figuras del diseño R2 (.fig y .png en ..\figuras; quedan abiertas). Cierra solo las propias.
aqui = fileparts(mfilename('fullpath')); dirF = fullfile(fileparts(aqui), 'figuras'); dirR = fullfile(fileparts(aqui), 'resultados');
R1 = struct('kp', 1.45, 'ki', 0.40, 'kd', 1.00, 'rampa', 5);
R2 = R1; R2.congela_rampa = false; R2.cff = 0.15; R2.ff_modo = 1; R2.vci = 2; R2.Ffc = 3; R2.fc_on = 0.3; R2.fc_off = 0.1; R2.fc_vmax = 0.3;
PL = R2_plantas(); col1 = [0.15 0.35 0.75]; col2 = [0.85 0.33 0.1];

% ---------------------------------------------------------------- 1) modelo
S = load(fullfile(dirR, 'R2_modelo.mat')); M = S.R;
f = nueva('R2_modelo', [40 40 1300 800]); tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
title(tl, 'Actualización del modelo con los 15 registros existentes (sin pruebas nuevas)');
ax = nexttile(tl); cv = M.tabla_cv; g = groupsummary(cv, {'base', 'estructura'}, 'mean', {'rmse_w_val', 'rmse_th_val'});
b = bar(ax, categorical(g.base + " " + g.estructura), [g.mean_rmse_w_val g.mean_rmse_th_val]); grid(ax, 'on');
legend(ax, b, ["RMSE ω (°/s)", "RMSE θ en 2 s (°)"], 'Location', 'southwest');
title(ax, 'Validación cruzada (grupo reservado: P03A, dobletes, VP)'); ylabel(ax, 'error de validación');
ax = nexttile(tl); ta = M.tabla_ajuste;
x = categorical(ta.base + " " + ta.estructura); bar(ax, x, [ta.Fc ta.Fe ta.c1 * 10 ta.H ./ max(ta.thr, 1) * 10]); grid(ax, 'on');
legend(ax, ["Fc (µs)", "Fs-Fc (µs)", "c1×10 (µs/°)", "H/θr×10 (µs/°)"], 'Location', 'northwest');
title(ax, 'Parámetros globales identificados (todos los registros)');
ax = nexttile(tl, [1 2]); hold(ax, 'on'); grid(ax, 'on');
j = find([M.E.nombre] == "20261126_134116_rep2_neg"); e = M.E(j); F = M.ajuste.FC.S2;
yyaxis(ax, 'left'); plot(ax, e.t, e.th, 'k', 'LineWidth', 1.3); ylabel(ax, '\theta medido (°)');
yyaxis(ax, 'right'); plot(ax, e.t, F.z{j}, 'Color', col2, 'LineWidth', 1.3); plot(ax, e.t, e.ue, ':', 'Color', col1);
ylabel(ax, 'z histéresis y u_e (µs)'); xlabel(ax, 't (s)');
legend(ax, ["\theta", "z (FC-S2)", "u_e medida"], 'Location', 'best');
title(ax, 'P03A rep. 2: par de histéresis z (Dahl) reconstruido con θ medido');
guardar(f, dirF);

% ---------------------------------------------------------------- 2) respuestas temporales R1 / R2
casos = {"FC-S2", -9, 8, 0; "FC-S1", 9, -8, 3; "Hist-aguda", 0, 4, 0; "B-S2", 4, -6, -3};
f = nueva('R2_respuestas', [30 30 1500 950]); tl = tiledlayout(f, 4, size(casos, 1), 'TileSpacing', 'tight');
title(tl, 'R1 (azul) frente a R2 (naranja): θ y ref, u (con FF y CF de R2), PWM1 (derecho) y PWM2 (izquierdo)');
for i = 1:size(casos, 1)
    p = PL(string({PL.nombre}) == casos{i, 1});
    Pl = plantaPl(p, casos{i, 2}, casos{i, 4});
    Sa = R2_simular(Pl, R1, struct('tR', 0, 'R', casos{i, 3}), T = 30, semilla = 5);
    Sb = R2_simular(Pl, R2, struct('tR', 0, 'R', casos{i, 3}), T = 30, semilla = 5);
    a1 = nexttile(tl, i); hold(a1, 'on'); grid(a1, 'on');
    plot(a1, Sa.t, Sa.th, 'Color', col1, 'LineWidth', 1.3); plot(a1, Sb.t, Sb.th, 'Color', col2, 'LineWidth', 1.3);
    plot(a1, Sb.t, Sb.refInst, 'k:'); yline(a1, casos{i, 3} + [-0.5 0.5], 'k--', 'Alpha', 0.4);
    title(a1, sprintf('%s, θ0 %+d → %+d°, d %+d µs', casos{i, 1}, casos{i, 2}, casos{i, 3}, casos{i, 4}), 'FontSize', 8);
    if i == 1, ylabel(a1, '\theta (°)'); legend(a1, ["R1", "R2", "refInst"], 'FontSize', 7); end
    a2 = nexttile(tl, i + size(casos, 1)); hold(a2, 'on'); grid(a2, 'on');
    plot(a2, Sa.t, Sa.u, 'Color', col1); plot(a2, Sb.t, Sb.u, 'Color', col2);
    plot(a2, Sb.t, Sb.uff, '--', 'Color', [0.3 0.6 0.3]); plot(a2, Sb.t, Sb.ufc, '-', 'Color', [0.6 0.2 0.6]);
    yline(a2, [-16 20], 'r:'); if i == 1, ylabel(a2, 'u (µs)'); legend(a2, ["u R1", "u R2", "FF R2", "CF R2"], 'FontSize', 7); end
    a3 = nexttile(tl, i + 2 * size(casos, 1)); hold(a3, 'on'); grid(a3, 'on');
    plot(a3, Sa.t, Sa.p1, 'Color', col1); plot(a3, Sb.t, Sb.p1, 'Color', col2); yline(a3, 1071, 'r:');
    if i == 1, ylabel(a3, 'PWM1 der. (µs)'); end
    a4 = nexttile(tl, i + 3 * size(casos, 1)); hold(a4, 'on'); grid(a4, 'on');
    plot(a4, Sa.t, Sa.p2, 'Color', col1); plot(a4, Sb.t, Sb.p2, 'Color', col2); yline(a4, 1150, 'r:');
    if i == 1, ylabel(a4, 'PWM2 izq. (µs)'); end
    xlabel(a4, 't desde el inicio del control (s)');
end
guardar(f, dirF);

% ---------------------------------------------------------------- 3) comparación numérica
S = load(fullfile(dirR, 'R2_final.mat')); Df = S.D;
f = nueva('R2_comparacion', [50 50 1400 800]); tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
title(tl, 'Simulación no lineal: conjunto completo (10 plantas × d × 9 referencias × 5 θ0), alcanzables');
sel = ["R1 (2.0)", "R1 + CR", "R1 + CR + CF 2 (0,3/0,1)", "R1 + CR + CFv 3", "R2 sin FF (IC 2 + CFv 3)", ...
    "R2 + CR (opcional)", "R2: R1 + FF 0,15 + IC 2 + CFv 3 (0,3/0,1; |Gx|<=0,3)"];
etq = ["R1", "R1+CR", "R1+CR+CF2", "R1+CR+CFv3", "R2 sin FF", "R2+CR", "R2"];
rb = Df.resumen(Df.resumen.caso == "base", :); grupos = ["identificada", "optimista", "estres", "todas"];
Y = zeros(numel(sel), numel(grupos));
for i = 1:numel(sel), for k = 1:numel(grupos), Y(i, k) = rb.exito_pct(rb.controlador == sel(i) & rb.grupo == grupos(k)); end, end
ax = nexttile(tl); bar(ax, categorical(etq, etq), Y); grid(ax, 'on'); ylim(ax, [0 105]);
legend(ax, grupos, 'Location', 'southeast'); ylabel(ax, 'cumple los 4 criterios (%)'); title(ax, 'Éxito por grupo de plantas');
ax = nexttile(tl); pp = Df.por_planta; Z = zeros(numel(sel), 10);
for i = 1:numel(sel), Z(i, :) = pp.exito_por_planta(pp.controlador == sel(i), :); end
bar(ax, categorical(string({PL(1:10).nombre}), string({PL(1:10).nombre})), Z'); grid(ax, 'on'); ylim(ax, [0 105]);
legend(ax, etq, 'Location', 'southwest', 'FontSize', 7); title(ax, 'Éxito por planta'); ylabel(ax, '%');
ax = nexttile(tl); W = zeros(numel(sel), 4); nm = {'ts_p90', 'sobre_p90', 'ess_p90', 'rmse_ss_mediana'};
for i = 1:numel(sel), r = rb(rb.controlador == sel(i) & rb.grupo == "todas", :); W(i, :) = [min(r.ts_p90, 30) / 10, r.sobre_p90, r.ess_p90, r.rmse_ss_mediana]; end
bar(ax, categorical(etq, etq), W); grid(ax, 'on'); legend(ax, ["ts p90 /10 (s, tope 30)", "sobreimpulso p90 (°)", "error estac. p90 (°)", "RMSE final mediano (°)"], 'FontSize', 7);
title(ax, 'Transitorio y precisión (todas las plantas)');
ax = nexttile(tl); rr = Df.resumen(Df.resumen.grupo == "todas", :); casosR = unique(rr.caso, 'stable'); V = zeros(numel(sel), numel(casosR));
for i = 1:numel(sel), for k = 1:numel(casosR), V(i, k) = rr.exito_pct(rr.controlador == sel(i) & rr.caso == casosR(k)); end, end
bar(ax, categorical(etq, etq), V); grid(ax, 'on'); ylim(ax, [0 105]); legend(ax, casosR, 'FontSize', 7, 'Location', 'southeast');
title(ax, 'Robustez: histéresis inicial, asimetría ±10 % y ruido'); ylabel(ax, 'éxito (%)');
guardar(f, dirF);

% ---------------------------------------------------------------- 4) secuencias sin reiniciar
f = nueva('R2_secuencias', [60 60 1400 750]); tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
title(tl, 'Cambios de referencia sin reiniciar el controlador (firmware 2.0.1; 55 s de control)');
sq = {[4 -4 0], "FC-S2", 0, 0; [10 0 -10], "FC-S1", -9, 3; [-8 8 4], "Hist-aguda", 0, 0; [0 8 -8], "B-S2", 9, -3};
for i = 1:size(sq, 1)
    p = PL(string({PL.nombre}) == sq{i, 2}); Pl = plantaPl(p, sq{i, 3}, sq{i, 4});
    rf = struct('tR', [0 18 36], 'R', sq{i, 1});
    Sa = R2_simular(Pl, R1, rf, T = 55, semilla = 4); Sb = R2_simular(Pl, R2, rf, T = 55, semilla = 4);
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, Sa.t, Sa.th, 'Color', col1, 'LineWidth', 1.2); plot(ax, Sb.t, Sb.th, 'Color', col2, 'LineWidth', 1.2);
    plot(ax, Sb.t, Sb.refInst, 'k:'); xline(ax, [18 36], 'k--', 'Alpha', 0.3);
    title(ax, sprintf('%s, θ0 %+d°, d %+d µs, ref %s', sq{i, 2}, sq{i, 3}, sq{i, 4}, mat2str(sq{i, 1})), 'FontSize', 9);
    ylabel(ax, '\theta (°)'); xlabel(ax, 't (s)'); if i == 1, legend(ax, ["R1", "R2", "refInst"]); end
end
guardar(f, dirF);

% ---------------------------------------------------------------- 5) escalón frente a rampa
f = nueva('R2_escalon', [70 70 1300 700]); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
title(tl, 'Escalón frente a rampa de 5 °/s (0 → +8°, d = 0) y lazo lineal nominal'); nombresX = ["FC-S2", "FC-ant"];
for i = 1:2
    p = PL(string({PL.nombre}) == nombresX(i)); Pl = plantaPl(p, 0, 0);
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    for c = 1:2
        ct = {R1, R2}; ct = ct{c};
        for rp = [5 Inf]
            ct.rampa = rp; Sx = R2_simular(Pl, ct, struct('tR', 0, 'R', 8), T = 20, semilla = 2);
            ls = '-'; if isinf(rp), ls = '--'; end
            cc = col1; if c == 2, cc = col2; end
            plot(ax, Sx.t, Sx.th, ls, 'Color', cc, 'LineWidth', 1.2);
        end
    end
    yline(ax, 8 + [-0.5 0.5], 'k:'); title(ax, p.nombre); xlabel(ax, 't (s)'); ylabel(ax, '\theta (°)');
    if i == 1, legend(ax, ["R1 rampa", "R1 escalón", "R2 rampa", "R2 escalón"], 'Location', 'southeast'); end
end
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); s = tf('s');
for m = [struct('n', "FC", 'K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08), struct('n', "B", 'K', 1.282, 'b', 0.67, 'tau', 0, 'L', 0.09)]
    G = pade(tf(m.K, conv([m.tau 1], [1 m.b 0]), 'InputDelay', m.L), 4);
    Ty = feedback(G, pid(R1.kp, R1.ki, R1.kd)) * (R1.kp + R1.ki / s);
    [y, t] = step(8 * Ty, 20); plot(ax, t, y, 'LineWidth', 1.2);
end
yline(ax, 8 + [-0.5 0.5], 'k:'); legend(ax, ["FC lineal", "B lineal"]); title(ax, 'PID lineal (D sobre la medición), escalón de 8°');
xlabel(ax, 't (s)');
guardar(f, dirF);

% ---------------------------------------------------------------- 6) ciclo límite de la CF (sin fricción)
f = nueva('R2_cf_ciclo_limite', [80 80 1300 650]); tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact');
title(tl, 'Compensación de fricción en plantas SIN fricción (caso desfavorable): siempre activa frente a condicionada a |Gx| <= 0,3 °/s');
Lr = load(fullfile(dirR, 'R2_lineal.mat')); Lr = Lr.L_; nombresX = ["B-lin", "FCx1.2-lin"];
for i = 1:2
    p = PL(string({PL.nombre}) == nombresX(i)); Pl = plantaPl(p, 0, 0);
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    c = R2; c.fc_vmax = Inf; Sx = R2_simular(Pl, c, struct('tR', 0, 'R', 4), T = 30, semilla = 2);
    plot(ax, Sx.t, Sx.th, 'Color', [0.5 0.5 0.5], 'LineWidth', 1.1);
    Sx = R2_simular(Pl, R2, struct('tR', 0, 'R', 4), T = 30, semilla = 2); plot(ax, Sx.t, Sx.th, 'Color', col2, 'LineWidth', 1.3);
    yline(ax, 4 + [-0.5 0.5], 'k:'); ylim(ax, [2.5 5.5]); title(ax, p.nombre); xlabel(ax, 't (s)'); ylabel(ax, '\theta (°)');
    legend(ax, ["CF siempre activa", "CF condicionada (R2)"], 'Location', 'southeast');
end
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, Lr.df.A, abs(Lr.df.N), 'k', 'LineWidth', 1.3); yline(ax, 1.45, 'b--');
dt = Lr.df.tabla; dt = dt(dt.k_resorte == 0, :);
histogram(ax, dt.A_deg, 'BinWidth', 0.05, 'Normalization', 'count', 'FaceColor', col2);
xlabel(ax, 'A (°)'); ylabel(ax, '|N(A)| (µs/°)  /  n.º de modelos'); xlim(ax, [0 1.5]);
legend(ax, ["|N(A)| del relé (F 2, 0,25/0,1)", "Kp", "amplitud prevista del ciclo (33 modelos sin fricción)"], 'FontSize', 7);
title(ax, 'Función descriptiva de la CF sin condicionar');
guardar(f, dirF);

% ---------------------------------------------------------------- 7) perturbación
f = nueva('R2_perturbacion', [90 90 1200 600]); tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact');
title(tl, 'Escalón de par de ±5 µs a los 25 s con la barra en la referencia (0°)'); nombresX = ["FC-S2", "FC-S1"];
for i = 1:2
    p = PL(string({PL.nombre}) == nombresX(i)); Pl = plantaPl(p, -3, 0); Pl.dstep_us = 5; Pl.tdstep = 25;
    ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
    Sa = R2_simular(Pl, R1, struct('tR', 0, 'R', 0), T = 45, semilla = 3); Sb = R2_simular(Pl, R2, struct('tR', 0, 'R', 0), T = 45, semilla = 3);
    plot(ax, Sa.t, Sa.th, 'Color', col1, 'LineWidth', 1.2); plot(ax, Sb.t, Sb.th, 'Color', col2, 'LineWidth', 1.2);
    yline(ax, [-0.5 0.5], 'k:'); xline(ax, 25, 'k--'); title(ax, p.nombre + ", d +5 µs"); xlabel(ax, 't (s)'); ylabel(ax, '\theta (°)');
    legend(ax, ["R1", "R2"]);
end
guardar(f, dirF);
end

function Pl = plantaPl(p, th0, d)
    Pl = struct('K', p.K, 'b', p.b, 'tau', p.tau, 'L', p.L, 'Fc_us', p.Fc_us, 'Fs_us', p.Fs_us, 'c1', p.c1, 'H', p.H, ...
        'thr', p.thr, 'ws', p.ws, 'd0_us', d, 'th0', th0, 'esc_fase', 0.01);
end

function f = nueva(nombre, pos)
    h = findall(0, 'Type', 'figure', 'Name', nombre); if ~isempty(h), close(h); end
    f = figure('Name', nombre, 'NumberTitle', 'off', 'Color', 'w', 'Position', pos);
end

function guardar(f, dirF)
    savefig(f, fullfile(dirF, [f.Name '.fig'])); exportgraphics(f, fullfile(dirF, [f.Name '.png']), 'Resolution', 120);
end

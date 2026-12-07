function F2A_figuras_informe(A, dirSalida)
%F2A_FIGURAS_INFORME Figuras del informe final a tamaño de impresión (17 cm de ancho, 300 ppp).
%   A = salida de F2A_ejecutar_todo (usa A.TR, A.Tp, A.SIM y A.T7). Sin título general:
%   el pie de figura de LaTeX lo sustituye. Todas las curvas son medidas [C], salvo las
%   marcadas [SIM] en la figura del modelo.
%     inf_fig_modelo.png         validación del modelo: T7 en lazo abierto y B_F4 en lazo cerrado
%     inf_fig_seguimiento.png    escalera −10…+30° con el PID definitivo (θ, u e I, PWM)
%     inf_fig_perturbaciones.png corrida C con perturbaciones (θ y u)
%     inf_fig_sin_con_control.png T7 sin control frente al PID (régimen y perturbaciones)
fs = 8; lw = 0.9;
az = [0 0.30 0.70]; ro = [0.80 0.15 0.10]; gr = [0.45 0.45 0.45]; ve = [0.10 0.55 0.20]; mo = [0.55 0.20 0.65];
TR = A.TR; Tp = A.Tp; T7 = A.T7;

% ---------------------------------------------------------------- modelo
f = nueva(17, 6.2);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); prep(ax, fs);
hm = plot(ax, T7.t, T7.th, 'k', 'LineWidth', 1.2);
pls = {'B-lin', [0.65 0.65 0.65]; 'B-S1', az; 'FC-S2', ve}; hh = gobjects(1, 3);
for p = 1:3
    nl = T7.nl(strcmp({T7.nl.planta}, pls{p,1}));
    for k = 1:numel(T7.win), hh(p) = plot(ax, T7.t(T7.win{k}), nl.thsim{k}, 'Color', pls{p,2}, 'LineWidth', lw); end
end
rm = @(n) T7.modeloNL.RMSE_theta_deg(strcmp(T7.modeloNL.planta, n));
ylim(ax, [-22 10]); xlabel(ax, 't (s)'); ylabel(ax, '\theta (°)');
legend(ax, [hm hh], strrep({'medido', sprintf('[SIM] lineal B (%.1f°)', rm('B-lin')), sprintf('[SIM] B-S1 (%.1f°)', rm('B-S1')), ...
    sprintf('[SIM] FC-S2 (%.1f°)', rm('FC-S2'))}, '.', ','), 'Location', 'southwest', 'FontSize', fs - 1);
title(ax, '(a) Lazo abierto, ensayo T7 (sin control)', 'FontWeight', 'normal', 'FontSize', fs + 1);
S = A.SIM(strcmp({A.SIM.caso}, 'B_SINPERT_F4'));
ax = nexttile(tl); prep(ax, fs);
plot(ax, S.t, S.rf, ':', 'Color', ro, 'LineWidth', lw); plot(ax, S.t, S.th, 'k', 'LineWidth', 1.2);
plot(ax, S.t, S.thsim(:, 1), 'Color', az, 'LineWidth', lw); plot(ax, S.t, S.thsim(:, 2), 'Color', ve, 'LineWidth', lw);
r1 = sqrt(mean((S.thsim(:,1) - S.th).^2, 'omitnan')); r2 = sqrt(mean((S.thsim(:,2) - S.th).^2, 'omitnan'));
xlabel(ax, 't de control (s)'); ylabel(ax, '\theta (°)'); ylim(ax, [-35 35]);
legend(ax, strrep({'referencia', 'medido', sprintf('[SIM] FC-S2 (%.2f°)', r1), sprintf('[SIM] FC-S1 (%.2f°)', r2)}, '.', ','), 'Location', 'northwest', 'FontSize', fs - 1);
title(ax, '(b) Lazo cerrado con el PID R2, corrida B\_F4', 'FontWeight', 'normal', 'FontSize', fs + 1);
guardar(f, fullfile(dirSalida, 'inf_fig_modelo.png'));

% ---------------------------------------------------------------- seguimiento
r = getc(TR, 'B_SINPERT_F4'); d = r.datos; t = (0:height(d)-1)' * 0.01;
f = nueva(17, 11.5);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); prep(ax, fs);
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', lw); plot(ax, t, d.ramp, '--', 'Color', gr, 'LineWidth', lw);
plot(ax, t, d.angle, 'Color', az, 'LineWidth', lw); ylabel(ax, '\theta (°)'); ylim(ax, [-35 35]);
legend(ax, {'referencia final', 'referencia en rampa', '\theta medido'}, 'Location', 'northwest', 'FontSize', fs - 1);
title(ax, '(a) Ángulo y referencias', 'FontWeight', 'normal', 'FontSize', fs + 1);
ax = nexttile(tl); prep(ax, fs);
plot(ax, t, d.output, 'Color', mo, 'LineWidth', 0.6); plot(ax, t, d.integral, 'Color', ve, 'LineWidth', 1.3);
yline(ax, [-30 30], 'k--', 'LineWidth', lw); ylabel(ax, 'u, I (µs)'); ylim(ax, [-33 33]);
legend(ax, {'u (acción total)', 'término integral I', 'límites \pm30 µs'}, 'Location', 'northwest', 'FontSize', fs - 1);
title(ax, '(b) Acción de control', 'FontWeight', 'normal', 'FontSize', fs + 1);
ax = nexttile(tl); prep(ax, fs);
plot(ax, t, d.pwm1, 'Color', az, 'LineWidth', 0.6); plot(ax, t, d.pwm2, 'Color', ro, 'LineWidth', 0.6);
yline(ax, [1071 1178], ':', 'Color', 'k', 'LineWidth', lw);
ylabel(ax, 'PWM (µs)'); xlabel(ax, 't de control (s)'); ylim(ax, [1062 1185]);
legend(ax, {'PWM1 (motor derecho)', 'PWM2 (motor izquierdo)', 'piso PWM1 / tope PWM2'}, 'Location', 'west', 'FontSize', fs - 1);
title(ax, '(c) Señales PWM', 'FontWeight', 'normal', 'FontSize', fs + 1);
guardar(f, fullfile(dirSalida, 'inf_fig_seguimiento.png'));

% ---------------------------------------------------------------- perturbaciones (corrida C)
r = getc(TR, 'C_PERT_F1'); d = r.datos; t = (0:height(d)-1)' * 0.01;
ev = Tp(strcmp(Tp.corrida, 'C_PERT_F1'), :);
f = nueva(17, 8);
tl = tiledlayout(f, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); prep(ax, fs); sombrear(ax, ev, r, [-60 60]);
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', lw); plot(ax, t, d.angle, 'Color', az, 'LineWidth', lw);
ylim(ax, [-42 42]); ylabel(ax, '\theta (°)');
legend(ax, {'referencia final', '\theta medido'}, 'Location', 'northwest', 'FontSize', fs - 1);
title(ax, '(a) Ángulo (sombreado: perturbaciones detectadas)', 'FontWeight', 'normal', 'FontSize', fs + 1);
ax = nexttile(tl); prep(ax, fs); sombrear(ax, ev, r, [-35 35]);
plot(ax, t, d.output, 'Color', mo, 'LineWidth', 0.6); plot(ax, t, d.integral, 'Color', ve, 'LineWidth', 1.3);
yline(ax, [-30 30], 'k--', 'LineWidth', lw); ylim(ax, [-33 33]); ylabel(ax, 'u, I (µs)'); xlabel(ax, 't de control (s)');
legend(ax, {'u', 'I', 'límites \pm30 µs'}, 'Location', 'northwest', 'FontSize', fs - 1);
title(ax, '(b) Acción de control', 'FontWeight', 'normal', 'FontSize', fs + 1);
guardar(f, fullfile(dirSalida, 'inf_fig_perturbaciones.png'));

% ---------------------------------------------------------------- sin control frente a con PID
f = nueva(17, 11);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl, 1); prep(ax, fs);
yyaxis(ax, 'left'); plot(ax, T7.t, T7.th, '-', 'Color', az, 'LineWidth', lw); ylabel(ax, '\theta (°)'); ylim(ax, [-17 4]);
yyaxis(ax, 'right'); stairs(ax, T7.t, T7.u, '-', 'Color', mo, 'LineWidth', lw); ylabel(ax, 'u (µs)'); ylim(ax, [-20 20]);
ax.YAxis(1).Color = az; ax.YAxis(2).Color = mo; xlabel(ax, 't (s)');
title(ax, '(a) Sin control (T7): u en pulsos y \theta', 'FontWeight', 'normal', 'FontSize', fs + 1);
ax = nexttile(tl, 2); prep(ax, fs); cm = lines(numel(T7.win));
for k = 1:numel(T7.win)
    idx = T7.win{k}; a = idx(1); pre = T7.t >= T7.t(a) - 1 & T7.t < T7.t(a);
    plot(ax, T7.t(idx) - T7.t(a), T7.th(idx) - mean(T7.th(pre)), 'Color', cm(k, :), 'LineWidth', lw);
end
yline(ax, [-0.5 0.5], 'k:'); xlim(ax, [-1 14]); ylim(ax, [-15 15]);
xlabel(ax, 't desde el inicio del pulso (s)'); ylabel(ax, '\Delta\theta (°)');
title(ax, '(b) Sin control: los 8 pulsos (no vuelve)', 'FontWeight', 'normal', 'FontSize', fs + 1);
r = getc(TR, 'B_SINPERT_F3'); d = r.datos; t = (0:height(d)-1)' * 0.01;
ax = nexttile(tl, 3); prep(ax, fs);
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', lw); plot(ax, t, d.angle, 'Color', az, 'LineWidth', lw);
yline(ax, [-0.5 0.5], 'k:'); xlabel(ax, 't de control (s)'); ylabel(ax, '\theta (°)'); ylim(ax, [-5.2 1.2]);
legend(ax, {'referencia 0°', '\theta medido', 'banda \pm0,5°'}, 'Location', 'southeast', 'FontSize', fs - 1);
title(ax, '(c) Con PID: regulación en 0° (B\_F3)', 'FontWeight', 'normal', 'FontSize', fs + 1);
ax = nexttile(tl, 4); prep(ax, fs);
sel = eventosRegimen(TR, Tp); cm = lines(height(sel));
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); d = r.datos; i0 = inicioEvento(r, sel(k, :)); iFin = finTramo(r, sel(k, :));
    w = max(1, i0 - 100):min([height(d), i0 + 1400, iFin]);
    plot(ax, (w - i0) * 0.01, d.angle(w) - d.reference_final(w), 'Color', cm(k, :), 'LineWidth', lw);
end
yline(ax, [-0.5 0.5], 'k:'); xlim(ax, [-1 14]); ylim(ax, [-50 56]);
xlabel(ax, 't desde la perturbación (s)'); ylabel(ax, '\theta - REF (°)');
title(ax, sprintf('(d) Con PID: %d perturbaciones de %.0f–%.0f° (C y D)', height(sel), ...
    min(abs(sel.desviacion_pico_deg)), max(abs(sel.desviacion_pico_deg))), 'FontWeight', 'normal', 'FontSize', fs + 1);
guardar(f, fullfile(dirSalida, 'inf_fig_sin_con_control.png'));
end

% =========================================================================
function f = nueva(w, h)
f = figure('Visible', 'off', 'Color', 'w', 'Units', 'centimeters', 'Position', [1 1 w h]);
end
function prep(ax, fs)
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); ax.FontSize = fs;
end
function guardar(f, archivo)
exportgraphics(f, archivo, 'Resolution', 300); close(f);
end
function r = getc(TR, nombre)
r = TR(strcmp({TR.corrida}, char(nombre)));
end
function i0 = inicioEvento(r, ev)
q = sscanf(regexprep(char(ev.tramo), '.*_T(\d+)_.*', '$1'), '%d');
a = find(r.datos.number >= r.cambios(q, 1), 1);
i0 = a + round(ev.t_inicio_en_tramo_s * 100);
end
function b = finTramo(r, ev)
q = sscanf(regexprep(char(ev.tramo), '.*_T(\d+)_.*', '$1'), '%d');
if q < size(r.cambios, 1), b = find(r.datos.number >= r.cambios(q + 1, 1), 1) - 1; else, b = height(r.datos); end
end
function sombrear(ax, ev, r, yl)
for k = 1:height(ev)
    i0 = inicioEvento(r, ev(k, :)); t0 = (i0 - 1) * 0.01;
    if ~isnan(ev.t_recuperacion_05deg_s(k)), t1 = t0 + ev.t_recuperacion_05deg_s(k);
    elseif ~isnan(ev.t_retorno_2deg_s(k)), t1 = t0 + ev.t_retorno_2deg_s(k);
    else, t1 = t0 + 3; end
    patch(ax, [t0 t1 t1 t0], [yl(1) yl(1) yl(2) yl(2)], [1 0.85 0.4], 'FaceAlpha', 0.35, 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end
function sel = eventosRegimen(TR, Tp)
sel = Tp((Tp.conjunto == "Ensayo_con_perturbacion" | Tp.conjunto == "Ensayo_Perturbacion_10_-10") & Tp.recuperado & ~Tp.interrumpido_por_nuevo_impulso, :);
ok = false(height(sel), 1);
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); i0 = inicioEvento(r, sel(k, :)); wp = max(1, i0 - 100):i0;
    ok(k) = max(abs(r.datos.angle(wp) - r.datos.reference_final(wp))) <= 0.6;
end
sel = sel(ok, :);
end

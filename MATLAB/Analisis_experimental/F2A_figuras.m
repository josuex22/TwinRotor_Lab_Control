function F2A_figuras(TR, Tp, TR204, LA, SIM, T7, dirSalida, conTitulo) %#ok<INUSD> (LA: P03A, solo en tablas desde la incorporación de T7)
%F2A_FIGURAS Las 5 figuras del análisis experimental de la Fase 2 (PNG en figuras\).
%   Todas salen de los datos medidos, salvo las curvas [SIMULADO] de la figura 5.
%   F1 seguimiento angular con 30 µs, sin perturbaciones (escalera −10…+30)
%   F2 respuesta y recuperación ante perturbaciones (C) + eventos superpuestos (C y D)
%   F3 acción de control y saturación: 20 µs (REF45, ±30 del 28/11) frente a 30 µs
%   F4 sin control (T7, lazo abierto, 25/11) frente a con PID (REF 0 y perturbaciones, 30 µs)
%   F5 modelo empírico: lazo cerrado (B_F4, K3) y lazo abierto (T7) [SIMULADO]
R = F2A_rutas();
if nargin >= 7 && ~isempty(dirSalida), R.fig = dirSalida; end
if nargin < 8, conTitulo = true; end
setappdata(groot, 'F2A_conTitulo', conTitulo);
set(groot, 'defaultAxesFontSize', 9);
az = [0 0.30 0.70]; ro = [0.80 0.15 0.10]; gr = [0.45 0.45 0.45]; ve = [0.10 0.55 0.20]; mo = [0.55 0.20 0.65];

% ===================================================================== F1
r = getc(TR, 'B_SINPERT_F4'); d = r.datos; t = (0:height(d)-1)' * 0.01;
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1300 900]);
tl = tiledlayout(f, 3, 1, 'TileSpacing', 'compact');
tituloGeneral(tl, {'Figura 1. Seguimiento de referencias con el PID R2 (perfil 204) y autoridad u \in [−30, 30] µs, sin perturbaciones', ...
    'Corrida B\_SINPERT\_F4 (03/12/2026, FW 2.0.5-U): escalera −10 → −20 → −30 → 0 → +10 → +20 → +30°, sin reiniciar el controlador'}, 'FontSize', 10);
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', 1.2);
plot(ax, t, d.ramp, '--', 'Color', gr);
plot(ax, t, d.angle, 'Color', az, 'LineWidth', 1.1);
ylabel(ax, '\theta (°)'); legend(ax, {'referencia final', 'referencia en rampa (10 °/s)', '\theta medido'}, 'Location', 'northwest');
title(ax, '(a) Ángulo medido frente a la referencia', 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.output, 'Color', mo); plot(ax, t, d.integral, 'Color', ve, 'LineWidth', 1.2);
yline(ax, [-30 30], 'k--', {'u_{lo} = −30', 'u_{hi} = +30'}); yline(ax, [-20 20], ':', 'Color', gr);
ylabel(ax, 'µs'); legend(ax, {'u (acción total)', 'término integral I', 'límites ±30 µs', '', 'límites anteriores ±20 µs'}, 'Location', 'northwest');
title(ax, '(b) Acción de control: u = uP + I + uD + uFF + uFC (medida en la trama)', 'FontWeight', 'normal');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.pwm1, 'Color', az); plot(ax, t, d.pwm2, 'Color', ro);
yline(ax, [1071 1131], '--', 'Color', az); yline(ax, [1118 1178], '--', 'Color', ro); yline(ax, 1158, ':', 'Color', gr);
ylabel(ax, 'PWM (µs)'); xlabel(ax, 'tiempo de control (s)');
legend(ax, {'PWM1, motor derecho = 1101 + u', 'PWM2, motor izquierdo = 1148 − u', 'PWM1: 1071–1131', '', 'PWM2: 1118–1178', '', 'tope anterior de PWM2 (1158)'}, 'Location', 'eastoutside');
title(ax, '(c) Señales PWM de ambos motores y sus límites', 'FontWeight', 'normal');
guardar(f, fullfile(R.fig, 'F2A_fig1_seguimiento_30us_sin_perturbaciones.png'));

% ===================================================================== F2
r = getc(TR, 'C_PERT_F1'); d = r.datos; t = (0:height(d)-1)' * 0.01;
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1400 950]);
tl = tiledlayout(f, 3, 2, 'TileSpacing', 'compact');
tituloGeneral(tl, {'Figura 2. Rechazo de perturbaciones externas con el mismo PID (perfil 204) y u \in [−30, 30] µs', ...
    'Izquierda: corrida C\_PERT\_F1 completa (03/12/2026; zonas sombreadas = perturbaciones detectadas). Derecha: todos los eventos de C y D alineados en su inicio'}, 'FontSize', 10);
ev = Tp(Tp.corrida == "C_PERT_F1", :);
ax1 = nexttile(tl, 1); hold(ax1, 'on'); grid(ax1, 'on');
sombrear(ax1, ev, r, [-60 60]);
plot(ax1, t, d.reference_final, 'Color', ro, 'LineWidth', 1.2); plot(ax1, t, d.angle, 'Color', az);
ylim(ax1, [-45 45]); ylabel(ax1, '\theta (°)'); legend(ax1, {'referencia final', '\theta medido'}, 'Location', 'northwest');
title(ax1, '(a) Ángulo frente a la referencia (−10…+30° con perturbaciones)', 'FontWeight', 'normal');
ax2 = nexttile(tl, 3); hold(ax2, 'on'); grid(ax2, 'on');
sombrear(ax2, ev, r, [-35 35]);
plot(ax2, t, d.output, 'Color', mo); plot(ax2, t, d.integral, 'Color', ve, 'LineWidth', 1.2);
yline(ax2, [-30 30], 'k--'); ylim(ax2, [-35 35]); ylabel(ax2, 'µs');
legend(ax2, {'u (acción total)', 'término integral I', 'límites ±30 µs'}, 'Location', 'northwest');
title(ax2, '(b) Acción de control: satura brevemente en cada perturbación', 'FontWeight', 'normal');
ax3 = nexttile(tl, 5); hold(ax3, 'on'); grid(ax3, 'on');
sombrear(ax3, ev, r, [1060 1185]);
plot(ax3, t, d.pwm1, 'Color', az); plot(ax3, t, d.pwm2, 'Color', ro); yline(ax3, 1178, '--', 'Color', ro); yline(ax3, 1071, '--', 'Color', az);
ylim(ax3, [1060 1185]); ylabel(ax3, 'PWM (µs)'); xlabel(ax3, 'tiempo de control (s)');
legend(ax3, {'PWM1 (derecho)', 'PWM2 (izquierdo)', 'tope PWM2 1178', 'piso PWM1 1071'}, 'Location', 'northwest');
title(ax3, '(c) PWM de ambos motores', 'FontWeight', 'normal');
% eventos superpuestos (C y D, recuperados y no interrumpidos)
ax4 = nexttile(tl, 2, [2 1]); hold(ax4, 'on'); grid(ax4, 'on');
ax5 = nexttile(tl, 6); hold(ax5, 'on'); grid(ax5, 'on');
sel = Tp((Tp.conjunto == "Ensayo_con_perturbacion" | Tp.conjunto == "Ensayo_Perturbacion_10_-10") & Tp.recuperado & ~Tp.interrumpido_por_nuevo_impulso, :);
% solo eventos que empiezan desde el régimen (|θ − REF| ≤ 0,6° al inicio), no los
% segundos impulsos de una secuencia encadenada; cada traza termina con su tramo
okk = false(height(sel), 1);
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); i0 = inicioEvento(r, sel(k, :));
    wp = max(1, i0 - 100):i0;
    okk(k) = max(abs(r.datos.angle(wp) - r.datos.reference_final(wp))) <= 0.6;
end
sel = sel(okk, :);
cm = lines(height(sel));
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); d = r.datos;
    i0 = inicioEvento(r, sel(k, :)); iFin = finTramo(r, sel(k, :));
    w = max(1, i0 - 100):min([height(d), i0 + 1500, iFin]); tt = (w - i0) * 0.01;
    plot(ax4, tt, d.angle(w) - d.reference_final(w), 'Color', cm(k, :));
    plot(ax5, tt, d.output(w), 'Color', cm(k, :));
end
yline(ax4, [-0.5 0.5], 'k:'); xline(ax4, 0, 'k-');
ylabel(ax4, '\theta − REF (°)'); xlim(ax4, [-1 15]);
title(ax4, sprintf('(d) %d eventos que parten del régimen (C y D): pico de %.0f–%.0f°, vuelta a ±0,5° en %.1f–%.1f s', ...
    height(sel), min(abs(sel.desviacion_pico_deg)), max(abs(sel.desviacion_pico_deg)), ...
    min(sel.t_recuperacion_05deg_s), max(sel.t_recuperacion_05deg_s)), 'FontWeight', 'normal');
yline(ax5, [-30 30], 'k--'); xlim(ax5, [-1 15]); ylabel(ax5, 'u (µs)'); xlabel(ax5, 'tiempo desde el inicio de la perturbación (s)');
title(ax5, '(e) Acción de control durante esos eventos', 'FontWeight', 'normal');
guardar(f, fullfile(R.fig, 'F2A_fig2_rechazo_perturbaciones.png'));

% ===================================================================== F3
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1400 850]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
tituloGeneral(tl, {'Figura 3. Autoridad de actuación: saturación con u \in [−20, 20] µs frente a u \in [−30, 30] µs (mismo PID, perfil 204)', ...
    'Izquierda: REF −45° con ±20 µs (03/12, A\_REF45\_P1). Derecha: tramos a −30° alineados en el cambio de referencia'}, 'FontSize', 10);
r = getc(TR, 'A_REF45_P1_F1'); d = r.datos; t = (0:height(d)-1)' * 0.01;
ax = nexttile(tl, 1); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', 1.2); plot(ax, t, d.ramp, '--', 'Color', gr); plot(ax, t, d.angle, 'Color', az, 'LineWidth', 1.1);
ylabel(ax, '\theta (°)'); legend(ax, {'referencia final', 'rampa', '\theta medido'}, 'Location', 'southwest');
title(ax, '(a) ±20 µs, REF −45°: la barra se detiene en ≈ −33° (parada por el vigilante)', 'FontWeight', 'normal');
ax = nexttile(tl, 3); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.output, 'Color', mo); plot(ax, t, d.integral, 'Color', ve, 'LineWidth', 1.2); yline(ax, [-20 20], 'k--');
area(ax, t, -20 * d.saturated, 'FaceColor', ro, 'FaceAlpha', 0.15, 'EdgeColor', 'none');
ylabel(ax, 'µs'); xlabel(ax, 'tiempo de control (s)'); legend(ax, {'u', 'I', 'límites ±20 µs', '', 'saturación'}, 'Location', 'southwest');
title(ax, '(b) u saturada en −20 µs durante 6,4 s sin progreso', 'FontWeight', 'normal');
casos = {TR204, 'P204_A30_F1', 2, '20 µs A30-204 (28/11), salto −60,3°', [0.2 0.5 0.9]; ...
         TR204, 'P204_K3_F1', 2, '20 µs K3 (28/11), salto −60,4°', [0.1 0.3 0.6]; ...
         TR, 'B_SINPERT_F2', 1, '30 µs B\_F2 (03/12), salto −46,2°', [0.9 0.4 0.1]; ...
         TR, 'B_SINPERT_F1', 2, '30 µs B\_F1 (03/12), salto −30,4°', [0.7 0.1 0.1]};
ax3 = nexttile(tl, 2); hold(ax3, 'on'); grid(ax3, 'on');
ax4 = nexttile(tl, 4); hold(ax4, 'on'); grid(ax4, 'on');
for k = 1:size(casos, 1)
    r = getc(casos{k,1}, casos{k,2}); d = r.datos;
    a = find(d.number >= r.cambios(casos{k,3}, 1), 1);
    w = a:min(height(d), a + 1700); tt = (w - a) * 0.01;   % 17 s: antes de la 1.ª perturbación de B_F2 (17,6 s)
    plot(ax3, tt, d.angle(w), 'Color', casos{k,5}, 'LineWidth', 1.1);
    plot(ax4, tt, d.output(w), 'Color', casos{k,5});
end
yline(ax3, [-30.5 -29.5], 'k:'); ylabel(ax3, '\theta (°)'); ylim(ax3, [-45 35]);
legend(ax3, casos(:,4), 'Location', 'northeast');
title(ax3, '(c) Llegada a −30°: primera entrada en ±0,5° en 13,4–13,5 s (20 µs) y 11,0–11,4 s (30 µs)', 'FontWeight', 'normal');
yline(ax4, [-20 -30], 'k--', {'−20', '−30'}); ylim(ax4, [-32 15]);
ylabel(ax4, 'u (µs)'); xlabel(ax4, 'tiempo desde el cambio de referencia (s)');
title(ax4, '(d) Sostén en −30°: −13,1 / −15,5 µs con u_{lo} = −20; −16,6 / −19,7 µs con u_{lo} = −30', 'FontWeight', 'normal');
guardar(f, fullfile(R.fig, 'F2A_fig3_autoridad_20us_vs_30us.png'));

% ===================================================================== F4
% Sin control: ensayo T7 (25/11, lazo abierto, pulsos de u). Con control: PID perfil 204, ±30 µs (03/12).
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1450 900]);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact');
tituloGeneral(tl, {'Figura 4. Sistema sin control (lazo abierto) frente al sistema con el PID R2 (perfil 204)', ...
    'Arriba: ensayo T7 (25/11/2026), pulsos de u = ±6–8 µs con base 1075/1130 y sin realimentación. Abajo: PID con u \in [−30, 30] µs (03/12/2026)'}, 'FontSize', 10);
ax = nexttile(tl, 1); hold(ax, 'on'); grid(ax, 'on');
yyaxis(ax, 'left'); plot(ax, T7.t, T7.th, '-', 'Color', az, 'LineWidth', 1.1); ylabel(ax, '\theta (°)');
yline(ax, mean(T7.th(T7.t < 10)), ':', 'Color', az);
yyaxis(ax, 'right'); stairs(ax, T7.t, T7.u, '-', 'Color', mo); ylabel(ax, 'u (µs)'); ylim(ax, [-20 20]);
ax.YAxis(1).Color = az; ax.YAxis(2).Color = mo;
xlabel(ax, 'tiempo (s)'); legend(ax, {'\theta medido', 'reposo inicial (0–10 s)', 'u aplicada (pulsos)'}, 'Location', 'southwest');
title(ax, sprintf('(a) Sin control: el reposo pasa de %.1f° a %.1f° y cada pulso deja la barra desplazada', ...
    mean(T7.th(T7.t < 10)), mean(T7.th(T7.t > 120))), 'FontWeight', 'normal');
ax = nexttile(tl, 2); hold(ax, 'on'); grid(ax, 'on');
cm = lines(numel(T7.win));
for k = 1:numel(T7.win)
    idx = T7.win{k}; a = idx(1); pre = T7.t >= T7.t(a) - 1 & T7.t < T7.t(a);
    plot(ax, T7.t(idx) - T7.t(a), T7.th(idx) - mean(T7.th(pre)), 'Color', cm(k, :), 'LineWidth', 1);
end
yline(ax, [-0.5 0.5], 'k:'); ylim(ax, [-16 16]); xlim(ax, [-1 15]);
legend(ax, compose('pulso %d: u = %+d µs', (1:numel(T7.win))', T7.pulsos.u_us), 'Location', 'eastoutside', 'FontSize', 7);
xlabel(ax, 'tiempo desde el inicio del pulso (s)'); ylabel(ax, '\theta − \theta antes del pulso (°)');
title(ax, sprintf('(b) Sin control: %d de 8 pulsos dejan un desplazamiento permanente de 1,9–8,2°', ...
    sum(abs(T7.pulsos.desplazamiento_residual_deg) >= 0.5)), 'FontWeight', 'normal');
r = getc(TR, 'B_SINPERT_F3'); d = r.datos; t = (0:height(d)-1)' * 0.01;
ax = nexttile(tl, 3); hold(ax, 'on'); grid(ax, 'on');
plot(ax, t, d.reference_final, 'Color', ro, 'LineWidth', 1.2); plot(ax, t, d.angle, 'Color', az, 'LineWidth', 1.1);
yline(ax, [-0.5 0.5], 'k:');
xlabel(ax, 'tiempo de control (s)'); ylabel(ax, '\theta (°)');
legend(ax, {'referencia 0°', '\theta medido', 'banda ±0,5°'}, 'Location', 'southeast');
title(ax, '(c) Con el PID (B\_SINPERT\_F3): desde −4,9° entra en ±0,5° a los 3,1 s y se mantiene (e medio 3 s = 0,15°)', 'FontWeight', 'normal');
ax = nexttile(tl, 4); hold(ax, 'on'); grid(ax, 'on');
sel = eventosRegimen(TR, Tp); cm = lines(height(sel));
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); d = r.datos; i0 = inicioEvento(r, sel(k, :)); iFin = finTramo(r, sel(k, :));
    w = max(1, i0 - 100):min([height(d), i0 + 1500, iFin]);
    plot(ax, (w - i0) * 0.01, d.angle(w) - d.reference_final(w), 'Color', cm(k, :));
end
yline(ax, [-0.5 0.5], 'k:'); xlim(ax, [-1 15]); ylim(ax, [-50 56]);
xlabel(ax, 'tiempo desde el inicio de la perturbación (s)'); ylabel(ax, '\theta − REF (°)');
title(ax, sprintf('(d) Con el PID (C y D): %d perturbaciones de %.0f–%.0f° vuelven a ±0,5° en %.1f–%.1f s', height(sel), ...
    min(abs(sel.desviacion_pico_deg)), max(abs(sel.desviacion_pico_deg)), min(sel.t_recuperacion_05deg_s), max(sel.t_recuperacion_05deg_s)), 'FontWeight', 'normal');
guardar(f, fullfile(R.fig, 'F2A_fig4_sin_control_vs_con_PID.png'));

% ===================================================================== F5
f = figure('Visible', 'off', 'Color', 'w', 'Position', [0 0 1900 800]);
sel = [2 4];
tl = tiledlayout(f, 2, numel(sel) + 1, 'TileSpacing', 'compact');
tituloGeneral(tl, {'Figura 5. Validación del modelo empírico: \theta medido frente a simulado [SIMULADO] desde las condiciones iniciales reales', ...
    'Columnas 1–2: lazo cerrado (R2\_simular, controlador y actuador reales). Columna 3: lazo abierto, ensayo T7 independiente (u medida como entrada, misma planta)'}, 'FontSize', 10);
for q = 1:numel(sel)
    S = SIM(sel(q));
    ax = nexttile(tl, q); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, S.t, S.rf, 'Color', ro); plot(ax, S.t, S.th, 'k', 'LineWidth', 1.3);
    plot(ax, S.t, S.thsim(:, 1), 'Color', az); plot(ax, S.t, S.thsim(:, 2), 'Color', ve);
    ylabel(ax, '\theta (°)');
    rm1 = sqrt(mean((S.thsim(:,1) - S.th).^2, 'omitnan')); rm2 = sqrt(mean((S.thsim(:,2) - S.th).^2, 'omitnan'));
    legend(ax, {'referencia', 'medido', sprintf('[SIM] FC-S2 (RMSE %.2f°)', rm1), sprintf('[SIM] FC-S1 (RMSE %.2f°)', rm2)}, 'Location', 'northwest');
    title(ax, sprintf('(%c) %s: %s', 'a' + q - 1, strrep(S.caso, '_', '\_'), S.desc), 'FontWeight', 'normal');
    ax = nexttile(tl, q + numel(sel) + 1); hold(ax, 'on'); grid(ax, 'on');
    plot(ax, S.t, S.thsim(:, 1) - S.th, 'Color', az); plot(ax, S.t, S.thsim(:, 2) - S.th, 'Color', ve);
    yline(ax, 0, 'k'); yline(ax, [-0.5 0.5], 'k:');
    ylabel(ax, 'simulado − medido (°)'); xlabel(ax, 'tiempo de control (s)');
    title(ax, sprintf('(%c) Residuo', 'd' + q - 1), 'FontWeight', 'normal');
end
% T7 en lazo abierto: cada ventana de pulso se simula desde su estado medido
ax = nexttile(tl, 3); hold(ax, 'on'); grid(ax, 'on'); ax2 = nexttile(tl, 6); hold(ax2, 'on'); grid(ax2, 'on');
hm = plot(ax, T7.t, T7.th, 'k', 'LineWidth', 1.3);
pls = {'B-lin', [0.6 0.6 0.6]; 'B-S1', az; 'FC-S2', ve}; hh = gobjects(1, size(pls, 1));
for p = 1:size(pls, 1)
    nl = T7.nl(strcmp({T7.nl.planta}, pls{p,1}));
    for k = 1:numel(T7.win)
        idx = T7.win{k};
        hh(p) = plot(ax, T7.t(idx), nl.thsim{k}, 'Color', pls{p,2});
        plot(ax2, T7.t(idx), nl.thsim{k} - T7.th(idx), 'Color', pls{p,2});
    end
end
rmT = T7.modeloNL.RMSE_theta_deg;
legend(ax, [hm, hh], [{'medido'}, compose('[SIM] %s (RMSE %.2f°)', string(pls(:,1)), rmT(cellfun(@(s) find(strcmp(T7.modeloNL.planta, s)), pls(:,1))))'], ...
    'Location', 'southwest');
ylabel(ax, '\theta (°)'); title(ax, '(c) T7, lazo abierto: las plantas con fricción (B-S1, FC-S2) reproducen la respuesta', 'FontWeight', 'normal');
yline(ax2, 0, 'k'); yline(ax2, [-0.5 0.5], 'k:'); ylim(ax2, [-8 8]);
ylabel(ax2, 'simulado − medido (°)'); xlabel(ax2, 'tiempo (s)'); title(ax2, '(f) Residuo (B-lin, sin fricción, en gris)', 'FontWeight', 'normal');
guardar(f, fullfile(R.fig, 'F2A_fig5_modelo_vs_medido.png'));
end

function sel = eventosRegimen(TR, Tp)
% Eventos de C y D con recuperación completa que empiezan desde el régimen (|θ − REF| ≤ 0,6° el segundo previo).
sel = Tp((Tp.conjunto == "Ensayo_con_perturbacion" | Tp.conjunto == "Ensayo_Perturbacion_10_-10") & Tp.recuperado & ~Tp.interrumpido_por_nuevo_impulso, :);
ok = false(height(sel), 1);
for k = 1:height(sel)
    r = getc(TR, sel.corrida(k)); i0 = inicioEvento(r, sel(k, :)); wp = max(1, i0 - 100):i0;
    ok(k) = max(abs(r.datos.angle(wp) - r.datos.reference_final(wp))) <= 0.6;
end
sel = sel(ok, :);
end

% -------------------------------------------------------------------------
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

function tituloGeneral(tl, varargin)
% Título general de la figura (se omite en las versiones para el informe, donde lo da el pie de LaTeX).
if getappdata(groot, 'F2A_conTitulo'), title(tl, varargin{:}); end
end

function guardar(f, archivo)
exportgraphics(f, archivo, 'Resolution', 130);
close(f);
end

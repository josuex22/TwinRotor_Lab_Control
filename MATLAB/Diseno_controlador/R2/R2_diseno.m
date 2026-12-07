function D = R2_diseno(etapa, opciones)
%R2_DISENO  Diseño y evaluación de R2 (etapas; guarda en ..\resultados\R2_<etapa>.mat y .csv).
%   "individual"  R1 y cada mejora por separado y en conjunto (valores iniciales del revisor)
%   "optimizar"   barrido de los parámetros de las mejoras (conjunto reducido) y refinamiento
%   "final"       R1 frente a R2 en el conjunto completo, ruido, asimetría y escalones de d
%   "secuencias"  cambios consecutivos de referencia sin reiniciar el controlador (firmware 2.0.1)
%   "escalon"     respuesta al escalón frente a rampa (amortiguamiento, sobreimpulso, transitorio)
%   "lineal"      márgenes del lazo lineal (familia de 33 modelos + resortes identificados) y
%                 función descriptiva de la compensación de fricción
%   No usa clear ni cambia la carpeta actual.
arguments
    etapa (1,1) string
    opciones.R2 struct = struct()
end
aqui = fileparts(mfilename('fullpath')); dirRes = fullfile(fileparts(aqui), 'resultados');
R1 = struct('kp', 1.45, 'ki', 0.40, 'kd', 1.00, 'rampa', 5);
completo = struct('plantas', 1:10, 'd', [-6 -3 0 3 6], 'ref', [-10 -8 -6 -4 0 4 6 8 10], 'th0', [-9 -4 0 4 9]);
switch etapa
    case "individual"
        V = variantesIniciales(R1);
        filas = {}; D.T = struct();
        for i = 1:numel(V)
            T = R2_banco(V(i).ct, completo);
            D.T.(V(i).id) = T;
            filas{end + 1} = R2_resumen(T, V(i).nombre); %#ok<AGROW>
        end
        D.variantes = V; D.resumen = vertcat(filas{:});
        mostrar(D.resumen);
        writetable(D.resumen, fullfile(dirRes, 'R2_individual_resumen.csv'));
        save(fullfile(dirRes, 'R2_individual.mat'), 'D', '-v7.3');
    case "optimizar"
        % Barrido en un conjunto reducido (las 10 plantas, d -5/0/5, ref -8/-4/0/4/8, θ0 -9/0/9).
        red = struct('plantas', 1:10, 'd', [-5 0 5], 'ref', [-8 -4 0 4 8], 'th0', [-9 0 9]);
        [cg, vg, Fg, hg, rg] = ndgrid([0 0.25 0.4 0.55 0.8], [0.3 1 Inf], [0 2 3 4 5], 1:3, [false true]);
        hist = [0.5 0.25; 0.5 0.1; 0.3 0.1];
        n = numel(cg); filas = cell(n, 1);
        for i = 1:n
            c = R1; c.cff = cg(i); c.ff_modo = 1; c.vci = vg(i); c.Ffc = Fg(i);
            c.fc_on = hist(hg(i), 1); c.fc_off = hist(hg(i), 2); c.congela_rampa = rg(i);
            T = R2_banco(c, red);
            Rs = R2_resumen(T, "");
            filas{i} = filaOpt(c, Rs);
        end
        D.barrido = vertcat(filas{:});
        D.barrido = sortrows(D.barrido, 'puntaje', 'descend');
        disp(D.barrido(1:25, :));
        writetable(D.barrido, fullfile(dirRes, 'R2_optimizar_barrido.csv'));
        save(fullfile(dirRes, 'R2_optimizar.mat'), 'D');
    case "refinar"
        % Refinamiento en el conjunto COMPLETO alrededor de CR + CF 2 µs. Puntaje: éxito medio por
        % planta (las 10 con el mismo peso), con restricción de oscilación sostenida <= 0,5° en las
        % plantas identificadas y optimistas y sin saturación sostenida.
        PL = R2_plantas();
        [Fg, hg, cg, vg] = ndgrid([1.5 2 2.5], 1:4, [0 0.15 0.25], [Inf 2]);
        hist = [0.3 0.1; 0.4 0.15; 0.3 0.15; 0.25 0.1];
        base = {R1, setf(R1, 'congela_rampa', true)};
        n = numel(Fg); filas = cell(n + 2, 1);
        for i = 1:n + 2
            if i <= 2, c = base{i};
            else
                k = i - 2; c = R1; c.congela_rampa = true; c.Ffc = Fg(k); c.fc_on = hist(hg(k), 1);
                c.fc_off = hist(hg(k), 2); c.cff = cg(k); c.vci = vg(k);
            end
            T = R2_banco(c, completo);
            filas{i} = filaPlanta(c, T, PL);
        end
        D.refinado = vertcat(filas{:});
        D.refinado = sortrows(D.refinado, 'puntaje', 'descend');
        disp(D.refinado(1:min(20, height(D.refinado)), :));
        writetable(D.refinado, fullfile(dirRes, 'R2_refinado.csv'));
        save(fullfile(dirRes, 'R2_refinado.mat'), 'D');
    case "final"
        C = candidatos(R1);
        PL = R2_plantas(); filas = {}; plantaT = {}; pert = {};
        casos = {struct('nombre', "base"), struct('nombre', "z0 +H/2", 'z0frac', 0.5), struct('nombre', "z0 -H/2", 'z0frac', -0.5), ...
            struct('nombre', "asim +10 %", 'asim', 0.1), struct('nombre', "asim -10 %", 'asim', -0.1), ...
            struct('nombre', "semilla 2", 'semilla', 2), struct('nombre', "semilla 3", 'semilla', 3)};
        for i = 1:numel(C)
            for q = 1:numel(casos)
                cs = casos{q}; cj = completo;
                if isfield(cs, 'z0frac'), cj.z0frac = cs.z0frac; end
                as = 0; if isfield(cs, 'asim'), as = cs.asim; end
                se = 1; if isfield(cs, 'semilla'), se = cs.semilla; end
                T = R2_banco(C(i).ct, cj, asim = as, semilla = se);
                Rs = R2_resumen(T, C(i).nombre); Rs.caso = repmat(cs.nombre, height(Rs), 1);
                filas{end + 1} = Rs; %#ok<AGROW>
                if q == 1
                    f = filaPlanta(C(i).ct, T, PL); f.controlador = C(i).nombre; plantaT{end + 1} = f; %#ok<AGROW>
                    D.T.(C(i).id) = T;
                end
            end
            pert{end + 1} = perturbacion(C(i)); %#ok<AGROW>
        end
        D.candidatos = C; D.resumen = vertcat(filas{:}); D.por_planta = vertcat(plantaT{:}); D.perturbacion = vertcat(pert{:});
        mostrar(D.resumen(D.resumen.caso == "base", :));
        disp(groupsummary(D.resumen(D.resumen.grupo == "todas", :), 'controlador', {'min', 'max'}, 'exito_pct'));
        disp(D.por_planta(:, {'controlador', 'exito_medio_plantas', 'exito_min_ident', 'exito_medio_ident', 'exito_min_plantas', 'osc_max_primarias'}));
        disp(D.perturbacion);
        writetable(D.resumen, fullfile(dirRes, 'R2_final_resumen.csv'));
        writetable(splitvars(D.por_planta), fullfile(dirRes, 'R2_final_por_planta.csv'));
        writetable(D.perturbacion, fullfile(dirRes, 'R2_final_perturbacion.csv'));
        save(fullfile(dirRes, 'R2_final.mat'), 'D', '-v7.3');
    case "refinar2"
        % Con la CF condicionada a la velocidad: barrido de FF, IC, F, histéresis y fc_vmax. Restricción:
        % oscilación sostenida <= 0,5° también en las plantas sin fricción (verificación).
        PL = R2_plantas(); pv = find(string({PL.grupo}) == "verificacion" | string({PL.nombre}) == "B-lin");
        cv = struct('plantas', pv, 'd', [-3 0 3], 'ref', [-8 -4 0 4 8], 'th0', [-9 0 9]);
        [cg, vg, Fg, hg, mg] = ndgrid([0 0.15 0.3], [Inf 2 1], [2 2.5 3], 1:2, [0.3 0.5]);
        hist = [0.25 0.1; 0.3 0.1]; n = numel(cg); filas = cell(n, 1);
        for i = 1:n
            c = R1; c.congela_rampa = true; c.cff = cg(i); c.vci = vg(i); c.Ffc = Fg(i);
            c.fc_on = hist(hg(i), 1); c.fc_off = hist(hg(i), 2); c.fc_vmax = mg(i);
            Tv = R2_banco(c, cv); Tc = R2_banco(c, completo);
            f = filaPlanta(c, Tc, PL);
            f.fc_vmax = mg(i); f.osc_max_sin_friccion = max(Tv.osc_amp_deg);
            f.exito_min_sin_friccion = min(arrayfun(@(p) 100 * mean(Tv.cumple(Tv.ip == p & Tv.alcanzable)), pv));
            f.puntaje = f.exito_medio_plantas - 100 * (f.osc_max_primarias > 0.5 || f.osc_max_sin_friccion > 0.5);
            filas{i} = f;
        end
        D.barrido = sortrows(vertcat(filas{:}), 'puntaje', 'descend');
        disp(D.barrido(1:20, {'cff', 'vci', 'Ffc', 'fc_on', 'fc_off', 'fc_vmax', 'puntaje', 'exito_medio_plantas', ...
            'exito_min_ident', 'exito_medio_ident', 'exito_min_plantas', 'osc_max_primarias', 'osc_max_sin_friccion', ...
            'exito_min_sin_friccion', 'ts_p90', 'ess_p90', 'sobre_p90'}));
        writetable(splitvars(D.barrido), fullfile(dirRes, 'R2_refinado2.csv'));
        save(fullfile(dirRes, 'R2_refinado2.mat'), 'D');
    case "secuencias"
        % Tres referencias por corrida (0, 18 y 36 s; 55 s de control, el máximo de 2.0.1), sin reiniciar
        % el controlador: la referencia vigente cambia y refInst va en rampa desde su valor actual.
        Rq = [4 -4 0; -4 4 0; 6 -6 0; -8 8 4; 10 0 -10; 0 8 -8];
        cj = struct('plantas', 1:10, 'd', [-3 0 3], 'ref', 1:size(Rq, 1), 'th0', [-9 0 9], 'R', Rq, 'tR', [0 18 36], 'T', 55);
        C = candidatos(R1); C = C(ismember([C.id], ["R1", "CR", "R2"]));
        filas = {}; D.T = struct();
        for i = 1:numel(C)
            T = R2_banco(C(i).ct, cj); D.T.(C(i).id) = T;
            for m = 1:3
                Rs = R2_resumen(T(T.tramo == m, :), C(i).nombre); Rs.tramo = repmat(m, height(Rs), 1);
                filas{end + 1} = Rs; %#ok<AGROW>
            end
            x = T(T.alcanzable, :); x.cumple = double(x.cumple); ok = groupsummary(x, 'iesc', 'min', 'cumple');
            ok = ok(ok.GroupCount == 3, :);
            fprintf('%s: secuencias completas (3 tramos alcanzables) que cumplen en los 3: %.1f %% de %d\n', C(i).nombre, ...
                100 * mean(ok.min_cumple), height(ok));
            D.(['completas_' char(C(i).id)]) = 100 * mean(ok.min_cumple);
        end
        D.resumen = vertcat(filas{:}); D.Rq = Rq;
        mostrar(D.resumen(D.resumen.grupo == "todas", :));
        writetable(D.resumen, fullfile(dirRes, 'R2_secuencias_resumen.csv'));
        save(fullfile(dirRes, 'R2_secuencias.mat'), 'D', '-v7.3');
    case "escalon"
        % Escalón (rampa infinita) frente a rampa de 5 °/s, desde θ0 = 0 a ±4 y ±8°; y respuesta del lazo
        % LINEAL nominal (FC y B) con la derivada sobre la medición, como referencia.
        cj = struct('plantas', 1:10, 'd', [-3 0 3], 'ref', [-8 -4 4 8], 'th0', 0);
        C = candidatos(R1); C = C(ismember([C.id], ["R1", "R2"]));
        filas = {};
        for i = 1:numel(C)
            for rp = [5 Inf]
                c = C(i).ct; c.rampa = rp; T = R2_banco(c, cj);
                x = T(T.alcanzable, :);
                filas{end + 1} = table(C(i).nombre, rp, 100 * mean(x.cumple), median(x.sobre_pct), prctile(x.sobre_pct, 90), ...
                    median(x.zeta_eq), median(x.tsub_s, 'omitnan'), median(x.ts_s(isfinite(x.ts_s))), 100 * mean(isfinite(x.ts_s) & x.ts_s <= 15), ...
                    100 * mean(x.frac_sat), 'VariableNames', {'controlador', 'rampa_deg_s', 'exito_pct', 'sobre_pct_mediana', ...
                    'sobre_pct_p90', 'zeta_eq_mediana', 'tsub_mediana_s', 'ts_mediana_s', 'ts15_pct', 'sat_pct'}); %#ok<AGROW>
            end
        end
        D.no_lineal = vertcat(filas{:}); disp(D.no_lineal);
        s = tf('s'); fl = {};
        for m = [struct('n', "FC", 'K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08), struct('n', "B", 'K', 1.282, 'b', 0.67, 'tau', 0, 'L', 0.09)]
            G = pade(tf(m.K, conv([m.tau 1], [1 m.b 0]), 'InputDelay', m.L), 4);
            Ty = feedback(G, pid(R1.kp, R1.ki, R1.kd)) * (R1.kp + R1.ki / s);   % D sobre la medición
            si = stepinfo(Ty, 'SettlingTimeThreshold', 0.5 / 4);
            p = pole(feedback(G * pid(R1.kp, R1.ki, R1.kd), 1)); [~, j] = max(real(p));
            zc = -real(p) ./ abs(p); osc = abs(imag(p)) > 1e-6;
            fl{end + 1} = table(m.n, si.Overshoot, si.RiseTime, si.SettlingTime, real(p(j)), min(zc(osc)), ...
                'VariableNames', {'modelo', 'sobre_pct', 'tsub_s', 'ts_banda_0p5_de_4deg_s', 'polo_dominante', 'zeta_min_polos'}); %#ok<AGROW>
        end
        D.lineal = vertcat(fl{:}); disp(D.lineal);
        writetable(D.no_lineal, fullfile(dirRes, 'R2_escalon_no_lineal.csv')); writetable(D.lineal, fullfile(dirRes, 'R2_escalon_lineal.csv'));
        save(fullfile(dirRes, 'R2_escalon.mat'), 'D');
    case "verif_cf"
        % Ciclos límite de la CF en plantas SIN fricción (B-lin, FC-lin, FCx1.2-lin, Bx1.9-lin) y
        % efecto de condicionar la CF a la velocidad (fc_vmax) sobre el desempeño en el conjunto completo.
        PL = R2_plantas(); pv = find(string({PL.grupo}) == "verificacion" | string({PL.nombre}) == "B-lin");
        cv = struct('plantas', pv, 'd', [-3 0 3], 'ref', [-8 -4 0 4 8], 'th0', [-9 0 9]);
        b = candidatos(R1); b = b(end).ct; filas = {};
        for vm = [Inf 1 0.5 0.3]
            for F = [1.5 2]
                c = b; c.fc_vmax = vm; c.Ffc = F;
                Tv = R2_banco(c, cv); Tc = R2_banco(c, completo);
                oscv = arrayfun(@(p) max(Tv.osc_amp_deg(Tv.ip == p)), pv);
                exv = arrayfun(@(p) 100 * mean(Tv.cumple(Tv.ip == p & Tv.alcanzable)), pv);
                f = filaPlanta(c, Tc, PL(1:10));
                filas{end + 1} = table(vm, F, oscv, exv, f.exito_medio_plantas, f.exito_medio_ident, f.exito_min_ident, ...
                    f.exito_min_plantas, f.osc_max_primarias, f.ess_p90, f.sobre_p90, 'VariableNames', {'fc_vmax', 'F', ...
                    'osc_max_sin_friccion', 'exito_sin_friccion', 'exito_medio', 'exito_ident', 'exito_min_ident', ...
                    'exito_min', 'osc_prim', 'ess_p90', 'sobre_p90'}); %#ok<AGROW>
            end
        end
        D.plantas_verif = string({PL(pv).nombre}); D.tabla = vertcat(filas{:});
        disp(D.plantas_verif); disp(D.tabla);
        writetable(splitvars(D.tabla), fullfile(dirRes, 'R2_verif_cf.csv'));
        save(fullfile(dirRes, 'R2_verif_cf.mat'), 'D');
    otherwise
        error('Etapa desconocida: %s', etapa);
end
end

function s = setf(s, f, v), s.(f) = v; end

function C = candidatos(R1)
    C = struct('id', {}, 'nombre', {}, 'ct', {});
    add = @(C, id, nombre, ct) [C, struct('id', id, 'nombre', nombre, 'ct', ct)];
    C = add(C, "R1", "R1 (2.0)", R1);
    c = R1; c.congela_rampa = true; C = add(C, "CR", "R1 + CR", c);
    c.Ffc = 2; c.fc_on = 0.3; c.fc_off = 0.1; C = add(C, "CR_CF", "R1 + CR + CF 2 (0,3/0,1)", c);
    c.vci = 2; C = add(C, "CR_CF_IC", "R1 + CR + CF 2 (0,3/0,1) + IC 2", c);
    c.cff = 0.15; c.fc_on = 0.25; c.fc_off = 0.1; C = add(C, "CR_CF_IC_FF", "R1 + CR + CF 2 (0,25/0,1) + IC 2 + FF 0,15", c);
    % con la CF condicionada a la velocidad (etapas verif_cf y refinar2)
    c = R2rec(R1); c.congela_rampa = true; C = add(C, "R2_CR", "R2 + CR (opcional)", c);
    c = R2rec(R1); C = add(C, "R2", "R2: R1 + FF 0,15 + IC 2 + CFv 3 (0,3/0,1; |Gx|<=0,3)", c);
    c.cff = 0; C = add(C, "R2_sinFF", "R2 sin FF (IC 2 + CFv 3)", c);
    c = R2rec(R1); c.vci = Inf; c.cff = 0; c.congela_rampa = true; C = add(C, "R2_soloCRCF", "R1 + CR + CFv 3", c);
end

function c = R2rec(R1)
    % R2 recomendado. La congelación en la rampa (CR) resultó redundante con IC (éxito 93,69 % sin CR
    % frente a 93,74 % con CR; R2_sin_CR_resumen.csv): no se incluye; queda como opción.
    c = R1; c.congela_rampa = false; c.cff = 0.15; c.ff_modo = 1; c.vci = 2;
    c.Ffc = 3; c.fc_on = 0.3; c.fc_off = 0.1; c.fc_vmax = 0.3;
end

function P = perturbacion(Cd)
    % Escalón de par de ±5 µs a los 25 s con la barra ya en la referencia (ref -6/0/+6, θ0 = ref ± 3);
    % desviación máxima y tiempo de regreso a ±0,5° (máximo 20 s de observación).
    PL = R2_plantas(); filas = {};
    for ds = [-5 5]
        cj = struct('plantas', 1:numel(PL), 'd', [-3 0 3], 'ref', [-6 0 6], 'th0', [-3 3], 'T', 45);
        [T, S] = R2_banco(Cd.ct, cj, dstep = ds, tdstep = 25, guardar_series = true); %#ok<ASGLU>
        th = double(S.th); r = S.ref(:, end); k = S.t >= 25; e = th(:, k) - r; tt = S.t(k) - 25;
        dev = max(abs(e), [], 2); rec = nan(size(dev));
        for i = 1:numel(dev)
            j = find(abs(e(i, :)) > 0.5, 1, 'last');
            if isempty(j), rec(i) = 0; elseif j == size(e, 2), rec(i) = Inf; else, rec(i) = tt(j + 1); end
        end
        pre = abs(th(:, S.t >= 22 & S.t < 25) - r) <= 0.5; ok = all(pre, 2);     % ya asentado antes del escalón
        filas{end + 1} = table(Cd.nombre, ds, nnz(ok), median(dev(ok)), max(dev(ok)), median(rec(ok)), ...
            prctile(rec(ok), 90), 100 * mean(rec(ok) <= 15), 'VariableNames', {'controlador', 'escalon_d_us', 'n', ...
            'desv_mediana', 'desv_max', 'recup_mediana_s', 'recup_p90_s', 'recup15_pct'}); %#ok<AGROW>
    end
    P = vertcat(filas{:});
end

function f = filaPlanta(c, T, PL)
    def = struct('cff', 0, 'vci', Inf, 'Ffc', 0, 'fc_on', 0.5, 'fc_off', 0.25, 'congela_rampa', false);
    for nm = string(fieldnames(def))', if ~isfield(c, nm), c.(nm) = def.(nm); end, end
    PL = PL(1:10);
    a = T(T.alcanzable, :); ex = zeros(1, numel(PL)); osc = ex;
    for p = 1:numel(PL)
        v = a.ip == p; ex(p) = 100 * mean(a.cumple(v)); osc(p) = max(a.osc_amp_deg(v));
    end
    prim = ismember(string({PL.grupo}), ["identificada", "optimista"]);
    idn = string({PL.grupo}) == "identificada";
    viola = any(osc(prim) > 0.5) || any(a.sat_sostenida(ismember(a.ip, find(prim))));
    Rs = R2_resumen(T, "");
    puntaje = mean(ex) - 100 * viola;
    f = table(c.cff, c.vci, c.Ffc, c.fc_on, c.fc_off, c.congela_rampa, puntaje, mean(ex), min(ex(idn)), mean(ex(idn)), ...
        min(ex), max(osc(prim)), viola, Rs.ts_p90(4), Rs.ess_p90(4), Rs.sobre_p90(4), Rs.rmse_ss_mediana(4), ...
        'VariableNames', {'cff', 'vci', 'Ffc', 'fc_on', 'fc_off', 'congela_rampa', 'puntaje', 'exito_medio_plantas', ...
        'exito_min_ident', 'exito_medio_ident', 'exito_min_plantas', 'osc_max_primarias', 'viola', 'ts_p90', 'ess_p90', ...
        'sobre_p90', 'rmse_ss_mediana'});
    f.exito_por_planta = ex; f.osc_por_planta = osc;
end

function f = filaOpt(c, Rs)
    g = @(x) Rs(Rs.grupo == x, :);
    id = g("identificada"); op = g("optimista"); es = g("estres");
    osc = id.osc_mayor05_pct + op.osc_mayor05_pct;   % oscilación sostenida > 0,5° (no admitida)
    puntaje = 0.5 * id.exito_pct + 0.25 * op.exito_pct + 0.25 * es.exito_pct - 5 * osc - 2 * (id.n_sat_sost + op.n_sat_sost);
    f = table(c.cff, c.vci, c.Ffc, c.fc_on, c.fc_off, c.congela_rampa, puntaje, id.exito_pct, op.exito_pct, es.exito_pct, ...
        id.ts_p90, id.ess_p90, id.sobre_p90, op.sobre_p90, osc, es.osc_mayor05_pct, id.rmse_ss_mediana, ...
        'VariableNames', {'cff', 'vci', 'Ffc', 'fc_on', 'fc_off', 'congela_rampa', 'puntaje', 'exito_ident', 'exito_optim', ...
        'exito_estres', 'ts_p90_ident', 'ess_p90_ident', 'sobre_p90_ident', 'sobre_p90_optim', 'osc05_ident_optim', ...
        'osc05_estres', 'rmse_ss_ident'});
end

function V = variantesIniciales(R1)
    V = struct('id', {}, 'nombre', {}, 'ct', {});
    add = @(V, id, nombre, ct) [V, struct('id', id, 'nombre', nombre, 'ct', ct)];
    V = add(V, "R1", "R1 (2.0)", R1);
    c = R1; c.cff = 0.8; c.ff_modo = 1; V = add(V, "FF", "R1 + FF 0,8·refInst", c);
    c = R1; c.cff = 0.8; c.ff_modo = 3; V = add(V, "FFsalto", "R1 + FF 0,8·REF (salto)", c);
    c = R1; c.cff = 0.8; c.ff_modo = 2; V = add(V, "FFinc", "R1 + FF 0,8·(refInst - θ0)", c);
    c = R1; c.vci = 0.3; V = add(V, "CI", "R1 + IC 0,3 °/s", c);
    c = R1; c.Ffc = 2; c.fc_on = 0.5; c.fc_off = 0.25; V = add(V, "FCOMP", "R1 + CF 2 µs (0,5/0,25)", c);
    c = R1; c.congela_rampa = true; V = add(V, "CR", "R1 + integral congelada en rampa", c);
    c = R1; c.cff = 0.8; c.vci = 0.3; c.Ffc = 2; c.fc_on = 0.5; c.fc_off = 0.25; V = add(V, "TODAS", "R1 + FF + IC + CF", c);
    c.congela_rampa = true; V = add(V, "TODAS_CR", "R1 + FF + IC + CF + CR", c);
end

function mostrar(Rs)
    disp(Rs(:, {'controlador', 'grupo', 'n_alcanzables', 'exito_pct', 'ts_mediana', 'ts_p90', 'ess_p90', 'sobre_mediana', ...
        'sobre_p90', 'osc_p90', 'osc_mayor05_pct', 'n_sat_sost', 'e_media_signo', 'theta_std_mediana', 'rmse_ss_mediana', ...
        'ts15_pct', 'ess05_pct'}));
end

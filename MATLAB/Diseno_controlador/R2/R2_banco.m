function [T, Sres] = R2_banco(Ct, conjunto, opciones)
%R2_BANCO  Evalúa un controlador (Ct, ver R2_simular) sobre un conjunto de escenarios.
%   conjunto: struct con plantas (índices de R2_plantas), d (µs), ref (°), th0 (°), y opcionalmente
%             tR/R (secuencia de referencias, igual para todos), T (s), z0frac (z0 = z0frac·H·signo).
%   T: tabla de métricas (R2_metricas) + metadatos (planta, grupo, d, ref, th0) por escenario.
%   Con secuencia, devuelve una fila por escenario y tramo (columna 'tramo').
arguments
    Ct struct
    conjunto struct
    opciones.semilla (1,1) double = 1
    opciones.asim (1,1) double = 0
    opciones.dstep (1,1) double = 0
    opciones.tdstep (1,1) double = 1e9
    opciones.ruido (1,1) logical = true
    opciones.bloque (1,1) double = 3000
    opciones.guardar_series (1,1) logical = false
end
PL = R2_plantas(); c = conjunto;
if ~isfield(c, 'T'), c.T = 30; end
if ~isfield(c, 'z0frac'), c.z0frac = 0; end
[ip, id, ir, it] = ndgrid(c.plantas, c.d, 1:numel(c.ref), c.th0);
ip = ip(:); id = id(:); ir = ir(:); it = it(:); N = numel(ip);
if isfield(c, 'R')     % secuencia: c.R es 1×M o K×M (una fila por secuencia, recorrida con ir)
    Rm = c.R(ir, :); tR = c.tR; refFin = Rm(:, 1);
else
    Rm = c.ref(ir)'; Rm = Rm(:); tR = 0; refFin = Rm;
end
campos = {'K', 'b', 'tau', 'L', 'Fc_us', 'Fs_us', 'c1', 'H', 'thr', 'ws'};
Pl = struct();
for f = campos, Pl.(f{1}) = [PL(ip).(f{1})]'; end
Pl.d0_us = id; Pl.th0 = it; Pl.asim = opciones.asim * ones(N, 1);
Pl.dstep_us = opciones.dstep * ones(N, 1); Pl.tdstep = opciones.tdstep * ones(N, 1);
Pl.z0 = c.z0frac * Pl.H .* sign(refFin - it);
rs = RandStream('mt19937ar', 'Seed', 100 + opciones.semilla); Pl.esc_fase = 0.02 * rand(rs, N, 1);
nb = ceil(N / opciones.bloque); Tc = cell(nb, 1); Sres = [];
for bq = 1:nb
    k = (bq - 1) * opciones.bloque + 1:min(N, bq * opciones.bloque);
    Pk = structfun(@(x) x(k), Pl, 'UniformOutput', false);
    S = R2_simular(Pk, Ct, struct('tR', tR, 'R', Rm(k, :)), T = c.T, semilla = opciones.semilla + bq, ruido = opciones.ruido);
    nm = numel(tR); Tm = cell(nm, 1);
    for m = 1:nm
        Mt = R2_metricas(S, tramo = m);
        Mt.tramo = m * ones(numel(k), 1);
        Mt.planta = string({PL(ip(k)).nombre})'; Mt.grupo = string({PL(ip(k)).grupo})';
        Mt.d = id(k); Mt.th0_esc = it(k); Mt.ref_esc = Rm(k, m); Mt.ip = ip(k); Mt.iesc = k';
        Tm{m} = Mt;
    end
    Tc{bq} = vertcat(Tm{:});
    if opciones.guardar_series, Sres = S; end
end
T = vertcat(Tc{:});
end

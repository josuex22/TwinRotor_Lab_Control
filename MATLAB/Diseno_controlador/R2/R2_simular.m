function S = R2_simular(Pl, Ct, Ref, op)
%R2_SIMULAR  Simulación no lineal vectorizada (N escenarios) del lazo R1/R2 (firmware 2.0 / 2.0.1).
%   Extiende DISENO_PID_ROBUSTO\scripts\DP_simular.m (sin modificarlo) con:
%   PLANTA (campos N×1 de Pl; los nuevos valen 0 si faltan):
%     K, b, tau, L, Fc_us, Fs_us, d0_us, dstep_us, tdstep, asim, th0, esc_fase  (como DP_simular)
%     c1   (µs/°)  par de sostén dependiente de la posición: u necesaria = c1·θ
%     H, thr (µs, °) histéresis de Dahl dependiente del sentido (z -> +H al subir, -H al bajar)
%     z0   (µs)    estado inicial de la histéresis; w0, I0 opcionales
%     ws   (°/s)   velocidad de Stribeck: fricción en movimiento Fc + (Fs - Fc)·exp(-(ω/ωs)²);
%                  0 = clásica (Fc en movimiento, Fs en reposo), como DP_simular
%     dω/dt = K·(u_act + d - c1·θ - z) - b·ω - K·Fc·sign(ω); adherencia si ω = 0 y
%             |K·(u_act + d - c1·θ - z)| <= K·Fs.
%   CONTROLADOR (campos de Ct; los complementos están desactivados si faltan):
%     kp, ki, kd, tf, rampa (°/s; Inf = escalón)                     (como DP_simular, R1)
%     cff  (µs/°) prealimentación; ff_modo: 1 = cff·refInst (rampa), 2 = cff·(refInst - θ_inicio),
%          3 = cff·refFinal (salto)
%     vci  (°/s)  integración condicionada al movimiento: no integra si la barra se acerca a la
%          referencia con |Gx| > vci (Gx·err > 0); integra si está quieta o se aleja. Inf = sin ella.
%     Ffc  (µs)   compensación de fricción Ffc·s, s ∈ {-1, 0, +1} con histéresis: s = sign(err) si
%          |err| > fc_on; s = 0 si |err| < fc_off; en medio conserva el valor (y se anula si err
%          cambia de signo). fc_vmax (°/s): la CF solo actúa si |Gx| <= fc_vmax (Inf = siempre).
%     congela_rampa (lógico) no integra mientras refInst ≠ refFinal
%     u = sat(uP + I + uD + uff + ufc); antiwindup sobre la acción TOTAL (no integra si u
%     saturaría y dI empuja hacia fuera); I acotado a [u_lo, u_hi].
%   Ref: tR (1×M), R (N×M): referencia final vigente desde tR(m), sin reiniciar el controlador.
%   op: T, dt, h, ruido, semilla, cuantizar, esc, act (como DP_simular).
arguments
    Pl struct
    Ct struct
    Ref struct
    op.T (1,1) double = 30
    op.dt (1,1) double = 0.01
    op.h (1,1) double = 0.002
    op.ruido (1,1) logical = true
    op.semilla (1,1) double = 1
    op.cuantizar (1,1) logical = true
    op.esc (1,1) logical = true
    op.act struct = struct('base1', 1087, 'base2', 1134, 'u_lo', -16, 'u_hi', 20, 'pmax', 1150)
    op.doble (1,1) logical = false     % guardar las series en doble precisión (verificación del firmware)
end
defP = struct('c1', 0, 'H', 0, 'thr', 1, 'z0', 0, 'ws', 0, 'asim', 0, 'dstep_us', 0, 'tdstep', 1e9, 'esc_fase', 0.01, 'd0_us', 0);
for f = string(fieldnames(defP))', if ~isfield(Pl, f), Pl.(f) = defP.(f); end, end
defC = struct('tf', 0, 'rampa', 5, 'cff', 0, 'ff_modo', 1, 'vci', Inf, 'Ffc', 0, 'fc_on', 0.5, 'fc_off', 0.25, 'fc_vmax', Inf, ...
    'congela_rampa', false, 'fc_dir', false);   % fc_dir (propuesta 2.0.2): la condición de velocidad solo anula la CF si Gx·err > 0
for f = string(fieldnames(defC))', if ~isfield(Ct, f), Ct.(f) = defC.(f); end, end
N = max([cellfun(@numel, struct2cell(Pl)); cellfun(@numel, struct2cell(Ct)); size(Ref.R, 1)]);
col = @(x) reshape(x, [], 1);
f = fieldnames(Pl); for i = 1:numel(f), Pl.(f{i}) = col(Pl.(f{i})) .* ones(N, 1); end
f = fieldnames(Ct); for i = 1:numel(f), Ct.(f{i}) = col(Ct.(f{i})) .* ones(N, 1); end
Ct.congela_rampa = logical(Ct.congela_rampa); Ct.fc_dir = logical(Ct.fc_dir);
if size(Ref.R, 1) == 1, Ref.R = repmat(Ref.R, N, 1); end
rs = RandStream('mt19937ar', 'Seed', op.semilla);

dt = op.dt; h = op.h; nS = round(dt / h); Nt = round(op.T / dt);
A = op.act; ulo = A.u_lo; uhi = A.u_hi;
Lp = max(Pl.L - 0.010 * op.esc, 0); nL = round(Lp / h); nb = max(nL) + 2;
buf = zeros(N, nb); pos = 1;
ea = zeros(N, 1); conTau = Pl.tau > 0; ea(conTau) = 1 - exp(-h ./ Pl.tau(conTau));
th = Pl.th0; w = zeros(N, 1); xa = zeros(N, 1);
if isfield(Pl, 'w0'), w = Pl.w0; end
I = zeros(N, 1); if isfield(Pl, 'I0'), I = Pl.I0; end
if isfield(Pl, 'u_prev'), buf(:) = repmat(Pl.u_prev, 1, nb); xa = Pl.u_prev; end
z = min(max(Pl.z0, -Pl.H), Pl.H); conH = Pl.H > 0;
gxf = zeros(N, 1); uesc = zeros(N, 1);
if isfield(Pl, 'u_prev'), uesc = Pl.u_prev; end
tnext = Pl.esc_fase; if ~op.esc, tnext = zeros(N, 1); end
nth = 0.01 * op.ruido; ngx = 0.05 * op.ruido;
refInst = th + nth * randn(rs, N, 1); thIni = refInst;
af = ones(N, 1); conTf = Ct.tf > 0; af(conTf) = dt ./ (Ct.tf(conTf) + dt);
sfc = zeros(N, 1);
if op.doble, zz = zeros(N, Nt); else, zz = zeros(N, Nt, 'single'); end
S.t = (0:Nt - 1) * dt; S.th = zz; S.ref = zz; S.refInst = zz; S.u = zz; S.I = zz; S.p1 = zz; S.p2 = zz;
S.sat = false(N, Nt); S.w = zz; S.uff = zz; S.ufc = zz; S.z = zz; S.ci = false(N, Nt);
t = 0;
for k = 1:Nt
    % ---- controlador (100 Hz)
    rf = Ref.R(:, find(t >= Ref.tR - 1e-9, 1, 'last'));
    thm = th + nth * randn(rs, N, 1);
    gx = w + ngx * randn(rs, N, 1);
    gxf = gxf + af .* (gx - gxf);
    paso = Ct.rampa * dt;
    sube = refInst < rf; baja = refInst > rf;
    refInst(sube) = min(rf(sube), refInst(sube) + paso(sube));
    refInst(baja) = max(rf(baja), refInst(baja) - paso(baja));
    err = refInst - thm;
    uP = Ct.kp .* err; uD = -Ct.kd .* gxf;
    % prealimentación
    uff = Ct.cff .* refInst;
    m2 = Ct.ff_modo == 2; uff(m2) = Ct.cff(m2) .* (refInst(m2) - thIni(m2));
    m3 = Ct.ff_modo == 3; uff(m3) = Ct.cff(m3) .* rf(m3);
    % compensación de fricción con histéresis
    on = abs(err) > Ct.fc_on; off = abs(err) < Ct.fc_off;
    sfc(on) = sign(err(on)); sfc(off) = 0; sfc(sfc ~= 0 & sign(err) ~= sfc) = 0;
    rap = abs(gxf) > Ct.fc_vmax & (~Ct.fc_dir | gxf .* err > 0); sfc(rap) = 0;   % 2.0.1: CF solo con la barra (casi) detenida;
                                                          % fc_dir (2.0.2 propuesta): solo se anula si se acerca rápido a la referencia
    ufc = Ct.Ffc .* sfc;
    dI = Ct.ki .* err * dt;
    uPr = uP + I + uD + uff + ufc;
    bloq = (uPr > uhi & dI > 0) | (uPr < ulo & dI < 0);
    ci = (gxf .* err > 0) & (abs(gxf) > Ct.vci);        % se acerca a la referencia con velocidad
    bloq = bloq | ci | (Ct.congela_rampa & abs(refInst - rf) > 1e-9);
    I(~bloq) = min(max(I(~bloq) + dI(~bloq), ulo), uhi);
    uSin = uP + I + uD + uff + ufc;
    u = min(max(uSin, ulo), uhi);
    if op.cuantizar
        p1 = min(max(round(A.base1 + u), 1000), A.pmax); p2 = min(max(round(A.base2 - u), 1000), A.pmax);
        uef = (p1 - p2 + (A.base2 - A.base1)) / 2;
    else
        p1 = A.base1 + u; p2 = A.base2 - u; uef = u;
    end
    S.th(:, k) = th; S.ref(:, k) = rf; S.refInst(:, k) = refInst; S.u(:, k) = u; S.I(:, k) = I;
    S.p1(:, k) = p1; S.p2(:, k) = p2; S.sat(:, k) = abs(u - uSin) > 1e-9; S.w(:, k) = w;
    S.uff(:, k) = uff; S.ufc(:, k) = ufc; S.z(:, k) = z; S.ci(:, k) = ci;
    % ---- planta (subpasos h)
    for q = 1:nS
        if op.esc
            upd = t >= tnext - 1e-12; uesc(upd) = uef(upd); tnext(upd) = tnext(upd) + 0.02;
        else
            uesc = uef;
        end
        buf(:, pos) = uesc;
        idx = mod(pos - 1 - nL, nb) + 1;
        ud = buf(sub2ind([N nb], (1:N)', idx));
        pos = mod(pos, nb) + 1;
        xa(conTau) = xa(conTau) + ea(conTau) .* (ud(conTau) - xa(conTau));
        xa(~conTau) = ud(~conTau);
        uin = xa .* (1 + Pl.asim .* sign(xa));
        d = Pl.d0_us + Pl.dstep_us .* (t >= Pl.tdstep);
        fz = Pl.K .* (uin + d - Pl.c1 .* th - z);
        pegado = (w == 0) & (abs(fz) <= Pl.K .* Pl.Fs_us);
        s = sign(w); s0 = s == 0; s(s0) = sign(fz(s0));
        Fm = Pl.Fc_us; st = Pl.ws > 0;                    % Stribeck: Fc + (Fs - Fc)·exp(-(ω/ωs)²)
        Fm(st) = Pl.Fc_us(st) + (Pl.Fs_us(st) - Pl.Fc_us(st)) .* exp(-(w(st) ./ Pl.ws(st)).^2);
        wn = w + h * (fz - Pl.b .* w - Pl.K .* Fm .* s);
        cambia = (w ~= 0) & (sign(wn) ~= sign(w)); wn(cambia) = 0;
        wn(pegado) = 0;
        thn = th + h * (w + wn) / 2;
        % histéresis de Dahl (exacta por tramos monótonos)
        dth = thn - th;
        if any(conH)
            a = exp(-abs(dth(conH)) ./ Pl.thr(conH)); sg = sign(dth(conH));
            zc = z(conH); mv = sg ~= 0; zH = Pl.H(conH);
            zc(mv) = sg(mv) .* zH(mv) + (zc(mv) - sg(mv) .* zH(mv)) .* a(mv);
            z(conH) = zc;
        end
        th = thn; w = wn;
        t = t + h;
    end
end
S.N = N; S.Pl = Pl; S.Ct = Ct; S.Ref = Ref; S.op = op;
end

function S = DP_simular(Pl, Ct, Ref, op)
%DP_SIMULAR  Simulación no lineal vectorizada (N escenarios a la vez) del lazo del firmware 2.0.
%
%   Pl (campos N×1): K, b, tau, L, Fc_us, Fs_us, d0_us, dstep_us, tdstep, asim, th0, esc_fase
%   Ct (campos N×1): kp, ki, kd, tf (filtro derivativo adicional; 0 = solo DLPF del sensor), rampa (°/s)
%   Ref: tR (1×M, s), R (N×M, °): referencia final vigente desde tR(m) (cambios sin reiniciar el
%        controlador; con el firmware 2.0 solo es posible M = 1, ver el informe)
%   op : T (s), dt (0,01 s), h (paso de integración, 0,002 s), ruido (true), semilla, cuantizar (true),
%        esc (true), act (struct de DP_familia: base1, base2, u_lo, u_hi, pmax)
%
%   Controlador (réplica de pasoPid, main.cpp de P03B-ID 2.0):
%     refInst parte del ángulo medido y avanza a 'rampa' °/s hacia refFinal
%     err = refInst - theta_m; uP = kp·err; uD = -kd·gx_f (derivada sobre la medición: giróscopo)
%     dI = ki·err·dt; integración condicional: no integra si u saturaría y dI empuja hacia fuera;
%     I acotado a [u_lo, u_hi]; u = sat(uP + I + uD)
%   Actuador: PWM1 = round(base1 + u), PWM2 = round(base2 - u) (cuantización de 1 µs, límites
%     1000–1150), u_ef = (PWM1 - PWM2 + base2 - base1)/2; ESC: muestreo y retención a 50 Hz con
%     fase aleatoria; retardo L - 10 ms (el retardo medio del ESC ya está incluido en L);
%     primer orden tau (FC); asimetría como incertidumbre: u_ef·(1 + asim·sign(u_ef)).
%   Planta: dω/dt = K·(u_act + d) - b·ω - K·Fc·sign(ω); adherencia si ω = 0 y |K·(u_act + d)| <= K·Fs.
%   Sensor: theta_m = theta + ruido (σ 0,01°); gx = ω + ruido (σ 0,05 °/s) [P01].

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
end
N = max([cellfun(@numel, struct2cell(Pl)); cellfun(@numel, struct2cell(Ct)); size(Ref.R, 1)]);
col = @(x) reshape(x, [], 1);
f = fieldnames(Pl); for i = 1:numel(f), Pl.(f{i}) = col(Pl.(f{i})) .* ones(N, 1); end
f = fieldnames(Ct); for i = 1:numel(f), Ct.(f{i}) = col(Ct.(f{i})) .* ones(N, 1); end
if size(Ref.R, 1) == 1, Ref.R = repmat(Ref.R, N, 1); end
rs = RandStream('mt19937ar', 'Seed', op.semilla);

dt = op.dt; h = op.h; nS = round(dt / h); Nt = round(op.T / dt);
A = op.act; ulo = A.u_lo; uhi = A.u_hi;
% retardo y buffer circular
Lp = max(Pl.L - 0.010 * op.esc, 0); nL = round(Lp / h); nb = max(nL) + 2;
buf = zeros(N, nb); pos = 1;
ea = zeros(N, 1); conTau = Pl.tau > 0; ea(conTau) = 1 - exp(-h ./ Pl.tau(conTau));
% estado
th = Pl.th0; w = zeros(N, 1); xa = zeros(N, 1);
if isfield(Pl, 'w0'), w = Pl.w0; end                 % velocidad inicial (contraste con tramos medidos)
I = zeros(N, 1); gxf = zeros(N, 1); uesc = zeros(N, 1);
if isfield(Pl, 'I0'), I = Pl.I0; end
tnext = Pl.esc_fase; if ~op.esc, tnext = zeros(N, 1); end
nth = 0.01 * op.ruido; ngx = 0.05 * op.ruido;
refInst = th + nth * randn(rs, N, 1);
af = ones(N, 1); conTf = Ct.tf > 0; af(conTf) = dt ./ (Ct.tf(conTf) + dt);
% salida
z = zeros(N, Nt, 'single');
S.t = (0:Nt - 1) * dt; S.th = z; S.ref = z; S.refInst = z; S.u = z; S.I = z; S.p1 = z; S.p2 = z; S.sat = false(N, Nt); S.w = z;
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
    dI = Ct.ki .* err * dt;
    uPr = uP + I + uD;
    bloq = (uPr > uhi & dI > 0) | (uPr < ulo & dI < 0);
    % variantes de firmware (NO están en 2.0; solo para evaluar una propuesta opcional):
    %   congela_rampa: no integra mientras refInst ~= refFinal; banda_I: no integra si |err| < banda_I
    if isfield(Ct, 'congela_rampa'), bloq = bloq | (Ct.congela_rampa & abs(refInst - rf) > 1e-9); end
    if isfield(Ct, 'banda_I'), bloq = bloq | (abs(err) < Ct.banda_I); end
    I(~bloq) = min(max(I(~bloq) + dI(~bloq), ulo), uhi);
    uSin = uP + I + uD;
    u = min(max(uSin, ulo), uhi);
    if op.cuantizar
        p1 = min(max(round(A.base1 + u), 1000), A.pmax); p2 = min(max(round(A.base2 - u), 1000), A.pmax);
        uef = (p1 - p2 + (A.base2 - A.base1)) / 2;
    else
        p1 = A.base1 + u; p2 = A.base2 - u; uef = u;
    end
    S.th(:, k) = th; S.ref(:, k) = rf; S.refInst(:, k) = refInst; S.u(:, k) = u; S.I(:, k) = I;
    S.p1(:, k) = p1; S.p2(:, k) = p2; S.sat(:, k) = abs(u - uSin) > 1e-9; S.w(:, k) = w;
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
        fz = Pl.K .* (uin + d);
        pegado = (w == 0) & (abs(fz) <= Pl.K .* Pl.Fs_us);
        s = sign(w); s0 = s == 0; s(s0) = sign(fz(s0));
        wn = w + h * (fz - Pl.b .* w - Pl.K .* Pl.Fc_us .* s);
        cambia = (w ~= 0) & (sign(wn) ~= sign(w)); wn(cambia) = 0;
        wn(pegado) = 0;
        th = th + h * (w + wn) / 2; w = wn;
        t = t + h;
    end
end
S.N = N; S.Pl = Pl; S.Ct = Ct; S.Ref = Ref; S.op = op;
end

function M = DP_lineal(Cand, miembros, opciones)
%DP_LINEAL  Márgenes y polos en lazo cerrado de candidatos PID sobre la familia de modelos.
%   M = DP_lineal(Cand, miembros)   Cand: N×3 [Kp Ki Kd] (o N×4 con Tf del filtro derivativo).
%   Lazo (abierto en la entrada de la planta):
%       L(s) = C(s)·G(s),  C(s) = Kp + Ki/s + Kd·s/(Tf·s + 1)
%   La derivada actúa sobre la medición (giróscopo) en el firmware; para los márgenes y los
%   polos el lazo es el mismo (la referencia no cambia los polos).
%   Márgenes en una rejilla de frecuencia (cálculo vectorizado):
%     PM = mínimo sobre todos los cruces de ganancia; GM_alto = mínimo de 1/|L| en los cruces de
%     fase por -180° por encima del cruce de ganancia; GM_bajo = máximo de 1/|L| en los cruces por
%     debajo (margen de reducción de ganancia, < 1 si es condicionalmente estable).
%   Polos: 1 + L = 0 con Padé de orden 4 para el retardo; el dominante es el de mayor parte real.

arguments
    Cand double
    miembros struct
    opciones.w (1,:) double = logspace(-2.5, 2.3, 3000)
    opciones.pade (1,1) double = 4
    opciones.polos (1,1) logical = true
end
if size(Cand, 2) == 3, Cand(:, 4) = 0; end
w = opciones.w; jw = 1i * w;
nC = size(Cand, 1); nM = numel(miembros);
G = zeros(nM, numel(w));
for j = 1:nM
    p = miembros(j);
    G(j, :) = p.K * exp(-jw * p.L) ./ ((p.tau * jw + 1) .* jw .* (jw + p.b));
end
nP = cell(nM, 1); dP = nP; denG = nP;
for j = 1:nM
    p = miembros(j);
    [nP{j}, dP{j}] = pade(p.L, opciones.pade);
    denG{j} = conv(conv([1 0], [1 p.b]), [p.tau 1]);
    dd{j} = conv(denG{j}, dP{j}); %#ok<AGROW>
    nn{j} = p.K * nP{j}; %#ok<AGROW>
end
PM = nan(nC, nM); GMa = nan(nC, nM); GMb = nan(nC, nM); WC = nan(nC, nM); SR = nan(nC, nM); EST = false(nC, nM);
for c = 1:nC
    kp = Cand(c, 1); ki = Cand(c, 2); kd = Cand(c, 3); tf = Cand(c, 4);
    Cw = kp + ki ./ jw + kd * jw ./ (tf * jw + 1);
    for j = 1:nM
        Lw = Cw .* G(j, :);
        mag = abs(Lw); ph = unwrap(angle(Lw)) * 180 / pi;
        % cruces de ganancia
        kx = find(diff(sign(mag - 1)) ~= 0);
        if isempty(kx), continue, end
        pmk = zeros(size(kx)); wck = zeros(size(kx));
        for q = 1:numel(kx)
            i = kx(q); f = (0 - log(mag(i))) / (log(mag(i + 1)) - log(mag(i)));
            phc = ph(i) + f * (ph(i + 1) - ph(i));
            pmk(q) = mod(phc + 180 + 180, 360) - 180;          % envuelto a (-180, 180]
            wck(q) = w(i) * (w(i + 1) / w(i))^f;
        end
        [PM(c, j), qq] = min(pmk); WC(c, j) = max(wck); %#ok<ASGLU>
        % cruces de fase por -180° + n·360° (fase desenrollada, continua)
        z = floor((ph + 180) / 360);
        kf = find(z(1:end - 1) ~= z(2:end));
        g = 1 ./ mag(kf);
        wf = w(kf);
        alto = g(wf > max(wck)); bajo = g(wf < min(wck));
        if ~isempty(alto), GMa(c, j) = 20 * log10(min(alto)); else, GMa(c, j) = Inf; end
        if ~isempty(bajo), GMb(c, j) = 20 * log10(max(bajo)); else, GMb(c, j) = -Inf; end
    end
    if opciones.polos
        % C(s) = [kp·s·(tf·s+1) + ki·(tf·s+1) + kd·s²] / [s·(tf·s+1)]
        numC = [kp * tf + kd, kp + ki * tf, ki];
        denC = [tf 1 0];
        for j = 1:nM
            car = polyadd(conv(denC, dd{j}), conv(numC, nn{j}));
            r = roots(car);
            SR(c, j) = max(real(r));
            EST(c, j) = SR(c, j) < 0;
        end
    end
end
M.PM = PM; M.GMa = GMa; M.GMb = GMb; M.WC = WC; M.SR = SR; M.estable = EST;
M.PMmin = min(PM, [], 2); M.GMmin = min(GMa, [], 2); M.GMbmax = max(GMb, [], 2);
M.SRpeor = max(SR, [], 2); M.todas_estables = all(EST, 2);
M.WCmin = min(WC, [], 2); M.WCmax = max(WC, [], 2);
end

function p = polyadd(a, b)
    n = max(numel(a), numel(b));
    p = [zeros(1, n - numel(a)) a] + [zeros(1, n - numel(b)) b];
end

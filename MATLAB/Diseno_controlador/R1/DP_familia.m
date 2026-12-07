function F = DP_familia()
%DP_FAMILIA  Modelos de la planta y familia de incertidumbre para el diseño del PID robusto.
%   Unidades: theta en grados, u en µs (u_id = (PWM1 - PWM2 + 47)/2 = u del firmware).
%   G(s) = K·e^{-Ls} / [(tau·s + 1)·s·(s + b)]  (tau = 0 en B).
%
%   El retardo identificado L va de la orden u (muestreo a 100 Hz) a la respuesta del
%   giróscopo, así que ya incluye el muestreo del controlador, la actualización del ESC a 50 Hz,
%   la respuesta del motor y el filtro DLPF del sensor. En el análisis lineal no se añade
%   ningún retardo adicional, para no contarlo dos veces. En la simulación no lineal, el ESC
%   se modela de forma explícita (muestreo y retención a 50 Hz) y se resta su retardo medio
%   (10 ms) del retardo de la planta.
%
%   Familia aprobada (revisión de la propuesta 2.1):
%     B  ×0,85–1,9 con L 0,06–0,14 s
%     FC ×0,85–1,2 con L + tau <= 0,25 s
%   más FCs7 como miembro adicional (ajuste con adherencia separada).
%   Fricción (solo en la simulación no lineal y solo con FC/FCs7, que la identificaron; B la
%   absorbe en b y se simula sin fricción para no contarla dos veces):
%     Fc ≈ 2 µs (FC: 4,76 °/s² / 2,382) y 3 µs (caso alto); Fs = 6 µs; FCs7: Fc 1,92 y Fs 6,5 µs.
%   Ganancia medida con ambos pulsos: 1,12–1,23 (en la familia: ×0,87–0,96 sobre B).

F.B    = struct('nombre', "B",    'K', 1.282, 'b', 0.670, 'tau', 0,     'L', 0.09, 'Fc_us', 0,    'Fs_us', 0);
F.FC   = struct('nombre', "FC",   'K', 2.382, 'b', 1.355, 'tau', 0.145, 'L', 0.08, 'Fc_us', 2.0,  'Fs_us', 6.0);
F.FCs7 = struct('nombre', "FCs7", 'K', 2.103, 'b', 0.975, 'tau', 0.096, 'L', 0.08, 'Fc_us', 1.92, 'Fs_us', 6.5);

m = struct('nombre', {}, 'base', {}, 'k', {}, 'K', {}, 'b', {}, 'tau', {}, 'L', {});
for k = [0.85 1.0 1.3 1.6 1.9]
    for L = [0.06 0.09 0.12 0.14]
        m(end + 1) = struct('nombre', sprintf("B x%.2f L%.2f", k, L), 'base', "B", 'k', k, ...
            'K', F.B.K * k, 'b', F.B.b, 'tau', 0, 'L', L); %#ok<AGROW>
    end
end
% FC: combinaciones (tau, L) con L + tau <= 0,25 s (tau y L son intercambiables)
TL = [0.145 0.08; 0.145 0.105; 0.10 0.15; 0.20 0.05];
for k = [0.85 1.0 1.2]
    for q = 1:size(TL, 1)
        m(end + 1) = struct('nombre', sprintf("FC x%.2f tau%.3f L%.3f", k, TL(q, 1), TL(q, 2)), 'base', "FC", ...
            'k', k, 'K', F.FC.K * k, 'b', F.FC.b, 'tau', TL(q, 1), 'L', TL(q, 2)); %#ok<AGROW>
    end
end
m(end + 1) = struct('nombre', "FCs7", 'base', "FCs7", 'k', 1, 'K', F.FCs7.K, 'b', F.FCs7.b, ...
    'tau', F.FCs7.tau, 'L', F.FCs7.L);
F.miembros = m;

% Actuador (firmware 2.0, base 1087/1134, piso 1071/1065, PWM_MAX 1150, UMAX 20)
F.act = struct('base1', 1087, 'base2', 1134, 'pmin1', 1071, 'pmin2', 1065, 'pmax', 1150, 'umax', 20);
F.act.u_lo = max([-F.act.umax, F.act.pmin1 - F.act.base1, F.act.base2 - F.act.pmax]);   % -16
F.act.u_hi = min([F.act.umax, F.act.pmax - F.act.base1, F.act.base2 - F.act.pmin2]);    % +20
% Controlador provisional
F.pid_provisional = [1.75 0.25 1.75];
end

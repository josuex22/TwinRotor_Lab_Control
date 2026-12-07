function S = F2A_cargar_sesion(carpeta, nombre)
%F2A_CARGAR_SESION Carga una sesión del registrador de la Raspberry (FW 2.0.5-U / 2.0.6).
%   S = F2A_cargar_sesion(carpeta, nombre) lee <carpeta>\esp32_*_datos.csv y
%   esp32_*_eventos.csv SIN modificarlos y devuelve:
%     S.datos   tabla completa a 100 Hz (todas las fases de la sesión)
%     S.ev      tabla de eventos (comandos tx, respuestas rx, modos, fallos)
%     S.fw      cadena de versión del firmware (primer mensaje rx)
%     S.corridas  struct array, una por F2 (Control activo -> parada):
%         i0, i1        índices (filas de S.datos) del CONTROL
%         cambios       [muestra, ref] de cada REF aplicada en F2 (incluida la inicial)
%         config        último "INFO: base ..." / "ACTUADOR" antes de F2 (texto)
%         gan, rampa, r2   textos de configuración confirmados por el ESP32
%         fin           motivo de fin (S manual, fallo del vigilante, ...)
%
%   Convención de la trama (comprobada en los eventos): angle = θ (°),
%   speed = Gx corregido (°/s), ramp = refInst (°), output = u (µs),
%   integral = I (µs), pwm1/pwm2 (µs), saturated/antiwindup/ic/cf (bits),
%   margin_neg_us = u - u_lo y margin_pos_us = u_hi - u (µs; comprobado:
%   en reposo, u = 0, valen |u_lo| y u_hi del mensaje ACTUADOR).

arguments
    carpeta (1,:) char
    nombre (1,:) char = ''
end

fd = dir(fullfile(carpeta, 'esp32_*_datos.csv'));
S = struct([]);
for k = 1:numel(fd)
    s = struct();
    s.nombre = nombre;
    s.archivo_datos = fullfile(carpeta, fd(k).name);
    s.archivo_eventos = strrep(s.archivo_datos, '_datos.csv', '_eventos.csv');
    s.sesion = regexprep(fd(k).name, '^esp32_(\d{8}_\d{6}).*$', '$1');

    opts = detectImportOptions(s.archivo_datos);
    opts = setvartype(opts, 'state', 'string');
    s.datos = readtable(s.archivo_datos, opts);

    oe = detectImportOptions(s.archivo_eventos, 'Delimiter', ',');
    oe = setvartype(oe, {'event','detail'}, 'string');
    oe = setvartype(oe, {'host_monotonic_s','sample','esp32_time_us'}, 'double');
    s.ev = readtable(s.archivo_eventos, oe);

    rx = s.ev.detail(s.ev.event == "rx");
    s.fw = string(regexp(rx(find(startsWith(rx, "P03B-ID"), 1)), 'P03B-ID [^ |]+', 'match', 'once'));

    s.corridas = segmentar(s);
    S = [S, s]; %#ok<AGROW>
end
end

% -------------------------------------------------------------------------
function C = segmentar(s)
ev = s.ev;
d = s.datos;
num = d.number;
modo = string(ev.detail);
iCtrl = find(ev.event == "mode" & modo == "Control activo");
C = struct([]);
for j = 1:numel(iCtrl)
    m0 = ev.sample(iCtrl(j));
    % fin: siguiente evento de modo distinto de Control activo
    kFin = find((1:height(ev))' > iCtrl(j) & ev.event == "mode" & modo ~= "Control activo", 1);
    if isempty(kFin)
        m1 = num(end);
    else
        m1 = ev.sample(kFin) - 1;
    end
    % motivo del fin
    kPrev = find((1:height(ev))' > iCtrl(j) & ev.sample <= m1 + 2 & ...
        (ev.event == "fault" | (ev.event == "tx" & modo == "S") | startsWith(modo, "PARADA") | startsWith(modo, "PROTECCION")));
    fin = strjoin(unique(modo(kPrev), 'stable'), ' / ');

    % F2 que lanzó esta corrida
    kF2 = find((1:height(ev))' < iCtrl(j) & ev.event == "tx" & startsWith(modo, "F2"), 1, 'last');
    % referencias: la vigente al iniciar F2 + REF EN F2 durante el control
    kRefPrev = find((1:height(ev))' < iCtrl(j) & ev.event == "reference_confirmed", 1, 'last');
    ref0 = str2double(modo(kRefPrev));
    kR = find((1:height(ev))' > iCtrl(j) & ev.event == "reference_confirmed" & ev.sample <= m1);
    % solo cambios reales durante el CONTROL (los REF repetidos sin cambio se conservan como evento)
    cambios = [m0, ref0; ev.sample(kR), str2double(modo(kR))];

    % configuración confirmada por el ESP32 antes de F2
    kInfo = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "INFO: base"), 1, 'last');
    kPwm = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "INFO: PWM max"), 1, 'last');
    kR2 = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "F2 R2"), 1, 'last');
    kAct = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "ACTUADOR:"), 1, 'last');
    kGan = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "GANANCIAS"), 1, 'last');
    kRam = find((1:height(ev))' < iCtrl(j) & ev.event == "rx" & startsWith(modo, "RAMPA REF"), 1, 'last');

    c = struct();
    c.m0 = m0; c.m1 = m1;
    c.i0 = find(num >= m0, 1); c.i1 = find(num <= m1, 1, 'last');
    c.cambios = cambios;
    c.f2 = modo(kF2);
    c.info = modo(kInfo); c.pwm = modo(kPwm); c.r2 = modo(kR2);
    c.actuador = modo(kAct); c.gan = modo(kGan); c.rampa = modo(kRam);
    c.fin = string(fin);
    C = [C, c]; %#ok<AGROW>
end
end

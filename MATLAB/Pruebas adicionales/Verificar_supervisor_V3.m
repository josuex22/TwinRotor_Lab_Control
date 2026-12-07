function T = Verificar_supervisor_V3(archivo)
% Verificacion offline: no requiere Simulink ni se comunica con hardware.
% Uso: Verificar_supervisor_V3 (busca el TAR.GZ en Descargas).
if nargin == 0
    archivo = fullfile(getenv('USERPROFILE'),'Downloads','Datos_TwinRotor.tar.gz');
end
assert(isfile(archivo),'No se encontro el archivo comprimido.');
carpeta = tempname;
mkdir(carpeta);
limpiar = onCleanup(@() rmdir(carpeta,'s')); %#ok<NASGU>
untar(archivo,carpeta);
% La funcion del supervisor esta incluida al final de este mismo archivo.
% No se cambia el path ni la carpeta actual.
fprintf('Verificar_supervisor_V3: supervisor local incluido.\n');

% Seis cortes historicos y una corrida escalonada sin corte.
archivos = {'142148_791432';'173619_829532';'180224_185562'; ...
            '180421_457710';'180650_185124';'180829_585147';'181035_697886'};
inicio = [3105;149429;3416;6363;2262;1959;4071];
muestras = [960;5360;5010;1969;1543;3522;5500];
esperado = [4064;154788;8425;8331;3804;5480;NaN];
codigoEsperado = [ones(6,1);0];
codigo = zeros(7,1); corte = NaN(7,1); progreso = NaN(7,1);
for j = 1:7
    nombre = ['esp32_20261201_' archivos{j} '_datos.csv'];
    D = readtable(fullfile(carpeta,'registros',nombre));
    ix = find(D.mode==12 & D.number>=inicio(j) & isfinite(D.reference_final));
    assert(numel(ix)>=muestras(j),'Corrida incompleta: %s',nombre);
    D = D(ix(1:muestras(j)),:);
    assert(D.number(1)==inicio(j) && all(diff(D.number)==1),'Corrida no continua.');
    for k=1:height(D)
        [c,diag] = supervisorLocalV3(D.esp32_elapsed_us(k)/1e6, ...
            D.angle(k),D.speed(k),D.reference_final(k),D.ramp(k), ...
            D.mode(k),uint16(D.safety(k)),60,k==1,false);
        if c~=0
            codigo(j)=double(c); corte(j)=D.number(k); progreso(j)=diag(2);
            break
        end
    end
end
coincide = codigo==codigoEsperado & (corte==esperado | (isnan(corte)&isnan(esperado)));
T = table(string(archivos),codigoEsperado,codigo,esperado,corte,progreso,coincide, ...
    'VariableNames',{'Sesion','CodigoEsperado','CodigoObtenido','MuestraEsperada', ...
    'MuestraObtenida','ProgresoGrados','Coincide'});
disp(T);
fprintf('Coincidencias exactas: %d de %d\n',sum(coincide),height(T));
if ~all(coincide)
    warning('Hay diferencias que deben investigarse antes de usar el supervisor en Simulink.');
end
end


function [stopCode, diagnosis] = supervisorLocalV3(t, theta, gyro, ...
    rFinal, rRamp, modo, seguridad, limite, reset, propuesta)
% Reproducción offline de Vigilante.check. Sin comunicación ni actuadores.
% t en segundos de ESP32 (expandir el rollover antes), theta/r en grados,
% gyro en grados/s, seguridad uint16, limite positivo de PARAMS.
% reset: pulso al iniciar reproducción. propuesta=false: lógica actual.
% stopCode uint8: 0 continúa, 1 saturación sin progreso, 2 crecimiento,
% 3 persistencia, 4 margen angular, 5 capacidad de historial insuficiente.
% diagnosis: [edadSat, progreso3, vDir3, eFinal, eRampa, deferido].
% Llamar una vez por trama recibida; incluir modos distintos de CONTROL
% para restablecer estados. En Simulink, usar sample-and-hold sobre la trama.
persistent times angles n lastRef satSince grace bandSince graceUsed
persistent defUntil defUsed
N = 2048;
if isempty(n)
    times = zeros(1,N);
    angles = zeros(1,N);
    n = 0;
    lastRef = NaN;
    satSince = NaN;
    grace = NaN;
    bandSince = NaN;
    graceUsed = false;
    defUntil = NaN;
    defUsed = false;
end
if reset || modo ~= 12 || rFinal ~= lastRef
    n = 0;
    lastRef = rFinal;
    satSince = NaN;
    grace = NaN;
    bandSince = NaN;
    graceUsed = false;
    defUntil = NaN;
    defUsed = false;
end
stopCode = uint8(0);
err = rFinal - theta;
diagnosis = [0, NaN, NaN, err, rRamp-theta, 0];
if modo ~= 12 || isnan(rFinal), return, end
if abs(theta) >= limite-3 && theta*gyro > 0
    stopCode = uint8(4);
    return
end
drop = 0;
while drop+1 < n && times(drop+2) <= t-8
    drop = drop+1;
end
if drop > 0
    times(1:n-drop) = times(drop+1:n);
    angles(1:n-drop) = angles(drop+1:n);
    n = n-drop;
end
if n == N
    stopCode = uint8(5);
    return
end
n = n+1;
times(n) = t;
angles(n) = theta;
sat = bitand(uint16(seguridad), uint16(32)) ~= 0;
if ~sat
    satSince = NaN;
    defUntil = NaN;
    defUsed = false;
elseif isnan(satSince)
    satSince = t;
end
if sat, diagnosis(1) = t-satSince; end
if sat && t-satSince >= 3
    i = find(times(1:n) <= t-3, 1, 'last');
    if ~isempty(i) && times(i) < t
        old = angles(i);
        direction = 1;
        if rFinal < old, direction = -1; end
        progress = abs(rFinal-old)-abs(err);
        speed = direction*(theta-old)/(t-times(i));
        diagnosis(2:3) = [progress, speed];
        if progress < .5 && speed < .2
            defer = false;
            if propuesta
                j = find(times(1:n) <= t-2, 1, 'last');
                k = find(times(1:n) <= t-1, 1, 'last');
                a = angles(j);
                b = angles(k);
                moving = j < k && (rFinal-a)*(rFinal-b) > 0 && (rFinal-b)*err > 0 && ...
                    direction*(b-a)/(times(k)-times(j)) >= .2 && ...
                    direction*(theta-b)/(t-times(k)) >= .2;
                if moving && ~defUsed
                    defUsed = true;
                    defUntil = t+1;
                end
                defer = moving && t < defUntil;
            end
            if ~defer
                stopCode = uint8(1);
                return
            end
            diagnosis(6) = 1;
        else
            defUntil = NaN;
        end
    end
end
if t-times(1) < 8, return, end
split = find(times(1:n) <= t-4, 1, 'last');
before = angles(1:split);
recent = angles(split+1:n);
[code,swing] = oscillation(before,recent,rFinal);
if code ~= 6
    grace = NaN;
    bandSince = NaN;
    stopCode = code;
    return
end
stopCode = uint8(2);
if sat || abs(theta) >= limite || (limite == 35 && swing >= 40)
    return
end
distance = abs(err);
approaching = sign(err)*gyro;
if distance > .5
    if approaching <= 0 && (isnan(grace) || distance > 1), return, end
    if distance > 1 && (limite ~= 60 || distance > 2 || distance-.5 > approaching*.25)
        return
    end
end
if isnan(grace)
    if graceUsed, return, end
    graceUsed = true;
    grace = t;
end
if distance <= .5
    if isnan(bandSince), bandSince = t; end
    if t-bandSince >= .15 && bandSince-grace <= 2-.15
        stopCode = uint8(0);
        return
    end
else
    bandSince = NaN;
end
if t-grace < 2, stopCode = uint8(0); end
end

function [code,swing] = oscillation(prior,recent,reference)
code = uint8(0);
swing = max(recent)-min(recent);
if swing <= 2, return, end
grows = swing > 1.5*(max(prior)-min(prior));
[e,k] = extrema(recent);
if swing >= 35 && grows && k >= 2
    code = uint8(6); % vía rápida; resuelta por el llamador
    return
end
if swing >= 10 && k > 0 && abs(e(1)-reference) > .5
    i = find(recent == e(1),1);
    edge = e(1)-reference;
    j = i+1;
    while j <= numel(recent) && abs(recent(j)-reference) > .5 && ...
            (recent(j)-reference)*edge > 0
        j = j+1;
    end
    if j > numel(recent), return, end
    [e,k] = extrema(recent(j:end));
end
if k < 4, return, end
d = abs(diff(e(1:k)));
if grows && d(end) > 1.10*d(end-2)
    code = uint8(2);
elseif numel(d) >= 4 && min(d(end-3:end)) >= .85*max(d(end-3:end))
    code = uint8(3);
end
end

function [e,k] = extrema(a)
e = zeros(1,numel(a));
k = 0;
lo = a(1);
hi = a(1);
direction = 0;
for i = 2:numel(a)
    x = a(i);
    if direction == 0
        lo = min(lo,x);
        hi = max(hi,x);
        if x-lo >= 2
            direction = 1;
        elseif hi-x >= 2
            direction = -1;
        end
    elseif direction == 1
        hi = max(hi,x);
        if hi-x >= 2
            k = k+1;
            e(k) = hi;
            lo = x;
            direction = -1;
        end
    else
        lo = min(lo,x);
        if x-lo >= 2
            k = k+1;
            e(k) = lo;
            hi = x;
            direction = 1;
        end
    end
end
end


function T = Comparar_rampas_PID2()
% Comparacion offline de rampas con PID 2 y vigilante original.
% No modifica el SLX, no comunica con hardware ni cambia protecciones.
% Usa preferentemente la copia del modelo que ya esta abierta.
m = 'TwinRotor_NoLineal';
if bdIsLoaded(m)
    ruta = fileparts(get_param(m,'FileName'));
else
    f = which('simular_twin');
    assert(~isempty(f),'Abre primero el modelo TwinRotor_NoLineal.slx.');
    ruta = fileparts(f);
end
assert(isfile(fullfile(ruta,'simular_twin.m')) && ...
    isfile(fullfile(ruta,'parametros_twin_rotor.m')), ...
    'No se encontraron las funciones en la carpeta del modelo abierto.');
cd(ruta);
addpath(ruta,'-begin');
rehash;
assert(strcmpi(which('simular_twin'),fullfile(ruta,'simular_twin.m')) && ...
    strcmpi(which('parametros_twin_rotor'),fullfile(ruta,'parametros_twin_rotor.m')), ...
    'Hay otra copia del proyecto en la ruta de MATLAB.');
fprintf('Proyecto utilizado: %s\n',ruta);

rampas = [10 8 6 4];
refs = [-30 30];
tCambio = 5; tf = 35; banda = 1; limite = 60;
C = NaN(8,12); fila = 0;
colores = lines(numel(rampas));
for r = refs
    figure('Name',sprintf('PID 2: rampas hacia %+g grados',r));
    tiledlayout(3,1);
    ax1 = nexttile; hold(ax1,'on'); grid(ax1,'on');
    stairs(ax1,[0 tCambio tf],[0 r r],'--','Color',[.55 .55 .55], ...
        'DisplayName','Referencia final');
    yline(ax1,r+banda,':','HandleVisibility','off');
    yline(ax1,r-banda,':','HandleVisibility','off');
    title(ax1,sprintf('PID 2: 0 a %+g grados (hasta primer aviso)',r));
    ylabel(ax1,'Posicion [grados]');
    ax2 = nexttile; hold(ax2,'on'); grid(ax2,'on');
    ylabel(ax2,'Control efectivo [us]');
    yline(ax2,20,'--','HandleVisibility','off');
    yline(ax2,-20,'--','HandleVisibility','off');
    ax3 = nexttile; hold(ax3,'on'); grid(ax3,'on');
    ylabel(ax3,'SAT continua [s]'); xlabel(ax3,'Tiempo [s]');
    yline(ax3,3,'--','HandleVisibility','off');
    for j = 1:numel(rampas)
        q = parametros_twin_rotor();
        q.Kp=2.49; q.Ki=.39; q.Kd=1; q.vci=11.28;
        q.rampa=rampas(j); q.filtro=0; q.adelanto=0;
        q.perturbar=0; q.ruidoDatos=[0 0 0; tf 0 0];
        q.modo=0; q.medidaReal=0;
        q.secuencia=5; q.refDatos=[0 0; tCambio r; tf r]; q.tf=tf;
        s=simular_twin(q);
        t=s.t(:); th=s.theta(:); tm=s.theta_m(:); w=s.omega_m(:);
        rf=s.ref_final(:); rr=s.ref_rampa(:);
        ua=s.u_antes(:); us=s.u_sat(:); ue=s.u_ef(:);
        assert(all(isfinite([t;th;tm;w;rf;rr;ua;us;ue])) && ...
            all([numel(th),numel(tm),numel(w),numel(rf),numel(rr), ...
            numel(ua),numel(us),numel(ue)]==numel(t)) && all(diff(t)>0), ...
            'Senales simuladas invalidas.');
        k0=find(abs(rf-r)<1e-9,1,'first');
        assert(~isempty(k0),'La referencia personalizada no fue aplicada.');
        sat=ua~=us; seguridad=uint16(32).*uint16(sat);
        edad=zeros(size(t)); code=uint8(0); kfin=numel(t);
        diag=[0 NaN NaN NaN NaN 0];
        for k=1:numel(t)
            [code,diag]=supervisorLocal(t(k),tm(k),w(k),rf(k),rr(k), ...
                12,seguridad(k),limite,k==1,false);
            edad(k)=diag(1);
            if code~=0, kfin=k; break; end
        end
        ii=1:kfin; jj=k0:kfin;
        nom=sprintf('%g grados/s',q.rampa);
        plot(ax1,t(ii),th(ii),'Color',colores(j,:),'LineWidth',1.6,'DisplayName',nom);
        plot(ax2,t(ii),ue(ii),'Color',colores(j,:),'LineWidth',1.3,'DisplayName',nom);
        plot(ax3,t(ii),edad(ii),'Color',colores(j,:),'LineWidth',1.3,'DisplayName',nom);
        corte=NaN; angCorte=NaN; establecimiento=NaN; llegada=NaN;
        if code~=0
            corte=t(kfin); angCorte=tm(kfin);
            plot(ax1,corte,th(kfin),'x','Color',colores(j,:), ...
                'MarkerSize',10,'LineWidth',2,'HandleVisibility','off');
        end
        iae=NaN; sobre=NaN; errFinal=NaN; tRampa=NaN;
        if ~isempty(jj)
            e=rf(jj)-th(jj);
            iae=trapz(t(jj),abs(e));
            sobre=max(0,max(sign(r)*(th(jj)-r)));
            errFinal=abs(e(end));
            kr=find(abs(rr(jj)-r)<1e-8,1,'first');
            if ~isempty(kr), tRampa=t(jj(kr))-t(k0); end
            kl=find(abs(e)<=banda,1,'first');
            if ~isempty(kl), llegada=t(jj(kl))-t(k0); end
            % Un corte nunca se clasifica como establecimiento exitoso.
            % Exigir permanecer en banda hasta el final y al menos 1 s.
            if code==0
                ku=find(abs(e)>banda,1,'last');
                if isempty(ku), ks=1; else, ks=ku+1; end
                if ks<=numel(jj) && t(kfin)-t(jj(ks))>=1
                    establecimiento=t(jj(ks))-t(k0);
                end
            end
        end
        satTotal=sum(diff(t(ii)).*double(sat(1:kfin-1)));
        fila=fila+1;
        C(fila,:)=[r,q.rampa,double(code),corte,angCorte,tRampa,llegada, ...
            establecimiento,sobre,errFinal,max(edad(ii)),satTotal];
        fprintf('Ref %+g | rampa %g | codigo %d | IAE hasta fin/aviso %.3f grados*s\n', ...
            r,q.rampa,code,iae);
        if code~=0
            fprintf('  Corte t=%.3f s, angulo=%.3f, progreso=%.4f, vDir=%.4f\n', ...
                corte,angCorte,diag(2),diag(3));
        end
    end
    legend(ax1,'Location','best'); legend(ax2,'Location','best');
    legend(ax3,'Location','best'); linkaxes([ax1 ax2 ax3],'x'); xlim(ax1,[0 tf]);
end
T=array2table(C,'VariableNames',{'Ref_deg','Rampa_deg_s','Codigo','Corte_s', ...
    'Angulo_corte_deg','Duracion_rampa_s','Primera_entrada_banda_s', ...
    'Establecimiento_s','Sobreimpulso_deg','Error_ultimo_deg', ...
    'SAT_continua_max_s','SAT_total_s'});
disp(T);
fprintf('\nCodigo 0: sin aviso; 1: SAT sin progreso; 2/3: oscilacion; 4: margen; 5: historial insuficiente.\n');
fprintf('Tiempos de rampa, entrada y establecimiento desde el cambio de referencia. Banda +/-1 grado.\n');
fprintf('NaN: no alcanzado o no aplicable. Una X marca el primer aviso.\n');
fprintf('El umbral de 3 s no implica corte por si solo: tambien debe fallar el progreso.\n');
fprintf('Modelo nominal no validado para los estancamientos reales. No aplicar ajustes a hardware a partir de esta prueba sola.\n');
end

function [stopCode, diagnosis] = supervisorLocal(t, theta, gyro, ...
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

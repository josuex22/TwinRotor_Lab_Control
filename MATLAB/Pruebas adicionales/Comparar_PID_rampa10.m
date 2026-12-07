function T=Comparar_PID_rampa10()
% Comparacion nominal offline. No modifica el SLX ni comunica con hardware.
m='TwinRotor_NoLineal';
assert(bdIsLoaded(m),'Abre primero TwinRotor_NoLineal.slx en Simulink.');
ruta=fileparts(get_param(m,'FileName'));
assert(isfile(fullfile(ruta,'simular_twin.m')) && isfile(fullfile(ruta,'parametros_twin_rotor.m')), 'Faltan las funciones junto al modelo abierto.');
cd(ruta); addpath(ruta,'-begin'); rehash;
assert(strcmpi(which('simular_twin'),fullfile(ruta,'simular_twin.m')) && strcmpi(which('parametros_twin_rotor'),fullfile(ruta,'parametros_twin_rotor.m')),'Conflicto de rutas del proyecto.');
G=[1.90 .55 1.20; 2.30 .75 .80]; nombres=["Actual";"Candidato"];
refs=[-2 2 -5 5 -10 10 -20 20 -30 30]; tf=35; tc=5;
A=nan(2*numel(refs),10); nombre=strings(size(A,1),1); fila=0;
for r=refs
    banda=.3; if abs(r)>10, banda=.5; end; if abs(r)>20, banda=1; end
    figure('Name',sprintf('PID: 0 a %+g grados',r)); tiledlayout(2,1);
    ax1=nexttile; hold(ax1,'on'); grid(ax1,'on'); ylabel(ax1,'Posicion [grados]');
    stairs(ax1,[0 tc tf],[0 r r],'k--','DisplayName','Referencia');
    yline(ax1,r+banda,':','HandleVisibility','off'); yline(ax1,r-banda,':','HandleVisibility','off');
    ax2=nexttile; hold(ax2,'on'); grid(ax2,'on'); ylabel(ax2,'Mando [us]'); xlabel(ax2,'Tiempo [s]');
    yline(ax2,20,'--','HandleVisibility','off'); yline(ax2,-20,'--','HandleVisibility','off');
    for j=1:2
        q=parametros_twin_rotor(); q.Kp=G(j,1); q.Ki=G(j,2); q.Kd=G(j,3); q.vci=2; q.rampa=10;
        q.filtro=0; q.adelanto=0; q.perturbar=0; q.modo=0; q.medidaReal=0;
        q.ruidoDatos=[0 0 0;tf 0 0]; q.secuencia=5; q.refDatos=[0 0;tc r;tf r]; q.tf=tf;
        s=simular_twin(q); t=s.t(:); th=s.theta(:); tm=s.theta_m(:); w=s.omega_m(:); rf=s.ref_final(:); rr=s.ref_rampa(:);
        ua=s.u_antes(:); us=s.u_sat(:); ue=s.u_ef(:); sat=ua~=us;
        assert(all(isfinite([t;th;tm;w;rf;rr;ua;us;ue])) && all(diff(t)>0),'Senales invalidas.');
        k0=find(abs(rf-r)<1e-9,1); assert(~isempty(k0),'Referencia no aplicada.');
        kfin=numel(t); edad=0; code=uint8(0);
        for k=1:numel(t)
            [code,dg]=supervisorLocal(t(k),tm(k),w(k),rf(k),rr(k),12,uint16(sat(k))*uint16(32),60,k==1,false);
            edad=max(edad,dg(1)); if code~=0, kfin=k; break; end
        end
        ii=1:kfin; jj=k0:kfin; ts=NaN; sobre=NaN; iae=NaN; err=NaN; corte=NaN;
        if ~isempty(jj)
            e=abs(r-th(jj)); sobre=max(0,max(sign(r)*(th(jj)-r))); err=e(end); iae=trapz(t(jj),e);
            if code==0
                last=find(e>banda,1,'last'); if isempty(last), last=0; end
                if last<numel(jj) && t(kfin)-t(jj(last+1))>=1, ts=t(jj(last+1))-t(k0); end
            end
        end
        h=plot(ax1,t(ii),th(ii),'LineWidth',1.5,'DisplayName',char(nombres(j))); plot(ax2,t(ii),ue(ii),'Color',h.Color,'DisplayName',char(nombres(j)));
        if code~=0, corte=t(kfin); plot(ax1,corte,th(kfin),'x','Color',h.Color,'HandleVisibility','off'); end
        fila=fila+1; nombre(fila)=nombres(j); A(fila,:)=[r,double(code),corte,ts,sobre,err,iae,edad,sum(sat(ii))*q.Ts,max(abs(ue(ii)))];
    end
    legend(ax1,'Location','best'); legend(ax2,'Location','best'); linkaxes([ax1 ax2],'x'); xlim(ax1,[0 tf]);
end
T=array2table(A,'VariableNames',{'Ref_deg','Codigo','Corte_s','Establecimiento_s','Sobreimpulso_deg','Error_final_deg','IAE_deg_s','SAT_continua_s','SAT_total_aprox_s','Max_u_us'});
T=addvars(T,nombre,'Before',1,'NewVariableNames','PID'); disp(T);
fprintf('Solo modelo nominal. NaN en establecimiento: no alcanzado o corte. Bandas: 0.3, 0.5 o 1 grado segun amplitud.\n');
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

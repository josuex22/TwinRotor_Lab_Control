function T = Evaluar_vigilante_Simulink()
% Ensayo offline del modelo Simulink y del vigilante original.
% Requiere simular_twin.m, parametros_twin_rotor.m y supervisorSaturacion.m
% en la ruta de MATLAB. No cambia el SLX ni comunica con hardware.
% Evalua la trayectoria hasta el primer aviso; no modela la parada fisica.
assert(~isempty(which('simular_twin')) && ~isempty(which('parametros_twin_rotor')), ...
    'Abre la carpeta TwinRotor_Simulink en MATLAB.');
assert(~isempty(which('supervisorSaturacion')), ...
    'Agrega a la ruta la carpeta que contiene supervisorSaturacion.m.');

G = [1.45 0.70 1.00 2.00; 1.86 0.59 1.00 0.00; 2.49 0.39 1.00 11.28];
nombres = ["Original 204"; "PID 1"; "PID 2"];
referencias = [-30 30];
tCambio = 5; tf = 35; limite = 60; % Condiciones nominales de ensayo
C = zeros(6,11); nombre = strings(6,1); fila = 0;
for r = referencias
    figure('Name',sprintf('Vigilante original: 0 a %g grados',r));
    tiledlayout(2,1); ax1=nexttile; hold(ax1,'on'); grid(ax1,'on');
    stairs(ax1,[0 tCambio tf],[0 r r],'k--','DisplayName','Referencia');
    ylabel(ax1,'Posicion [grados]'); title(ax1,sprintf('Referencia %g grados: hasta primer aviso',r));
    ax2=nexttile; hold(ax2,'on'); grid(ax2,'on');
    ylabel(ax2,'Control [us]'); xlabel(ax2,'Tiempo [s]');
    yline(ax2,20,'k--','HandleVisibility','off');
    yline(ax2,-20,'k--','HandleVisibility','off');
    colors=lines(3);
    for j=1:3
        q=parametros_twin_rotor();
        q.Kp=G(j,1); q.Ki=G(j,2); q.Kd=G(j,3); q.vci=G(j,4);
        q.filtro=0; q.adelanto=0; q.perturbar=0;
        q.ruidoDatos=[0 0 0; tf 0 0]; q.modo=0; q.medidaReal=0;
        q.secuencia=5; q.refDatos=[0 0; tCambio r; tf r]; q.tf=tf;
        s=simular_twin(q);
        t=s.t(:); theta=s.theta_m(:); w=s.omega_m(:);
        rf=s.ref_final(:); rr=s.ref_rampa(:);
        % Como el firmware, detectar recorte real, no PWM redondeado en el limite.
        sat=s.u_antes(:)~=s.u_sat(:);
        seg=uint16(sat).*uint16(32);
        assert(numel(t)==numel(theta) && numel(t)==numel(seg) && ...
            all(isfinite([t;theta;w;rf;rr;s.u_antes(:);s.u_sat(:)])), ...
            'Senales incompletas o no finitas.');
        clear supervisorSaturacion
        code=uint8(0); kfin=numel(t); edadMax=0;
        diag=[0 NaN NaN NaN NaN 0];
        for k=1:numel(t)
            [code,diag]=supervisorSaturacion(t(k),theta(k),w(k), ...
                rf(k),rr(k),12,seg(k),limite,k==1,false);
            edadMax=max(edadMax,diag(1));
            if code~=0, kfin=k; break; end
        end
        ii=1:kfin;
        plot(ax1,t(ii),theta(ii),'Color',colors(j,:),'LineWidth',1.5,'DisplayName',char(nombres(j)));
        plot(ax2,t(ii),s.u_ef(ii),'Color',colors(j,:),'LineWidth',1.2,'DisplayName',char(nombres(j)));
        tCorte=NaN; progreso=NaN; vDir=NaN; angCorte=NaN;
        if code~=0
            tCorte=t(kfin); angCorte=theta(kfin); progreso=diag(2); vDir=diag(3);
            plot(ax1,tCorte,angCorte,'x','Color',colors(j,:),'MarkerSize',10,'LineWidth',2,'HandleVisibility','off');
        end
        fila=fila+1; nombre(fila)=nombres(j);
        % Final es la ultima muestra valida: aviso o fin de la simulacion.
        C(fila,:)=[r,double(code),tCorte,tCorte-tCambio,angCorte,theta(kfin), ...
            abs(r-theta(kfin)),edadMax,progreso,vDir,sum(sat(ii))*q.Ts];
    end
    legend(ax1,'Location','best'); legend(ax2,'Location','best');
    xlim(ax1,[0 tf]); xlim(ax2,[0 tf]);
end
clear supervisorSaturacion
T=array2table(C,'VariableNames',{'Ref_deg','Codigo','Corte_s','Corte_desde_escalon_s', ...
    'Angulo_corte_deg','Angulo_ultimo_deg','Error_ultimo_deg','SAT_continua_max_s', ...
    'Progreso_3s_deg','Vel_dir_deg_s','SAT_acumulada_aprox_s'});
T=addvars(T,nombre,'Before',1,'NewVariableNames','PID');
disp(T);
fprintf('\nCodigo 0: sin aviso; 1: saturacion sin progreso; 2/3: oscilacion; 4: margen angular; 5: historial insuficiente.\n');
fprintf('Una X indica el primer aviso. Las curvas terminan alli; no se simula el apagado fisico.\n');
fprintf('Los resultados son del modelo nominal; no demuestran que la planta real pueda alcanzar la referencia.\n');
end

function [M,T,A,carpeta]=validar_lazo_cerrado(datos)
if nargin<1, datos=[]; end
[carpeta,fig]=salidas_ensayo('lazo'); M=table(); T=table(); A=table();
for id=1:2
    [r,q]=leer_prueba(id,datos); q.modo=0; s=simular_twin(q);
    % Auditoría independiente: alimentar al PID posición y velocidad registradas.
    qa=q; qa.medidaReal=1; aud=simular_twin(qa);
    A=[A;table(id,max(abs(aud.ref_rampa-r.ramp)),sqrt(mean((aud.u_sat-r.output).^2)),...
        sqrt(mean((aud.terminos(:,2)-r.integral).^2)),mean(aud.pwm1==r.pwm1 & aud.pwm2==r.pwm2),...
        mean((aud.terminos(:,6)~=0)==(r.ic~=0)),mean((aud.terminos(:,7)~=0)==(r.antiwindup~=0)),...
        mean((aud.terminos(:,5)~=0)==(r.cf~=0)),...
        'VariableNames',{'prueba','maxDifRampa_deg','RMSE_orden_us','RMSE_integral_us','fraccionPWMidenticos','acuerdoIC','acuerdoAW','acuerdoCF'})]; %#ok<AGROW>
    errores=[s.theta-r.angle,s.omega-r.speed,s.u_ef-r.u,s.pwm1-r.pwm1,s.pwm2-r.pwm2];
    vals=sqrt(mean(errores.^2)); satSim=abs(s.u_antes-s.u_sat)>1e-9;
    M=[M;array2table([id vals sqrt(mean((s.ref_rampa-s.theta).^2)) sqrt(mean((r.ramp-r.angle).^2)) sum(satSim)*q.Ts sum(r.saturated~=0)*q.Ts],...
        'VariableNames',{'prueba','RMSE_modelo_deg','RMSE_modelo_dps','RMSE_u_us','RMSE_pwm1_us','RMSE_pwm2_us','RMSE_seguimiento_sim_deg','RMSE_seguimiento_real_deg','satSim_s','satReal_s'})]; %#ok<AGROW>
    cortes=[1;find(diff(r.reference_final)~=0)+1;height(r)+1]; previo=0;
    for k=1:numel(cortes)-1
        ix=cortes(k):cortes(k+1)-1; destino=r.reference_final(ix(1));
        for modelo=["real","simulado"]
            if modelo=="real", y=r.angle(ix); sat=r.saturated(ix)~=0; ramp=r.ramp(ix); else, y=s.theta(ix);sat=satSim(ix);ramp=s.ref_rampa(ix);end
            t=(0:numel(y)-1)'*q.Ts; p=(y-previo)/(destino-previo);
            i10=find(p>=0.1,1); i90=find(p>=0.9,1); subida=NaN;
            if ~isempty(i10)&&~isempty(i90), subida=t(i90)-t(i10); end
            fuera=find(abs(y-destino)>0.02*abs(destino-previo),1,'last');
            est=NaN; if isempty(fuera), est=0; elseif fuera<numel(y), est=t(fuera+1); end
            cola=max(1,numel(y)-round(1/q.Ts)+1):numel(y);
            T=[T;table(id,k,modelo,previo,destino,r.t(ix(1)),subida,est,max(0,100*(max(p)-1)),...
                mean(destino-y(cola)),sqrt(mean((ramp-y).^2)),sum(sat)*q.Ts,...
                'VariableNames',{'prueba','tramo','fuente','desde_deg','hasta_deg','inicio_s','subida10a90_s','establecimiento2pct_s','sobreimpulso_pct','errorFinal1s_deg','RMSE_rampa_deg','sat_s'})]; %#ok<AGROW>
        end
        previo=destino;
    end
    f=figure('Visible','off','Position',[30 30 1150 900],'Color','w'); tiledlayout(4,1,'TileSpacing','compact');
    nexttile;plot(r.t,[r.angle s.theta r.ramp]);hold on;stairs(r.t,r.reference_final,':');legend('Real','Simulink','Rampa real','Referencia final');ylabel('Posición (°)');grid on; title(sprintf('Prueba %d · PID en lazo cerrado',id));
    nexttile;plot(r.t,[r.speed s.omega]);legend('Real','Simulink');ylabel('Velocidad (°/s)');grid on;
    nexttile;plot(r.t,[r.u s.u_ef]);legend('Real','Simulink');ylabel('Diferencial (µs)');grid on;
    nexttile;plot(r.t,[r.pwm1 s.pwm1 r.pwm2 s.pwm2]);legend('M1 real','M1 sim.','M2 real','M2 sim.');ylabel('PWM (µs)');xlabel('Tiempo desde el primer cambio (s)');grid on;
    guardar_figura(f,fig,sprintf('lazo_%d',id));save(fullfile(carpeta,sprintf('lazo_%d.mat',id)),'r','q','s','aud');
end
writetable(M,fullfile(carpeta,'metricas_lazo.csv'));writetable(T,fullfile(carpeta,'transiciones.csv'));writetable(A,fullfile(carpeta,'auditoria_pid.csv')); disp(M); disp(T); disp(A)
end

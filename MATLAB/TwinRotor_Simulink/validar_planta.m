function [M,carpeta]=validar_planta(datos)
if nargin<1, datos=[]; end
[carpeta,fig]=salidas_ensayo('planta'); M=table(); resumen=table();
for id=1:2
    [r,q,info]=leer_prueba(id,datos); q.modo=1; s=simular_twin(q);
    N=height(r); n=round(q.L/q.Ts); u=[q.histDatos(1:n,2);r.u]; u=u(1:N);
    assert(max(abs(s.u_ret-u))<1e-10,'Historial de PWM desalineado.');
    th=zeros(N,1); w=th; z=th; th(1)=q.theta0; w(1)=q.w0; z(1)=q.z0;
    for j=1:N-1
        acc=q.K*(u(j)-q.d-z(j))-q.a*w(j)-q.F*tanh(w(j)/q.vf);
        w(j+1)=w(j)+q.Ts*acc;
        th(j+1)=th(j)+q.Ts*(w(j)+w(j+1))/2;
        dx=th(j+1)-th(j); z(j+1)=z(j)+(q.H*dx-abs(dx)*z(j))/q.R;
    end
    dif=max(abs([th-s.theta,w-s.omega,z-s.z]),[],1);
    assert(all(dif<1e-8),'Discrepancia Simulink/recurrencia.');
    e=s.theta-r.angle; v=s.omega-r.speed;
    M=[M; table(id,sqrt(mean(e.^2)),sqrt(mean(v.^2)),mean(abs(e)),max(abs(e)),e(end),...
        max(s.omega)-max(r.speed),min(s.omega)-min(r.speed),dif(1),dif(2),dif(3),...
        'VariableNames',{'prueba','RMSE_deg','RMSE_dps','MAE_deg','maxAbs_deg','finalSimMenosReal_deg','difPicoPos_dps','difPicoNeg_dps','difAlgTheta','difAlgOmega','difAlgZ'})]; %#ok<AGROW>
    resumen=[resumen;info]; %#ok<AGROW>
    f=figure('Visible','off','Position',[80 80 1080 780],'Color','w');
    tiledlayout(3,1,'TileSpacing','compact'); nexttile; plot(r.t,[r.angle s.theta]); hold on; stairs(r.t,r.reference_final,':'); ylabel('Posición (°)'); legend('Real','Simulink','Referencia'); grid on;
    title(sprintf('Prueba %d · reproducción con PWM medidos',id)); nexttile; plot(r.t,[r.speed s.omega]); ylabel('Velocidad (°/s)'); grid on; legend('Real','Simulink');
    nexttile; plot(r.t,e); yline(0,':'); ylabel('Simulada − real (°)'); xlabel('Tiempo desde el primer cambio (s)'); grid on;
    guardar_figura(f,fig,sprintf('planta_%d',id));
    save(fullfile(carpeta,sprintf('prueba_%d.mat',id)),'r','q','s','info');
end
writetable(M,fullfile(carpeta,'metricas_planta.csv')); writetable(resumen,fullfile(carpeta,'seleccion.csv')); disp(M)
end

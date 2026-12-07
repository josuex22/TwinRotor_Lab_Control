function M=explorar_robustez(casos,prueba,datos)
% casos es un struct array con .nombre y .cambios (campos de q).
% Ejemplo: struct('nombre',"friccion exploratoria",'cambios',struct('F',13)).
if nargin<1, casos=struct('nombre',"nominal",'cambios',struct()); end
if nargin<2, prueba=1; end
if nargin<3, datos=[]; end
[carpeta,~]=salidas_ensayo('robustez'); M=table();
for j=1:numel(casos)
    q=parametros_twin_rotor(); cambios=casos(j).cambios; campos=fieldnames(cambios);
    for k=1:numel(campos)
        c=campos{k}; assert(isfield(q,c),'Parámetro desconocido: %s',c); q.(c)=cambios.(c);
    end
    [r,q]=leer_prueba(prueba,datos,q); s=simular_twin(q);
    nombre=string(casos(j).nombre); e=s.ref_rampa-s.theta;
    fila=table(nombre,sqrt(mean(e.^2)),max(abs(e)),sum(abs(s.u_antes-s.u_sat)>1e-9)*q.Ts,max(abs(s.u_ef)),...
        sqrt(mean((s.theta-r.angle).^2)),'VariableNames',{'escenario','RMSE_seguimiento_deg','maxError_deg','saturacion_s','picoU_us','RMSE_con_registro_deg'});
    M=[M;fila]; %#ok<AGROW>
    save(fullfile(carpeta,sprintf('escenario_%02d.mat',j)),'nombre','q','s');
end
writetable(M,fullfile(carpeta,'escenarios.csv')); disp(M)
end

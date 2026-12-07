function [res,carpeta]=comprobar_modelo()
% Verifica el archivo guardado con su configuración predeterminada.
m='TwinRotor_NoLineal'; load_system(fullfile(fileparts(mfilename('fullpath')),[m '.slx']));
[carpeta,~]=salidas_ensayo('estructura');
b=find_system(m,'LookUnderMasks','none','FollowLinks','off','Type','block');
puertos=0; sinConexion={};
for k=1:numel(b)
    h=get_param(b{k},'PortHandles'); ports=[h.Inport(:);h.Outport(:)];
    for j=1:numel(ports)
        puertos=puertos+1;
        if get_param(ports(j),'Line')==-1, sinConexion{end+1}=b{k}; end %#ok<AGROW>
    end
end
assert(isempty(sinConexion),'Puertos desconectados en: %s',strjoin(unique(sinConexion),', '));
mw=get_param(m,'ModelWorkspace'); q=getVariable(mw,'q');
assert(q.Ts==0.01 && q.filtro==0 && q.adelanto==0 && q.perturbar==0 && q.modo==0);
out=sim(m); y=out.get('tr_theta'); assert(all(isfinite(y.Data)) && abs(y.Time(end)-q.tf)<1e-9);
res=table(string(version('-release')),numel(b),puertos,numel(sinConexion),q.Ts,y.Time(end),numel(y.Time),...
    'VariableNames',{'release','bloques','puertosInspeccionados','desconectados','Ts_s','fin_s','muestras'});
writetable(res,fullfile(carpeta,'modelo_guardado.csv'));disp(res)
end

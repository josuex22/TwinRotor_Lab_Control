function preparar_datos(origen)
% Copia portátil de las dos corridas activas. Elimina únicamente las filas
% ajenas al control de la copia en memoria y conserva los CSV de origen.
if nargin<1, origen=fullfile(getenv('USERPROFILE'),'Downloads'); end
destino=fullfile(fileparts(mfilename('fullpath')),'datos');
if ~isfolder(destino), mkdir(destino); end
archivos=["esp32_20261201_142531_463883_datos.csv","esp32_20261201_155545_055997_datos.csv"];
for id=1:2
    f=fullfile(destino,sprintf('corrida_%d.mat',id)); assert(~isfile(f),'La copia ya existe.');
    [~,~,info]=leer_prueba(id,origen); fuente=archivos(id);
    D=readtable(fullfile(origen,fuente),'VariableNamingRule','preserve');
    filasCSV=height(D); D=D(D.mode==12 & D.number>=info.numeroInicio & D.number<=info.numeroFin,:);
    assert(height(D)==info.muestrasModo12 && all(diff(D.number)==1));
    save(f,'D','fuente','filasCSV');
end
end

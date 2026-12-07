function T = Verificar_supervisor_historico(archivo)
% Verificacion offline: no requiere Simulink ni se comunica con hardware.
% Uso: Verificar_supervisor_historico (busca el TAR.GZ en Descargas).
if nargin == 0
    archivo = fullfile(getenv('USERPROFILE'),'Downloads','Datos_TwinRotor.tar.gz');
end
assert(isfile(archivo),'No se encontro el archivo comprimido.');
carpeta = tempname;
mkdir(carpeta);
carpetaOriginal = pwd;
limpiar = onCleanup(@() limpiarTemporal(carpetaOriginal,carpeta)); %#ok<NASGU>
untar(archivo,carpeta);
rutaSupervisor = fullfile(carpeta,'analisis_supervisor');
archivoSupervisor = fullfile(rutaSupervisor,'supervisorSaturacion.m');
assert(isfile(archivoSupervisor),'No se encontro el supervisor dentro del comprimido.');
% MATLAB prioriza la carpeta actual por encima de las carpetas de la ruta.
% Ejecutar desde la carpeta extraida evita usar una copia de Descargas.
cd(rutaSupervisor);
clear supervisorSaturacion
rehash;
rutaActiva = which('supervisorSaturacion');
if ispc
    correcta = strcmpi(rutaActiva,archivoSupervisor);
else
    correcta = strcmp(rutaActiva,archivoSupervisor);
end
assert(correcta,'MATLAB resolvio otra copia del supervisor: %s',rutaActiva);
fprintf('Supervisor utilizado: %s\n',rutaActiva);

% Seis cortes historicos y una corrida escalonada sin corte.
archivos = {'142148_791432';'173619_829532';'180224_185562'; ...
            '180421_457710';'180650_185124';'180829_585147';'181035_697886'};
inicio = [3105;149429;3416;6363;2262;1959;4071];
muestras = [960;5360;5010;1969;1543;3522;5500];
esperado = [4064;154788;8425;8331;3804;5480;NaN];
codigoEsperado = [ones(6,1);0];
codigo = zeros(7,1); corte = NaN(7,1); progreso = NaN(7,1);
for j = 1:7
    clear supervisorSaturacion
    nombre = ['esp32_20261201_' archivos{j} '_datos.csv'];
    D = readtable(fullfile(carpeta,'registros',nombre));
    ix = find(D.mode==12 & D.number>=inicio(j) & isfinite(D.reference_final));
    assert(numel(ix)>=muestras(j),'Corrida incompleta: %s',nombre);
    D = D(ix(1:muestras(j)),:);
    assert(D.number(1)==inicio(j) && all(diff(D.number)==1),'Corrida no continua.');
    for k=1:height(D)
        [c,diag] = supervisorSaturacion(D.esp32_elapsed_us(k)/1e6, ...
            D.angle(k),D.speed(k),D.reference_final(k),D.ramp(k), ...
            D.mode(k),uint16(D.safety(k)),60,k==1,false);
        if c~=0
            codigo(j)=double(c); corte(j)=D.number(k); progreso(j)=diag(2);
            break
        end
    end
end
clear supervisorSaturacion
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

function limpiarTemporal(carpetaOriginal,carpeta)
% Salir de la carpeta temporal antes de eliminarla. No modifica el path.
clear supervisorSaturacion
cd(carpetaOriginal);
if isfolder(carpeta)
    rmdir(carpeta,'s');
end
end

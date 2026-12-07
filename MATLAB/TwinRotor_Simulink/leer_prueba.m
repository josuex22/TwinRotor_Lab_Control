function [r,q,info] = leer_prueba(id,carpeta,q)
% Recupera una sola corrida completa y su historia, sin interpolar huecos.
automatica=nargin<2 || isempty(carpeta);
if automatica, carpeta=fullfile(getenv('USERPROFILE'),'Downloads'); end
if nargin<3, q=parametros_twin_rotor(); end
archivos=["esp32_20261201_142531_463883_datos.csv","esp32_20261201_155545_055997_datos.csv"];
destinos=[-10 10;10 -10];
ruta=fullfile(carpeta,archivos(id));
if isfile(ruta) || ~automatica
    D=readtable(ruta,'VariableNamingRule','preserve'); filasCSV=height(D);
else
    copia=load(fullfile(fileparts(mfilename('fullpath')),'datos',sprintf('corrida_%d.mat',id)));
    assert(copia.fuente==archivos(id)); D=copia.D; filasCSV=copia.filasCSV;
end
columnas=["number","time_us","mode","angle","speed","reference_final","pwm1","pwm2","ramp","integral","cf","error","output","saturated","ic","antiwindup","margin_neg_us","margin_pos_us"];
assert(all(ismember(columnas,string(D.Properties.VariableNames))),'Faltan columnas.');
filas=find(D.mode==12);
corte=diff(filas)~=1 | diff(D.number(filas))~=1 | abs(diff(D.time_us(filas))/1e6-q.Ts)>0.25*q.Ts;
bordes=[1;find(corte)+1;numel(filas)+1]; candidatos={};
for j=1:numel(bordes)-1
    ix=filas(bordes(j):bordes(j+1)-1);
    ref=D.reference_final(ix);
    if isequal(ref([true;diff(ref)~=0])',[0 destinos(id,:)])
        candidatos{end+1}=ix; %#ok<AGROW>
    end
end
assert(numel(candidatos)==1,'La secuencia no identifica una sola corrida continua.');
C=D(candidatos{1},:); k=find(diff(C.reference_final)~=0,1)+1;
n=round(q.L/q.Ts); N=round(5/q.Ts);
assert(k>max(N,n),'Equilibrio inicial o historial de PWM insuficiente.');
assert(all(isfinite(C{:,cellstr(columnas)}),'all'),'Hay muestras no finitas en la corrida.');
u=(C.pwm1-C.pwm2+47)/2;
r=C(k:end,:); r.t=(0:height(r)-1)'*q.Ts; r.u=u(k:end);
q.theta0=r.angle(1); q.w0=r.speed(1); q.u0=mean(u(k-N:k-1)); q.z0=q.u0-q.d;
q.i0=C.integral(k-1); q.s0=sign(C.error(k-1))*double(C.cf(k-1)~=0); q.ref0=C.ramp(k-1);
q.secuencia=5; q.refDatos=[r.t r.reference_final]; q.uDatos=[r.t r.u];
if n>0, q.histDatos=[(0:n)'*q.Ts u(k-n:k)]; end
q.medDatos=[r.t r.angle r.speed]; q.tf=r.t(end);
info=table(id,filasCSV,height(C),height(r),C.number(1),C.number(end),k-1, ...
    min(diff(C.time_us)),median(diff(C.time_us)),max(diff(C.time_us)), ...
    q.theta0,q.w0,q.u0,q.z0,min(C.margin_neg_us),min(C.margin_pos_us),...
    max(abs(C.pwm1+C.pwm2-q.base1-q.base2)),...
    'VariableNames',{'prueba','filasCSV','muestrasModo12','muestrasEvaluadas','numeroInicio','numeroFin','muestrasPrevias','dtMin_us','dtMediana_us','dtMax_us','theta0_deg','omega0_dps','u0_us','z0_us','margenNeg_us','margenPos_us','desvioSumaPWM_us'});
end

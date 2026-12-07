function archivo = crear_modelo(destino)
% Genera un modelo nuevo. Nunca reemplaza un SLX existente.
if nargin<1, destino=fileparts(mfilename('fullpath')); end
if ~isfolder(destino), mkdir(destino); end
m='TwinRotor_NoLineal'; archivo=fullfile(destino,[m '.slx']);
assert(~isfile(archivo) && ~bdIsLoaded(m),'El modelo ya existe o está cargado. Use otra carpeta y cierre la copia cargada.');
q=parametros_twin_rotor();
load_system('simulink'); new_system(m);
mw=get_param(m,'ModelWorkspace'); assignin(mw,'q',q);
set_param(m,'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep','q.Ts',...
    'StopTime','q.tf','ReturnWorkspaceOutputs','on','SignalLogging','off','SaveOutput','off');
% Los bloques principales forman dos filas; los rótulos llevan señales auxiliares.
ref=sub(m,'Referencia',[40 65 160 115],{}, {'refFinal'});
src(ref,'Personalizada','q.refDatos',30,95); blk(ref,'Sources/Digital Clock','Tiempo',[30 35 100 60],'SampleTime','q.Ts');
equ(ref,'Secuencia',{ 'function y=f(t,r,p)','a=10*double(t>=p(2)); b=20*double(t>=p(3));',...
    'switch p(1)','case 1, y=-a+b;','case 2, y=a-b;','case 3, y=a;','case 4, y=-a;',...
    'otherwise, y=r;','end','y=max(-30,min(30,y));','end'},...
    {'Tiempo','Personalizada'},'[q.secuencia q.t1 q.t2]',{'refFinal'});
rampa=sub(m,'Rampa de referencia',[205 65 335 115],{'Objetivo'},{'refRampa'});
mem(rampa,'Memoria','q.ref0');
equ(rampa,'Limitar pendiente',{'function y=f(r,ant,p)','y=ant+min(p,max(-p,r-ant));','end'},...
    {'Objetivo','Memoria'},'q.rampa*q.Ts',{'refRampa','Memoria'});
blk(m,'Math Operations/Sum','Error',[380 72 410 103],'Inputs','+-');
pid=sub(m,'PID digital',[470 35 615 165],{'Error','Rampa','Final','Velocidad','Velocidad filtrada'},{'uPID','Componentes'});
% El orden de las operaciones coincide con pasoControlR2.
c=sub(pid,'Compensaciones',[175 185 330 275],{'Error','Rampa','Velocidad'},{'FF','CF'});
mem(c,'Signo anterior','q.s0');
equ(c,'Posicion y friccion',{'function [ff,cf,s]=f(e,r,w,s,p)',...
    'ff=p(1)*r;', 'if p(2)>0',' if abs(e)>p(3), s=sign(e); elseif abs(e)<p(4), s=0; end',...
    ' if s~=0 && ((e>0)~=(s>0)), s=0; end',...
    ' if p(5)>0 && (~p(6) || w*e>0) && abs(w)>p(5), s=0; end',...
    'else, s=0; end','cf=p(2)*s;','end'},...
    {'Error','Rampa','Velocidad','Signo anterior'},'[q.cff q.ffc q.fcOn q.fcOff q.fcVel q.cfd]',{'FF','CF','Signo anterior'});
wire(pid,'Error','Compensaciones/1'); wire(pid,'Rampa','Compensaciones/2');wire(pid,'Velocidad','Compensaciones/3');
mem(pid,'Integral previa','q.i0');
equ(pid,'Integracion y suma',{'function [u,diag,I]=f(e,r,rf,w,wf,ff,cf,ant,p)',...
    'P=p(1)*e; D=-p(3)*wf; dI=p(2)*e*p(4);','prev=P+ant+D+ff+cf;',...
    'aw=(prev>p(5) && dI>0) || (prev<p(6) && dI<0);',...
    'ic=p(7)>0 && w*e>0 && abs(w)>p(7); cr=(p(8)~=0 && r~=rf);',...
    'I=ant; if ~(aw || ic || cr), I=min(p(5),max(p(6),ant+dI)); end',...
    'u=P+I+D+ff+cf; diag=[P;I;D;ff;cf;double(ic);double(aw);double(cr)];','end'},...
    {'Error','Rampa','Final','Velocidad','Velocidad filtrada','Compensaciones/1','Compensaciones/2','Integral previa'},...
    '[q.Kp q.Ki q.Kd q.Ts min([q.uMax,q.max1-q.base1,q.base2-q.min2]) max([-q.uMax,q.min1-q.base1,q.base2-q.max2]) q.vci q.cr]',...
    {'uPID','Componentes','Integral previa'});
fil=sub(m,'Filtro derivativo',[235 200 360 245],{'Velocidad'},{'Velocidad D'});
mem(fil,'Salida previa','q.w0');
equ(fil,'Pasa bajas ZOH',{'function [y,h]=f(w,ant,p)','a=exp(-p(2)/p(3)); h=a*ant+(1-a)*w;',...
    'if p(1), y=h; else, y=w; end','end'},{'Velocidad','Salida previa'},'[q.filtro q.Ts q.tau]',{'Velocidad D','Salida previa'});
lead=sub(m,'Compensador de adelanto',[670 60 825 115],{'Entrada'},{'Salida'});
mem(lead,'Entrada previa','q.u0'); mem(lead,'Salida previa','q.u0');
equ(lead,'Adelanto Tustin',{'function y=f(u,x1,y1,p)',...
    'c=2*p(3)/p(2); a=p(4)*c;','if p(1), y=((1+c)*u+(1-c)*x1-(1-a)*y1)/(1+a); else, y=u; end','end'},...
    {'Entrada','Entrada previa','Salida previa'},'[q.adelanto q.Ts q.T q.alpha]',{'Salida','Salida previa'});
wire(lead,'Entrada','Entrada previa');
act=sub(m,'Actuadores y PWM',[875 50 1020 130],{'Orden'},{'uEfectiva','uSaturada','PWM1','PWM2'});
equ(act,'Limites y redondeo',{'function [u,s,m1,m2]=f(x,p)',...
    'lo=max([-p(7),p(3)-p(1),p(2)-p(6)]); hi=min([p(7),p(5)-p(1),p(2)-p(4)]);',...
    's=max(lo,min(hi,x));','m1=max(p(3),min(p(5),round(p(1)+s)));',...
    'm2=max(p(4),min(p(6),round(p(2)-s))); u=(m1-m2+p(2)-p(1))/2;','end'},...
    {'Orden'},'[q.base1 q.base2 q.min1 q.min2 q.max1 q.max2 q.uMax]',{'uEfectiva','uSaturada','PWM1','PWM2'});
sel=sub(m,'Seleccion de entrada',[55 365 205 415],{'Controlador'},{'uPlanta'});
src(sel,'PWM experimental','q.uDatos',20,110);
equ(sel,'Modo',{'function y=f(u,csv,modo)','if modo==1, y=csv; else, y=u; end','end'},...
    {'Controlador','PWM experimental'},'q.modo',{'uPlanta'});
ret=sub(m,'Retardo de entrada',[255 365 400 415],{'Entrada'},{'Diferida'});
blk(ret,'Discrete/Delay','Retardo discreto',[150 30 235 65],'DelayLength','round(q.L/q.Ts)','InitialCondition','q.u0');
wire(ret,'Entrada','Retardo discreto'); src(ret,'Historia previa','q.histDatos',25,120);
blk(ret,'Sources/Digital Clock','Reloj',[25 175 90 200],'SampleTime','q.Ts');
equ(ret,'Precarga causal',{'function y=f(u,h,t,L)','if t<L-1e-10, y=h; else, y=u; end','end'},...
    {'Retardo discreto','Historia previa','Reloj'},'round(q.L/q.Ts)*q.Ts',{'Diferida'});
pert=sub(m,'Perturbacion externa',[235 465 400 510],{},{'Aceleracion externa'});
src(pert,'Perfil temporal','q.pertDatos',25,50);
blk(pert,'Math Operations/Gain','Habilitar',[200 40 280 70],'Gain','q.perturbar');
wire(pert,'Perfil temporal','Habilitar');wire(pert,'Habilitar','Aceleracion externa');
pl=sub(m,'Planta no lineal Twin Rotor',[470 350 660 470],{'uDiferida','Perturbacion'},{'Posicion','Velocidad','Aceleracion','Histeresis','Friccion'});
mem(pl,'Angulo actual','q.theta0');mem(pl,'Velocidad actual','q.w0');mem(pl,'Dahl actual','q.z0');
equ(pl,'Paso discreto',{'function [tn,wn,zn,acc,fr]=f(u,dist,th,w,z,p)',...
    'fr=p(3)*tanh(w/p(4)); acc=p(1)*(u-p(7)-z)-p(2)*w-fr+dist;',...
    'wn=w+p(8)*acc; tn=th+p(8)*(w+wn)/2; dx=tn-th;',...
    'zn=z+(p(5)*dx-abs(dx)*z)/p(6);','end'},...
    {'uDiferida','Perturbacion','Angulo actual','Velocidad actual','Dahl actual'},...
    '[q.K q.a q.F q.vf q.H q.R q.d q.Ts]',{'Angulo actual','Velocidad actual','Dahl actual','Aceleracion','Friccion'});
wire(pl,'Angulo actual','Posicion');wire(pl,'Velocidad actual','Velocidad');wire(pl,'Dahl actual','Histeresis');
med=sub(m,'Mediciones',[735 345 860 425],{'Angulo','Velocidad'},{'Theta medida','Omega medida'});
src(med,'Registro para auditoria','q.medDatos',25,140);src(med,'Ruido angular','q.ruidoDatos',25,210);
equ(med,'Sensor',{'function [th,w]=f(th,w,reg,ruido,real)',...
    'if real~=0, th=reg(1); w=reg(2); else, th=th+ruido(1); w=w+ruido(2); end','end'},...
    {'Angulo','Velocidad','Registro para auditoria','Ruido angular'},'q.medidaReal',{'Theta medida','Omega medida'});
wire(m,'Referencia','Rampa de referencia');wire(m,'Rampa de referencia','Error/1');
wire(m,'Error','PID digital/1');wire(m,'PID digital','Compensador de adelanto');wire(m,'Compensador de adelanto','Actuadores y PWM');
wire(m,'Seleccion de entrada','Retardo de entrada');wire(m,'Retardo de entrada','Planta no lineal Twin Rotor/1');
wire(m,'Perturbacion externa','Planta no lineal Twin Rotor/2');
wire(m,'Planta no lineal Twin Rotor/1','Mediciones/1');wire(m,'Planta no lineal Twin Rotor/2','Mediciones/2');
% Las etiquetas locales evitan cruzar el diagrama con líneas de diagnóstico.
origen={'Referencia','Rampa de referencia','Error','PID digital/1','PID digital/2','Compensador de adelanto','Actuadores y PWM/1','Actuadores y PWM/2','Actuadores y PWM/3','Actuadores y PWM/4','Seleccion de entrada','Retardo de entrada','Perturbacion externa','Planta no lineal Twin Rotor/1','Planta no lineal Twin Rotor/2','Planta no lineal Twin Rotor/3','Planta no lineal Twin Rotor/4','Planta no lineal Twin Rotor/5','Mediciones/1','Mediciones/2'};
tags={'ref_final','ref_rampa','error','u_pid','terminos','u_antes','u_ef','u_sat','pwm1','pwm2','u_planta','u_ret','pert','theta','omega','acc','z','fric','theta_m','omega_m'};
for j=1:numel(tags)
    port=strsplit(origen{j},'/'); parent=[m '/' port{1}]; pp=get_param(parent,'Position');
    x=pp(3)+18; y=pp(4)+30;
    if numel(port)>1, y=y+24*(str2double(port{2})-1); end
    tag=['Tomar ' tags{j}]; blk(m,'Signal Routing/Goto',tag,[x y x+83 y+16],'GotoTag',tags{j},'ShowName','off'); wire(m,origen{j},tag);
end
recv(m,'theta_m','Error/2',330,160);recv(m,'ref_rampa','PID digital/2',360,185);
recv(m,'ref_final','PID digital/3',360,215);recv(m,'omega_m','PID digital/4',360,245);
recv(m,'omega_m','Filtro derivativo',75,220);wire(m,'Filtro derivativo','PID digital/5');
recv(m,'u_ef','Seleccion de entrada',38,300);
vis=sub(m,'Visualizacion y registro',[915 350 1090 425],{},{});
for j=1:numel(tags)
    nm=tags{j}; yy=j*48;
    blk(vis,'Signal Routing/From',['Ver ' nm],[35 yy 135 yy+21],'GotoTag',nm,'ShowName','off');
    blk(vis,'Sinks/To Workspace',['Guardar ' nm],[305 yy 420 yy+23],...
        'VariableName',['tr_' nm],'SaveFormat','Timeseries','MaxDataPoints','inf');
    wire(vis,['Ver ' nm],['Guardar ' nm]);
end
% Goto convencionales con alcance global para el subsistema de visualización.
for j=1:numel(tags), set_param([m '/Tomar ' tags{j}],'TagVisibility','global'); end
grupos={{'ref_final','ref_rampa','theta'},{'omega','error'},{'terminos'},{'u_antes','u_sat','u_ef'},{'pwm1','pwm2'},{'z','fric','pert','acc'}};
titulos={'Referencia y posicion','Velocidad y error','P I D FF CF IC AW CR','Control y saturacion','Pulsos motores','Estados y perturbacion'};
for j=1:numel(grupos)
    g=grupos{j}; y=40+140*(j-1);
    for k=1:numel(g)
        yy=y+24*(k-1); nm=['Vista ' num2str(j) '_' g{k}];
        blk(vis,'Signal Routing/From',nm,[495 yy 580 yy+16],'GotoTag',g{k},'ShowName','off');
    end
    blk(vis,'Sinks/Scope',titulos{j},[690 y 760 y+60],'NumInputPorts',num2str(numel(g)));
    for k=1:numel(g), wire(vis,['Vista ' num2str(j) '_' g{k}],[titulos{j} '/' num2str(k)]); end
end
sistemas={ref,rampa,c,pid,fil,lead,act,sel,ret,pert,pl,med};
for k=1:numel(sistemas), Simulink.BlockDiagram.arrangeSystem(sistemas{k}); end
Simulink.BlockDiagram.arrangeSystem(m);
presentar_modelo(m);
set_param(m,'ZoomFactor','FitSystem'); save_system(m,archivo);
end

function s=sub(parent,n,pos,ins,outs)
s=[parent '/' n]; add_block('built-in/Subsystem',s,'Position',pos);
for k=1:numel(ins), y=35+55*k; blk(s,'Ports & Subsystems/In1',ins{k},[20 y 50 y+14],'Port',num2str(k)); end
for k=1:numel(outs), y=35+55*k; blk(s,'Ports & Subsystems/Out1',outs{k},[660 y 690 y+14],'Port',num2str(k)); end
end
function blk(s,lib,n,pos,varargin)
add_block(['simulink/' lib],[s '/' n],'Position',pos,varargin{:});
end
function src(s,n,v,x,y)
blk(s,'Sources/From Workspace',n,[x y x+100 y+30],'VariableName',v,'SampleTime','q.Ts','Interpolate','off','OutputAfterFinalValue','Holding final value');
end
function mem(s,n,v)
k=numel(find_system(s,'SearchDepth',1,'BlockType','UnitDelay'));
blk(s,'Discrete/Unit Delay',n,[270 360+k*60 335 390+k*60],'InitialCondition',v,'SampleTime','q.Ts');
end
function equ(s,n,code,ins,params,outs)
path=[s '/' n]; add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',[390 55 545 180]);
chart=find(sfroot,'-isa','Stateflow.EMChart','Path',path); chart.Script=strjoin(code,newline);
blk(s,'Sources/Constant',['Parametros ' n],[180 335 305 365],'Value',params);
ins=[ins {['Parametros ' n]}];
for k=1:numel(ins), wire(s,ins{k},[n '/' num2str(k)]); end
j=0;
for k=1:numel(outs)
    % Dos destinos con una sola salida son ramificaciones.
    if numel(outs)==2 && (strcmp(n,'Limitar pendiente') || strcmp(n,'Adelanto Tustin')), j=1; else, j=j+1; end
    wire(s,[n '/' num2str(j)],outs{k});
end
end
function recv(m,tag,dst,x,y)
n=['Leer ' strrep(dst,'/',' ')]; blk(m,'Signal Routing/From',n,[x y x+70 y+18],'GotoTag',tag,'ShowName','off'); wire(m,n,dst);
end
function wire(s,src,dst)
if ~contains(src,'/'),src=[src '/1'];end
if ~contains(dst,'/'),dst=[dst '/1'];end
add_line(s,src,dst,'autorouting','on');
end

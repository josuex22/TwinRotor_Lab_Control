function Comparar_modelo_asimetrico
% Comparacion por reproduccion de PWM, sin PID simulado ni ajuste de estados.
% Los modelos 2, 3 y 4 se ajustaron con las tres corridas: no es validacion independiente.
% K(omega) usa una transicion suave de 0.5 grados/s (fijada, no ajustada).
Ts = 0.01;
carpeta = fullfile(getenv('USERPROFILE'),'Downloads');
archivos = {'esp32_20261201_142531_463883_datos.csv', ...
    'esp32_20261201_155545_055997_datos.csv', ...
    'esp32_20261201_173619_829532_datos.csv'};
refs = [0 -10 10; 0 10 -10; 0 -30 30];
% Columnas: K_positivo, a, F, vf, H, R, d, L, c3, K_negativo
p = [2.01853641 0.727560471 12.1229726 0.737939347 13.0080014 16.0207262 -2.32191778 0.30 0 2.01853641;
     1.50401303 0.22434495 6.77143590 0.30402366 14.77718577 13.92314846 -2.40219899 0.15 0 1.50401303;
     1.91885385 0.48822709 11.02657827 0.19469889 9.27959735 11.69308149 -2.11935055 0.15 0.14767444 1.91885385;
     1.82480348796 0.622303957324 11.4516026614 0.0719370372986 7.76766448883 9.5251509226 -3.03132974415 0.15 0.170001939409 2.278077363];
nombres = {'Actual','Reidentificado','Con rigidez cubica','Asimetrico'};
resultado = zeros(12,5);
for i=1:3
    D=readtable(fullfile(carpeta,archivos{i}));
    filas=find(D.mode==12);
    cortes=[1;find(diff(filas)~=1 | diff(D.number(filas))~=1 | ...
        abs(diff(D.time_us(filas))-1e6*Ts)>2500)+1;numel(filas)+1];
    candidatos={};
    for j=1:numel(cortes)-1
        ix=filas(cortes(j):cortes(j+1)-1);
        ref=D.reference_final(ix);
        if isequal(ref([true;diff(ref)~=0])',refs(i,:))
            candidatos{end+1}=ix; %#ok<AGROW>
        end
    end
    assert(numel(candidatos)==1,'No se encontro una sola corrida continua con la secuencia esperada.');
    C=D(candidatos{1},:);
    u=(C.pwm1-C.pwm2+47)/2;
    k=find(diff(C.reference_final)~=0,1)+1;
    N=round(5/Ts);
    assert(k>N && k>round(max(p(:,8))/Ts),'Historial insuficiente.');
    assert(all(isfinite([C.angle;C.speed;u;C.reference_final])),'Datos no finitos.');
    u0=mean(u(k-N:k-1));
    idx=(k:height(C))';
    t=(0:numel(idx)-1)'*Ts;
    realY=[C.angle(idx),C.speed(idx)];
    Y=zeros(numel(idx),2,4);
    for j=1:4
        lag=round(p(j,8)/Ts);
        Y(:,:,j)=reproducir(p(j,:),u(idx-lag),realY(1,:),u0,Ts);
        err=realY-Y(:,:,j);
        resultado((i-1)*4+j,:)=[i,j,sqrt(mean(err(:,1).^2)),sqrt(mean(err(:,2).^2)),Y(end,1,j)];
    end
    figure('Name',sprintf('Prueba %d - comparacion de modelos',i));
    tiledlayout(2,1);
    nexttile;
    plot(t,realY(:,1),'Color',[0.5 0.5 0.5],'LineWidth',1.7); hold on;
    plot(t,Y(:,1,1),'r--',t,Y(:,1,2),'b--',t,Y(:,1,3),'g',t,Y(:,1,4),'m','LineWidth',1.3);
    grid on; ylabel('Angulo [grados]');
    title(sprintf('Prueba %d: 0 -> %g -> %g grados',i,refs(i,2),refs(i,3)));
    legend('Real',nombres{:},'Location','best');
    nexttile;
    plot(t,realY(:,2),'Color',[0.5 0.5 0.5],'LineWidth',1.3); hold on;
    plot(t,Y(:,2,1),'r--',t,Y(:,2,2),'b--',t,Y(:,2,3),'g',t,Y(:,2,4),'m','LineWidth',1.1);
    grid on; ylabel('Velocidad [grados/s]'); xlabel('Tiempo [s]');
end
T=array2table(resultado,'VariableNames',{'Prueba','Modelo','RMSE_deg','RMSE_deg_s','Angulo_final_deg'});
T.Nombre=reshape(string(nombres(T.Modelo)),[],1);
disp(T);
end

function Y=reproducir(p,ud,x0,u0,Ts)
Kpos=p(1); Kneg=p(10); a=p(2); F=p(3); vf=p(4); H=p(5); R=p(6); d=p(7); c3=p(9);
th=x0(1); w=x0(2);
% Equilibrio aproximado con el nuevo termino angular incluido.
z=u0-d-c3*th^3/900;
Y=zeros(numel(ud),2);
for k=1:numel(ud)
    Y(k,:)=[th,w];
    K=(Kpos+Kneg)/2+(Kpos-Kneg)/2*tanh(w/0.5);
    acc=K*(ud(k)-d-z-c3*th^3/900)-a*w-F*tanh(w/vf);
    wn=w+Ts*acc;
    delta=Ts*(w+wn)/2;
    z=z+(H*delta-abs(delta)*z)/R;
    th=th+delta; w=wn;
end
end

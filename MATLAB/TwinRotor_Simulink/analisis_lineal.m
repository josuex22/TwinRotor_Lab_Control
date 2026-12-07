function [tabla,carpeta]=analisis_lineal()
assert(~isempty(ver('control')) && license('test','Control_Toolbox'),'Se requiere Control System Toolbox para este análisis.');
[carpeta,fig]=salidas_ensayo('lineal'); q=parametros_twin_rotor();
G={tf(1.282,[1 0.670 0],'InputDelay',0.09),tf(1.074,[1 3.783 0.464],'InputDelay',0.24)};
nom={'Modelo B','Modelo L'}; C=pid(q.Kp,q.Ki,q.Kd);
tabla=table();
for k=1:2
    % Usar el lazo reducido C*G. La realización algebraica es propia.
    lazo=minreal(tf(C)*G{k},1e-9); [gm,pm,wcg,wcp]=margin(lazo);
    tabla=[tabla;table(string(nom{k}),gm,20*log10(gm),pm,wcg,wcp,...
      'VariableNames',{'modelo','MG_factor','MG_dB','MF_deg','frecuenciaMG_rad_s','frecuenciaMF_rad_s'})]; %#ok<AGROW>
    f=figure('Visible','off','Position',[100 80 850 660],'Color','w');margin(lazo);grid on;
    title([nom{k} ' · márgenes del lazo PID ideal continuo']);guardar_figura(f,fig,sprintf('margenes_%d',k));
    f=figure('Visible','off','Position',[100 80 850 660],'Color','w');rlocus(pade(lazo,3));grid on;
    title([nom{k} ' · lugar de raíces con Padé de orden 3']);guardar_figura(f,fig,sprintf('lugar_%d',k));
end
f=figure('Visible','off','Position',[100 80 880 650],'Color','w');bode(G{:});grid on;legend(nom);
guardar_figura(f,fig,'bode_plantas');
f=figure('Visible','off','Position',[100 80 880 650],'Color','w');step(G{1},G{2},15);grid on;legend(nom);
title('Plantas lineales · escalón de 1 µs');guardar_figura(f,fig,'escalon_plantas');
% En reposo, cada dirección tiene una derivada lateral del término |omega|z.
% Para z0=0 coinciden. u*=d+z*, con theta* arbitraria y omega*=0.
J=cell(3,2); niveles=q.H*[-0.5 0 0.5]; sentidos=[-1 1];
for j=1:3
    for h=1:2
        A=[0 1 0;0 -q.a-q.F/q.vf -q.K;0 (q.H-sentidos(h)*niveles(j))/q.R 0];
        J{j,h}=ss(A,[0;q.K;0],[1 0 0;0 1 0],[0;0],'InputDelay',q.L);
    end
end
polos=cellfun(@pole,G,'UniformOutput',false); ceros=cellfun(@zero,G,'UniformOutput',false);
save(fullfile(carpeta,'modelos_y_tangentes.mat'),'G','nom','C','J','niveles','sentidos','polos','ceros','tabla');
writetable(tabla,fullfile(carpeta,'margenes.csv')); disp(tabla)
end

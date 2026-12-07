function [R,carpeta]=verificar_opciones()
% Pruebas funcionales de las rutas opcionales con señales sintéticas.
[carpeta,~]=salidas_ensayo('opciones'); R=table();
for k=1:5
    q=parametros_twin_rotor(); q.tf=4; q.t1=0.5; q.t2=2.5; q.secuencia=k;
    q.refDatos=[0 0;0.5 4;2.5 -2];
    esperados=[-10 10;10 -10;10 10;-10 -10;4 -2];
    s=simular_twin(q); ix=round([1 3]/q.Ts)+1;
    assert(isequal(s.ref_final(ix(:)),esperados(k,:)'));
    assert(max(abs(diff(s.ref_rampa)))<=q.rampa*q.Ts+1e-9);
    assert(max(abs(s.pert))==0 && max(abs(s.u_pid-s.u_antes))<1e-10);
    R=[R;table("Referencia "+string(k),max(abs(s.theta)),max(abs(s.u_ef)),...
        'VariableNames',{'caso','picoTheta_deg','picoU_us'})]; %#ok<AGROW>
end
q.perturbar=1; q.pertDatos=[0 0;0.5 5;0.55 0;1 -4;1.25 0;3 1];
q.filtro=1; q.adelanto=1; q.ruidoDatos=[0 0 0;0.4 0.03 -0.12;1 0 0];
q.L=0.17; q.max2=1146; s=simular_twin(q);
assert(all(isfinite(s.theta)) && all(isfinite(s.u_ef)));
assert(all(ismember([-4 0 1 5],s.pert)));
assert(max(abs(s.u_pid-s.u_antes))>1e-3 && min(s.u_sat)>=-8);
assert(max(abs(s.terminos(:,3)+q.Kd*s.omega_m))>1e-3);
assert(max(abs(s.theta_m-s.theta))>0.02);
n=round(q.L/q.Ts);assert(max(abs(s.u_ret(n+1:end)-s.u_ef(1:end-n)))<1e-9);
R=[R;table("Filtro, adelanto, ruido, pulsos y límite asimétrico",max(abs(s.theta)),max(abs(s.u_ef)),...
    'VariableNames',{'caso','picoTheta_deg','picoU_us'})];
writetable(R,fullfile(carpeta,'opciones.csv'));disp(R);
end

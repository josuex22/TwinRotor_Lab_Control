function Tley = F2A_verificar_ley(TR, TR204)
%F2A_VERIFICAR_LEY Comprueba, muestra a muestra, que la u registrada es la ley R2 del perfil 204.
%   El código fuente de los firmware 2.0.5-U y 2.0.6 NO está en el proyecto. Para verificar
%   que el controlador no cambió, se reconstruye u con la ley documentada
%   (DISENO_PID_R2\firmware\P03B_2_0_4\include\control_r2.h):
%     e = refInst - θ;  u = sat( 1,45·e + I - 1,00·Gx + 0,15·refInst + 3·cf·sign(e), u_lo, u_hi )
%   usando I (integral registrada), cf (bit de CF activa) y los límites de la trama.
%   Se omite la primera muestra de cada CONTROL (artefacto conocido del registro).
%   Nota: sign(e) aproxima el signo de la CF dentro de su histéresis (0,1–0,3°).
R = F2A_rutas();
todos = [TR, TR204];
rows = {};
for k = 1:numel(todos)
    r = todos(k); d = r.datos;
    e = d.ramp - d.angle;
    ur = 1.45*e + d.integral - 1.00*d.speed + 0.15*d.ramp + 3*d.cf.*sign(e);
    ur = min(max(ur, r.ulo), r.uhi);
    dd = abs(ur(2:end) - d.output(2:end));
    rows(end+1,:) = {r.corrida, numel(dd), median(dd), prctile(dd, 99), max(dd), 100*mean(dd <= 0.1)}; %#ok<AGROW>
end
Tley = cell2table(rows, 'VariableNames', {'corrida','muestras','mediana_abs_dif_us','p99_abs_dif_us','max_abs_dif_us','pct_muestras_dif_hasta_0p1us'});
writetable(Tley, fullfile(R.res, 'F2A_verificacion_ley_control.csv'));
end

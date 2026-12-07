% Importacion del ensayo T7 previamente depurado
% No vuelve a filtrar el angulo: usa el filtro complementario original.
load('T7_para_MATLAB.mat');
datos = iddata(theta_deg, u_us, Ts);
datos.InputName = {'u_diferencial'};
datos.InputUnit = {'us'};
datos.OutputName = {'angulo'};
datos.OutputUnit = {'deg'};
% La primera mitad (t<65s) se reserva para identificar y el resto validar.
Nid = find(t_s < 65, 1, 'last');
datos_id = datos(1:Nid);
datos_val = datos(Nid+1:end);
figure; plot(datos); grid on;
% Con el modelo identificado en datos_id, usar compare(datos_val, modelo).

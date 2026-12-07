%% Twin Rotor: validacion del modelo B con la corrida del 01/12/2026
% Requiere Control System Toolbox. No modifica los archivos originales.
archivo = fullfile(getenv('USERPROFILE'), 'Downloads', ...
    'esp32_20261201_142531_463883_datos.csv');
D = readtable(archivo);

% Extraer la corrida CONTROL (modo 12), sin unir corridas distintas.
activo = D.mode == 12;
inicios = find(diff([false; activo]) == 1);
finales = find(diff([activo; false]) == -1);
assert(numel(inicios)==1 && numel(finales)==1, ...
    'Se esperaba una sola corrida CONTROL. Revisar el CSV.');
idx = inicios(1):finales(1);
R = D(idx,:);
Ts = 0.01;
N = height(R);
t = (0:N-1)'*Ts;
assert(all(diff(R.number)==1),'Hay muestras perdidas.');
assert(N==5500,'La duracion no coincide con la corrida esperada.');
theta_real = R.angle;
r_final = R.reference_final;
r = R.ramp;
u_real = (R.pwm1 - R.pwm2 + 47)/2;

%% Modelo experimental B y PID del perfil 204
G = tf(1.282,[1 0.670 0],'InputDelay',0.09);
Kp = 1.45; Ki = 0.70; Kd = 1.00;
C_PID = pid(Kp,Ki,Kd);

% Realizacion fisica equivalente: x = [angulo; velocidad angular].
% Discretizacion ZOH; retardo puro de 9 muestras a 100 Hz.
P = c2d(ss([0 1; 0 -0.670],[0;1.282],eye(2),zeros(2,1)),Ts,'zoh');
Ad = P.A; Bd = P.B;
d = round(G.InputDelay/Ts);
x0 = [R.angle(1); R.speed(1)];
x_ol = x0; x_pid = x0;
I = R.integral(1);
theta_ol = zeros(N,1); theta_pid = zeros(N,1);
u_pid = zeros(N,1);

% Historial anterior al inicio: PWM base, u equivalente = 0.
assert(inicios(1)>d,'Falta historial previo al control.');
prev = D(inicios(1)-d:inicios(1)-1,:);
historia = (prev.pwm1 - prev.pwm2 + 47)/2;
assert(all(historia==0),'Revisar historial de entrada anterior a CONTROL.');

for k = 1:N
    theta_ol(k) = x_ol(1);
    theta_pid(k) = x_pid(1);

    % PID ideal sin complementos R2, derivada sobre la medicion.
    e = r(k) - x_pid(1);
    if k == 1
        u_pid(k) = u_real(1); % primera muestra de CONTROL registrada
    else
        I = I + Ki*Ts*e;
        u_pid(k) = Kp*e + I - Kd*x_pid(2);
    end

    % Aplicar el retardo a ambas entradas.
    if k <= d
        u1 = historia(k); u2 = historia(k);
    else
        u1 = u_real(k-d); u2 = u_pid(k-d);
    end
    x_ol = Ad*x_ol + Bd*u1;
    x_pid = Ad*x_pid + Bd*u2;
end

%% Comparacion con la respuesta real
figure('Name','Modelo B con PID');
stairs(t,r_final,'k:','LineWidth',1.2); hold on;
plot(t,r,'Color',[0.45 0.45 0.45],'LineStyle','--');
plot(t,theta_real,'b','LineWidth',1.5);
plot(t,theta_pid,'r--','LineWidth',1.5);
grid on; xlabel('Tiempo [s]'); ylabel('Angulo [grados]');
legend('Referencia final','Rampa real','Planta real R2', ...
    'Modelo B + PID ideal','Location','best');
title('Respuesta con controlador');

figure('Name','Validacion en lazo abierto');
plot(t,theta_real,'b','LineWidth',1.5); hold on;
plot(t,theta_ol,'r--','LineWidth',1.5);
grid on; xlabel('Tiempo [s]'); ylabel('Angulo [grados]');
legend('Planta real R2','Modelo B con PWM registrado','Location','best');
title('Modelo sin PID simulado: reproduccion de la entrada real');

%% Error de prediccion
fprintf('Muestras: %d | Duracion: %.2f s\n',N,N*Ts);
fprintf('RMSE modelo + PID ideal: %.3f grados\n', ...
    sqrt(mean((theta_real-theta_pid).^2)));
fprintf('RMSE modelo con entrada real: %.3f grados\n', ...
    sqrt(mean((theta_real-theta_ol).^2)));
fprintf('Rango de u del PID ideal: %.2f a %.2f us\n',min(u_pid),max(u_pid));

function q = parametros_twin_rotor()
% Parámetros nominales. El modelo guarda esta estructura en su Model Workspace.
q.Ts = 0.01;
q.K = 2.01853641; q.a = 0.727560471; q.F = 12.1229726;
q.vf = 0.737939347; q.H = 13.0080014; q.R = 16.0207262;
q.d = -2.32191778; q.L = 0.30;
q.Kp = 1.45; q.Ki = 0.70; q.Kd = 1;
q.rampa = 10; q.cff = 0.15; q.ffc = 3;
q.fcOn = 0.3; q.fcOff = 0.1; q.fcVel = 0.3;
q.cfd = 1; q.vci = 2; q.cr = 0;
q.base1 = 1091; q.base2 = 1138; q.min1 = 1071; q.min2 = 1065;
q.max1 = 1150; q.max2 = 1158; q.uMax = 20;
q.filtro = 0; q.tau = 0.04; % Valor de ensayo, filtro en bypass.
q.adelanto = 0; q.T = 0.10; q.alpha = 0.5; % Ensayo, bypass.
q.theta0 = 0; q.w0 = 0; q.u0 = 0; q.z0 = q.u0-q.d;
q.i0 = 0; q.s0 = 0; q.ref0 = 0;
q.modo = 0; % 0 lazo cerrado, 1 PWM experimental.
q.medidaReal = 0; % Solo para la prueba aislada del algoritmo PID.
q.secuencia = 1; % 1 A, 2 B, 3 C, 4 D, 5 personalizada/CSV.
q.t1 = 2; q.t2 = 15; q.tf = 30;
q.refDatos = [0 0; 2 -10; 15 10];
q.uDatos = [0 0; 1 0]; q.histDatos = q.uDatos;
q.medDatos = [0 0 0; 1 0 0];
q.ruidoDatos = q.medDatos; % [tiempo, ruido en grados, ruido en grados/s]
q.perturbar = 0; q.pertDatos = [0 0; 2 10; 2.1 0; 5 -10; 5.1 0];
end

function R = F2A_rutas()
%F2A_RUTAS Rutas del análisis de la Fase 2 (relativas a la raíz del proyecto).
raiz = fileparts(fileparts(fileparts(mfilename('fullpath'))));
R.raiz = raiz;
R.base = fullfile(raiz, 'ANALISIS_FASE2_EXPERIMENTAL');
R.extraidos = fullfile(R.base, 'datos_extraidos');
R.res = fullfile(R.base, 'resultados');
R.fig = fullfile(R.base, 'figuras');
if ~exist(R.res, 'dir'), mkdir(R.res); end
if ~exist(R.fig, 'dir'), mkdir(R.fig); end
% Conjuntos (nombre del .tar.gz original -> etiqueta corta)
R.conjuntos = { ...
    'Pruebas_PID_REF45',           'A_REF45'; ...
    'Ensayo_Sin_Perturbaciones',   'B_SINPERT'; ...
    'Ensayo_con_perturbacion',     'C_PERT'; ...
    'Ensayo_Perturbacion_10_-10',  'D_PERT10'};
end

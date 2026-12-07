function [res,fig]=salidas_ensayo(nombre)
% Cada ejecución tiene un destino nuevo y conserva todos los resultados previos.
base=fileparts(mfilename('fullpath'));
id=[char(nombre) '_' char(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))];
res=fullfile(base,'resultados',id); fig=fullfile(base,'figuras',id);
assert(~isfolder(res)&&~isfolder(fig)); mkdir(res); mkdir(fig);
end

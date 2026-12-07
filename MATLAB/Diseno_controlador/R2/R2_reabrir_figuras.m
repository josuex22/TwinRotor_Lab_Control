function R2_reabrir_figuras()
%R2_REABRIR_FIGURAS  Reabre desde .fig las figuras R2_* que no estén abiertas (regla 7 de la continuidad).
%   Para las figuras anteriores del proyecto, usar DISENO_PID_ROBUSTO\scripts\DP_reabrir_figuras.m.
dirF = fullfile(fileparts(fileparts(mfilename('fullpath'))), 'figuras');
abiertas = string(get(findall(0, 'Type', 'figure'), 'Name'));
d = dir(fullfile(dirF, 'R2_*.fig')); n = 0;
for k = 1:numel(d)
    [~, nm] = fileparts(d(k).name);
    if ~ismember(string(nm), abiertas), openfig(fullfile(dirF, d(k).name), 'visible'); n = n + 1; end
end
fprintf('Reabiertas %d figuras R2\n', n);
end

function DP_respaldo_figuras(destino)
%DP_RESPALDO_FIGURAS  Guarda todas las figuras abiertas (.fig y .png) en 'destino', con un índice CSV.
%   No cierra ni modifica las figuras. Si dos figuras comparten nombre, añade un sufijo numérico.
if ~isfolder(destino), mkdir(destino); end
h = findall(0, 'Type', 'figure');
nombres = strings(numel(h), 1); archivos = strings(numel(h), 1); ok = false(numel(h), 1);
usados = strings(0, 1);
for i = 1:numel(h)
    nm = string(h(i).Name); if nm == "", nm = "figura_" + h(i).Number; end
    base = regexprep(nm, '[^\w\-]', '_'); f = base; k = 1;
    while ismember(f, usados), k = k + 1; f = base + "_" + k; end
    usados(end + 1) = f; %#ok<AGROW>
    savefig(h(i), fullfile(destino, f + ".fig"));
    exportgraphics(h(i), fullfile(destino, f + ".png"), 'Resolution', 110);
    nombres(i) = nm; archivos(i) = f; ok(i) = isfile(fullfile(destino, f + ".fig")) && isfile(fullfile(destino, f + ".png"));
end
writetable(table(nombres, archivos, ok, 'VariableNames', {'nombre_figura', 'archivo', 'guardada'}), ...
    fullfile(destino, 'indice_figuras.csv'));
fprintf('Figuras guardadas: %d de %d\n', nnz(ok), numel(h));
end

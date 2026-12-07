function guardar_figura(f,carpeta,nombre)
savefig(f,fullfile(carpeta,[nombre '.fig']));
exportgraphics(f,fullfile(carpeta,[nombre '.png']),'Resolution',220);
close(f);
end

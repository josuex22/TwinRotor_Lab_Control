function presentar_modelo(m)
% Colores de los subsistemas para seguir el flujo en la vista general.
grupos={ {'Referencia','Rampa de referencia'},'[0.85 0.93 1.0]'; ...
    {'PID digital','Filtro derivativo','Compensador de adelanto'},'[0.90 0.88 0.99]'; ...
    {'Actuadores y PWM','Seleccion de entrada','Retardo de entrada'},'[1.0 0.92 0.78]'; ...
    {'Planta no lineal Twin Rotor','Perturbacion externa'},'[0.78 0.93 0.84]'; ...
    {'Mediciones','Visualizacion y registro'},'[0.90 0.94 0.95]' };
for i=1:size(grupos,1)
    nombres=grupos{i,1};
    for j=1:numel(nombres)
        b=[m '/' nombres{j}];set_param(b,'BackgroundColor',grupos{i,2},'FontWeight','bold');
    end
end
end

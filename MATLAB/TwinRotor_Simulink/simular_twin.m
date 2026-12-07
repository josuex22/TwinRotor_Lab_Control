function s=simular_twin(q)
m='TwinRotor_NoLineal';
assert(q.tau>0 && q.T>0 && q.alpha>0 && q.alpha<1 && q.L>=0);
assert(abs(q.L/q.Ts-round(q.L/q.Ts))<1e-8,'El retardo debe ser múltiplo de Ts.');
assert(min([q.uMax,q.max1-q.base1,q.base2-q.min2])>0 && max([-q.uMax,q.min1-q.base1,q.base2-q.max2])<0);
load_system(fullfile(fileparts(mfilename('fullpath')),[m '.slx']));
in=Simulink.SimulationInput(m);
in=in.setVariable('q',q,'Workspace',m);
out=sim(in);
names=out.who;
for j=1:numel(names)
    n=char(names{j});
    if startsWith(n,'tr_')
        v=out.get(n); s.t=v.Time(:); s.(n(4:end))=squeeze(v.Data);
        if ~isvector(s.(n(4:end))) && size(s.(n(4:end)),1)~=numel(s.t), s.(n(4:end))=s.(n(4:end))'; end
    end
end
end

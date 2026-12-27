function res = ejecutar_directa()
% Los motores aplican los pares calculados, sin controlador. Se compara Simscape con
% las ecuaciones de la Tarea 3 y se mide cuanto tarda el robot en desviarse.
raiz = fileparts(mfilename('fullpath'));
addpath(raiz);
m = 'robot_directa';
if ~isfile(fullfile(raiz,[m '.slx']))
    construir_directa();
end
load_system(m);
T5 = parametros_tarea5('hombre');
p = parametros_tarea3();
Mm = diag([T5.act.I_act_kgm2].*[T5.act.n].^2);

% Prueba 1: pares constantes y una fuerza del paciente de 25 N hacia arriba
P = T5;
P.F = repmat([0 0 25],numel(T5.t),1);
P.tau_ref = repmat(T5.tau3(1,:),numel(T5.t),1);
res.fuerza = comparar(m,P,p,Mm,0.5);
fprintf('\nPrueba con fuerza externa (0.5 s)\n');
giro = rad2deg(res.fuerza.q(end,1:2)-T5.q0(1:2));
fprintf('  Giro del hombro y del codo: %.1f y %.1f grados\n',giro);
fprintf('  Diferencia con las ecuaciones: %.3f grados\n',res.fuerza.dif_deg);
% La union motor-articulacion retrasa la inercia del rotor menos de 1 ms
assert(res.fuerza.dif_deg < 0.01*max(giro),'Simscape y las ecuaciones no coinciden.');

% Prueba 2: pares calculados para la trayectoria
res.lazo_abierto = comparar(m,T5,p,Mm,7);
r = res.lazo_abierto;
r.error_deg = rad2deg(max(abs(r.q-interp1(T5.t,T5.q,r.t)),[],2));
res.lazo_abierto = r;
fprintf('\nTrayectoria sin controlador\n');
for limite = [0.1 1 5 30]
    k = find(r.error_deg > limite,1);
    fprintf('  El error supera %4.1f grados a los %.2f s\n',limite,r.t(k));
end
assignin('base','T5',T5);
end

function r = comparar(m,T5,p,Mm,tfin)
% Simula en Simscape y resuelve las mismas ecuaciones con el modelo de la Tarea 3.
assignin('base','T5',T5);
sal = sim(m,'StopTime',num2str(tfin),'ReturnWorkspaceOutputs','on');
serie = sal.get('q');
q = squeeze(serie.Data);
if size(q,1) == 3
    q = q.';
end
[tu,k] = unique(serie.Time,'last');
r.t = (0:0.01:tfin).';
r.q = interp1(tu,q(k,:),r.t);
F = [T5.F(1,1); T5.F(1,3); -T5.F(1,2)];  % ejes DH: x, vertical y lateral
f = @(t,x) [x(4:6); aceleracion(x,interp1(T5.t,T5.tau_ref,t).',p,Mm,F)];
[~,x] = ode113(f,r.t,[T5.q0 0 0 0].',odeset('RelTol',1e-9,'AbsTol',1e-10));
r.q_ecuaciones = x(:,1:3);
r.dif_deg = rad2deg(max(abs(r.q-r.q_ecuaciones),[],'all'));
end

function ddq = aceleracion(x,tau,p,Mm,F)
% (M + Mm)*ddq = tau - C*dq - G + efecto de la fuerza externa
q = x(1:3);
dq = x(4:6);
[~,M] = dinamica_inversa(q,dq,zeros(3,1),p);
ddq = (M+Mm)\(tau-newton_euler(q,dq,zeros(3,1),p,p.g,F));
end
%% TAREA 2.4 - JACOBIANO
if ~exist('getFkine', 'var') || ~exist('q_ref', 'var')
    T2_3_cinematica_inversa;
end
clearvars -except getT01 getT02 getFkine getFkineX getFkineZ q_ref; clc; close all;
T2_parametros;

syms q1_sym q2_sym q3_sym H_sym L1_sym L2_sym real
variables = [q1_sym q2_sym q3_sym H_sym L1_sym L2_sym];

%% 1. Jacobiano analítico

% devuelve las matrices en forma de fórmula
T01_sym = getT01(q1_sym, q2_sym, q3_sym, H_sym, L1_sym, L2_sym);
T02_sym = getT02(q1_sym, q2_sym, q3_sym, H_sym, L1_sym, L2_sym);
T03_sym = getFkine(q1_sym, q2_sym, q3_sym, H_sym, L1_sym, L2_sym);
pE = T03_sym(1:3,4); % posición de la empuñadura

X_sym = [pE(1); pE(3); q3_sym]; % variables de la tarea
Ja = simplify(jacobian(X_sym, [q1_sym q2_sym q3_sym]));
disp('Jacobiano analítico ='); disp(Ja);

get_Jacobian = matlabFunction(Ja, 'Vars', variables);

%% 2. Jacobiano geométrico

zb = [0; -1; 0];        % eje de giro de q1 (pedestal)
z1 = T01_sym(1:3,3);    % eje de giro de q2
z2 = T02_sym(1:3,3);    % eje de giro de q3
pb = [0; 0; H_sym];     % origenes de los sistemas
p1 = T01_sym(1:3,4);
p2 = T02_sym(1:3,4);

% producto vectorial: la velocidad lineal de la empuñadura cuando gira cada
% articulación
Jp1 = cross(zb, pE - pb);
Jp2 = cross(z1, pE - p1);
Jp3 = cross(z2, pE - p2);

% arriba la parte lineal y abajo la angular
Jg = simplify([Jp1 Jp2 Jp3;
               zb  z1  z2]);
disp('Jacobiano geométrico ='); disp(Jg);

J_comp = [Jg(1,:); Jg(3,:); z2' * Jg(4:6,:)];
disp('Diferencia con el analítico (debe ser 0) ='); disp(simplify(J_comp - Ja));

%% 3. Determinante

det_J = simplify(det(Ja));
disp('det(J) ='); disp(det_J);

%% 4. Velocidades y aceleraciones articulares

% velocidades articulares simbólicas
syms qd1_sym qd2_sym qd3_sym real
% derivada de J respecto al tiempo por la regla de la cadena
Jd = diff(Ja, q1_sym)*qd1_sym + diff(Ja, q2_sym)*qd2_sym + diff(Ja, q3_sym)*qd3_sym;
get_Jd = matlabFunction(Jd, 'Vars', [q1_sym q2_sym q3_sym qd1_sym qd2_sym qd3_sym H_sym L1_sym L2_sym]);

N = length(t);
% reservan una columna por instante de la trayectoria
qd_ref  = zeros(3, N);
qdd_ref = zeros(3, N);

% para cada instante se calcula el jacobiano, da la velocidad y aceleración
% articular
for i = 1:N
    q = q_ref(:,i);
    J = get_Jacobian(q(1), q(2), q(3), H, L1, L2);
    qd_ref(:,i) = inv(J) * Xd_ref(:,i);
    qd = qd_ref(:,i);
    Jdot = get_Jd(q(1), q(2), q(3), qd(1), qd(2), qd(3), H, L1, L2);
    qdd_ref(:,i) = inv(J) * (Xdd_ref(:,i) - Jdot*qd);
end

%% 5. Comprobación con la derivada numérica

qd_num  = zeros(3, N);
qdd_num = zeros(3, N);
for j = 1:3
    qd_num(j,:)  = gradient(q_ref(j,:), dt);
    qdd_num(j,:) = gradient(qd_ref(j,:), dt);
end

fprintf('Diferencia máx. qd  (Jacobiano - numérica) = %.3e rad/s\n', max(max(abs(qd_num - qd_ref))));
fprintf('Diferencia máx. qdd (Jacobiano - numérica) = %.3e rad/s^2\n', max(max(abs(qdd_num - qdd_ref))));

for j = 1:3
    fprintf('q%d: |qd| máx = %.3f rad/s, |qdd| máx = %.3f rad/s^2\n', j, max(abs(qd_ref(j,:))), max(abs(qdd_ref(j,:))));
end

%% 6. Gráficas

% velocidades con la derivada numérica en líneas discontínuas
figure;
hold on; grid on;
plot(t, qd_ref(1,:), 'LineWidth', 2);
plot(t, qd_ref(2,:), 'LineWidth', 2);
plot(t, qd_ref(3,:), 'LineWidth', 2);
plot(t, qd_num(1,:), 'k--');
plot(t, qd_num(2,:), 'k--');
plot(t, qd_num(3,:), 'k--');
xlabel('Tiempo (s)'); ylabel('Velocidad (rad/s)');
legend('qd1', 'qd2', 'qd3');
title('Velocidades articulares (continua) y derivada numérica (discontinua)');
guardar_fig('t2_velocidades');

% aceleraciones
figure;
hold on; grid on;
plot(t, qdd_ref(1,:), 'LineWidth', 2);
plot(t, qdd_ref(2,:), 'LineWidth', 2);
plot(t, qdd_ref(3,:), 'LineWidth', 2);
xlabel('Tiempo (s)'); ylabel('Aceleración (rad/s^2)');
legend('qdd1', 'qdd2', 'qdd3');
title('Aceleraciones articulares');
guardar_fig('t2_aceleraciones');

%% 7. Guardar la trayectoria articular

% se exporta una tabla donde se pone una fila por instante y 10 columnas
tabla = [t' q_ref' qd_ref' qdd_ref'];
fid = fopen('resultados/trayectoria_articular_hombre.csv', 'w');
fprintf(fid, 'tiempo_s,q1_rad,q2_rad,q3_rad,qd1_rad_s,qd2_rad_s,qd3_rad_s,qdd1_rad_s2,qdd2_rad_s2,qdd3_rad_s2\n');
fprintf(fid, '%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', tabla');
fclose(fid);
disp('Guardado: resultados/trayectoria_articular_hombre.csv');

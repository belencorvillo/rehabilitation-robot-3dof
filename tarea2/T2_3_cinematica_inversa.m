%% TAREA 2.3 - CINEMÁTICA INVERSA
if ~exist('getFkine', 'var')
    T2_2_cinematica_directa;
end
clearvars -except getT01 getT02 getFkine getFkineX getFkineZ; clc; close all;
T2_parametros;

%% 1. Punto objetivo

% posición y orientación del primer instante de la referencia
x_d  = X_ref(1,1);
z_d  = X_ref(2,1);
q3_d = X_ref(3,1);
fprintf('Objetivo: X = %.3f m, Z = %.3f m, q3 = %.2f grados\n\n', x_d, z_d, rad2deg(q3_d));

%% 2. Solución geométrica: q2

% se obtiene de forma geométrica por el teorema del coseno
xp = x_d;
zp = z_d - H; % punto medido desde q1
c2 = (xp^2 + zp^2 - L1^2 - L2^2) / (2*L1*L2);

q2_arriba = atan2(-sqrt(1 - c2^2), c2); % toma el seno negativo para codo arriba
q2_abajo  = atan2( sqrt(1 - c2^2), c2);

%% 3. Solución geométrica: q1

% es el ángulo hacia el punto, restando el del codo
q1_arriba = atan2(zp, xp) - atan2(L2*sin(q2_arriba), L1 + L2*cos(q2_arriba));
q1_abajo  = atan2(zp, xp) - atan2(L2*sin(q2_abajo),  L1 + L2*cos(q2_abajo));

%% 4. Solución geométrica: q3

% se toma directamente de la referencia
q3 = q3_d;

%% 5. Comprobación con la cinemática directa

% se hace la cinemática directa de cada solución y se calcula el error
T03_arriba = getFkine(q1_arriba, q2_arriba, q3, H, L1, L2);
T03_abajo  = getFkine(q1_abajo,  q2_abajo,  q3, H, L1, L2);
err_arriba = norm([T03_arriba(1,4); T03_arriba(3,4)] - [x_d; z_d]);
err_abajo  = norm([T03_abajo(1,4);  T03_abajo(3,4)]  - [x_d; z_d]);

fprintf('Codo arriba: q = [%.2f %.2f %.2f] grados, error = %.2e m\n', rad2deg(q1_arriba), rad2deg(q2_arriba), rad2deg(q3), err_arriba);
fprintf('Codo abajo:  q = [%.2f %.2f %.2f] grados, error = %.2e m\n', rad2deg(q1_abajo),  rad2deg(q2_abajo),  rad2deg(q3), err_abajo);

%% 6. Gráfica de las dos soluciones

P0 = [0; 0; 0];
Pb = [0; 0; H];

% posiciones del codo y de la empuñadura
T01_arriba = getT01(q1_arriba, q2_arriba, q3, H, L1, L2);
T01_abajo  = getT01(q1_abajo,  q2_abajo,  q3, H, L1, L2);
P1a = T01_arriba(1:3,4);  P3a = T03_arriba(1:3,4);
P1b = T01_abajo(1:3,4);   P3b = T03_abajo(1:3,4);

figure;
hold on; grid on; axis equal;
plot3([P0(1) Pb(1) P1a(1) P3a(1)], [P0(2) Pb(2) P1a(2) P3a(2)], [P0(3) Pb(3) P1a(3) P3a(3)], '-o', 'LineWidth', 3);
plot3([P0(1) Pb(1) P1b(1) P3b(1)], [P0(2) Pb(2) P1b(2) P3b(2)], [P0(3) Pb(3) P1b(3) P3b(3)], '--*', 'LineWidth', 3);
plot3(x_d, 0, z_d, 'kx', 'MarkerSize', 14, 'LineWidth', 3);
xlim([-0.2 0.9]); ylim([-0.3 0.3]); zlim([-0.4 1]);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Codo arriba', 'Codo abajo', 'Objetivo');
title('Cinemática inversa: soluciones');
view(20, 20);
guardar_fig('t2_mci_soluciones');

%% 7. Cinemática inversa de toda la trayectoria (codo arriba)

% se hace para toda la trayectoria. t viene de T2_parametros
N = length(t);
q_ref = zeros(3, N); % se reserva una columna por instante
err = zeros(1, N);

% se calculan q1, q2, y q3 solo para la configuración de codo arriba
for i = 1:N
    xp = X_ref(1,i);
    zp = X_ref(2,i) - H;
    c2 = (xp^2 + zp^2 - L1^2 - L2^2) / (2*L1*L2);
    q2 = atan2(-sqrt(1 - c2^2), c2);
    q1 = atan2(zp, xp) - atan2(L2*sin(q2), L1 + L2*cos(q2));
    q3 = X_ref(3,i);
    q_ref(:,i) = [q1; q2; q3];

    T03 = getFkine(q1, q2, q3, H, L1, L2);
    err(i) = norm([T03(1,4); T03(3,4)] - X_ref(1:2,i));
end
fprintf('\nError máximo en toda la trayectoria: %.2e m\n', max(err));

%% 8. Comprobación de límites y del codo

% se pasa todo a grados y se visualiza el mínimo y máximo de cada
% articulación junto con sus límites
q_deg = rad2deg(q_ref);
fprintf('q1 en [%.2f, %.2f] grados (límites [%d, %d])\n', min(q_deg(1,:)), max(q_deg(1,:)), q1_min, q1_max);
fprintf('q2 en [%.2f, %.2f] grados (límites [%d, %d])\n', min(q_deg(2,:)), max(q_deg(2,:)), q2_min, q2_max);
fprintf('q3 en [%.2f, %.2f] grados (límites [%d, %d])\n', min(q_deg(3,:)), max(q_deg(3,:)), q3_min, q3_max);


% altura del codo en cada instante y se da la mínoma
z_codo = H + L1*sin(q_ref(1,:));
fprintf('Altura mínima del codo: %.3f m\n', min(z_codo));

% valores de las tres articulaciones frente al tiempo
figure;
hold on; grid on;
plot(t, q_deg(1,:), 'LineWidth', 2);
plot(t, q_deg(2,:), 'LineWidth', 2);
plot(t, q_deg(3,:), 'LineWidth', 2);
xlabel('Tiempo (s)'); ylabel('Ángulo (grados)');
legend('q1', 'q2', 'q3');
title('Variables articulares a lo largo de la trayectoria');
guardar_fig('t2_articulares');

%% 9. Método iterativo (mínimos cuadrados amortiguados)

% cinemática directa en simbólico
syms q1_sym q2_sym q3_sym real
T03_sym = getFkine(q1_sym, q2_sym, q3_sym, H, L1, L2);
X_sym = [T03_sym(1,4); T03_sym(3,4); q3_sym]; % variables de la tarea
J_sym = jacobian(X_sym, [q1_sym q2_sym q3_sym]);
getJ = matlabFunction(J_sym, 'Vars', [q1_sym q2_sym q3_sym]);

% postura inicial [60,-60,0]
X_obj = [x_d; z_d; q3_d];
q = [deg2rad(60); deg2rad(-60); 0];
K = 0.5;        % ganancia de paso
lambda = 0.05;  % amortiguamiento
tol = 1e-10;    % tolerancia

for i = 1:500
    T03 = getFkine(q(1), q(2), q(3), H, L1, L2);
    X_act = [T03(1,4); T03(3,4); q(3)]; % donde se encuentra la empuñadura
    e = X_obj - X_act; % error respecto al objetivo
    if e'*e < tol % error suficientemente pequeño
        break;
    end
    J = getJ(q(1), q(2), q(3));
    dq = J' * inv(J*J' + lambda^2*eye(3)) * (K*e); % formula DLS
    q = q + dq;
end

fprintf('\nMétodo iterativo: %d iteraciones\n', i);
fprintf('q iterativo  = [%.2f %.2f %.2f] grados\n', rad2deg(q));
fprintf('q geométrico = [%.2f %.2f %.2f] grados\n', rad2deg(q1_arriba), rad2deg(q2_arriba), rad2deg(q3_d));

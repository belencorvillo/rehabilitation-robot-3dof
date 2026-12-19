%% TAREA 2.2 - CINEMÁTICA DIRECTA
clear; clc; close all;
T2_parametros;

%% 1. Cinemática directa simbólica

% variables articulares, altura del pedestal y eslabones
syms q1_sym q2_sym q3_sym H_sym L1_sym L2_sym real

% tabla DH simbólica
DH = [0,             H_sym,  0,      pi/2;
      q1_sym,        0,      L1_sym, 0;
      q2_sym - pi/2, 0,      0,      -pi/2;
      q3_sym,        L2_sym, 0,      0];

T0b = T_DH(DH(1,1), DH(1,2), DH(1,3), DH(1,4));
Tb1 = T_DH(DH(2,1), DH(2,2), DH(2,3), DH(2,4));
T12 = T_DH(DH(3,1), DH(3,2), DH(3,3), DH(3,4));
T23 = T_DH(DH(4,1), DH(4,2), DH(4,3), DH(4,4));

% se multiplican en cadena y se agrupan los senos y los cosenos
T01 = simplify(T0b * Tb1);
T02 = simplify(T01 * T12);
T03 = simplify(T02 * T23);

disp('T03 ='); disp(T03);
disp('Posición de la empuñadura [x; y; z] ='); disp(T03(1:3,4));

variables = [q1_sym q2_sym q3_sym H_sym L1_sym L2_sym];

% convierte la expresión simbólica en numérica
getT01    = matlabFunction(T01, 'Vars', variables);
getT02    = matlabFunction(T02, 'Vars', variables);
getFkine  = matlabFunction(T03, 'Vars', variables); % T03 completa
getFkineX = matlabFunction(T03(1,4), 'Vars', variables); % x de la empuñadura
getFkineZ = matlabFunction(T03(3,4), 'Vars', variables); % z de la empuñadura

%% 2. Comprobación en la postura inicial

q1 = deg2rad(79.86);
q2 = deg2rad(-115.59);
q3 = 0;

T01_num = getT01(q1, q2, q3, H, L1, L2);
T03_num = getFkine(q1, q2, q3, H, L1, L2);

P0 = [0; 0; 0];
Pb = [0; 0; H];
P1 = T01_num(1:3,4);
P3 = T03_num(1:3,4);

fprintf('Empuñadura (directa):   X = %.3f m, Y = %.3f m, Z = %.3f m\n', P3(1), P3(2), P3(3));
fprintf('Primer punto referencia: X = %.3f m, Z = %.3f m\n', X_ref(1,1), X_ref(2,1));

%% 3. Espacio de trabajo

% se prueban 40 valores de cada ángulo (entre los límites)
n = 40;
q1_vec = linspace(deg2rad(q1_min), deg2rad(q1_max), n);
q2_vec = linspace(deg2rad(q2_min), deg2rad(q2_max), n);
[Q1, Q2] = meshgrid(q1_vec, q2_vec);

XW = getFkineX(Q1, Q2, 0, H, L1, L2);
ZW = getFkineZ(Q1, Q2, 0, H, L1, L2);
XW = XW(:);
ZW = ZW(:);

%% 4. Figura 3D

% dibuja la nube del espacio de trabajo en verde con y = 0. se dibuja
% también la trayectoria en rojo
figure;
hold on; grid on; axis equal;
plot3(XW, zeros(size(XW)), ZW, '.', 'Color', [0.4 0.7 0.4]);
plot3([P0(1) Pb(1) P1(1) P3(1)], [P0(2) Pb(2) P1(2) P3(2)], [P0(3) Pb(3) P1(3) P3(3)], ...
      '-o', 'LineWidth', 4, 'MarkerFaceColor', 'r');
plot3(p_ref(1,:), p_ref(2,:), p_ref(3,:), 'r', 'LineWidth', 3);
xlim([-(L1+L2) L1+L2]); ylim([-0.3 0.3]);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Espacio de trabajo', 'Robot', 'Trayectoria');
title('Cinemática directa y espacio de trabajo');
view(35, 25);
guardar_fig('t2_espacio_3d');

%% 5. Vista lateral (plano XZ)

% volumen necesario de la tarea 1 pasado a los ejes del robot con el mismo
% cambio que la trayectoria 
vol_x = P_hombro(1) - [-0.35 0.35];
vol_z = P_hombro(3) + [-0.70 -0.48];

% se pinta la nube del espacio de trabajo, el rectángulo, el robot, la
% trayectoria y el hombro
figure;
hold on; grid on; axis equal;
plot(XW, ZW, '.', 'Color', [0.4 0.7 0.4]);
plot([vol_x(1) vol_x(2) vol_x(2) vol_x(1) vol_x(1)], [vol_z(1) vol_z(1) vol_z(2) vol_z(2) vol_z(1)], 'k--', 'LineWidth', 1.5);
plot([P0(1) Pb(1) P1(1) P3(1)], [P0(3) Pb(3) P1(3) P3(3)], '-o', 'LineWidth', 4, 'MarkerFaceColor', 'r');
plot(p_ref(1,:), p_ref(3,:), 'r', 'LineWidth', 3);
plot(P_hombro(1), P_hombro(3), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
xlabel('X (m)'); ylabel('Z (m)');
legend('Espacio de trabajo', 'Volumen necesario (Tarea 1)', 'Robot', 'Trayectoria', 'Hombro');
title('Espacio de trabajo: vista lateral (plano XZ)');
guardar_fig('t2_espacio_xz');

clearvars -except getT01 getT02 getFkine getFkineX getFkineZ

%% Función DH
function T = T_DH(theta, d, a, alpha)
T = [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
     sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
     0,           sin(alpha),             cos(alpha),            d;
     0,           0,                      0,                     1];
end

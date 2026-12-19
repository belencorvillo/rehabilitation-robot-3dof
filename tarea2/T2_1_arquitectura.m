%% TAREA 2.1 - ARQUITECTURA DEL ROBOT
clear; clc; close all;
T2_parametros; % se cargan los datos comunes

% H, L1, L2, límites de q3, la posición del hombro del paciente (P_hombro), la
% trayectoria (p_ref) con la posición de la empuñadura en cada instante
% (X_ref)

%% 1. Postura inicial (cinemática inversa del primer punto de la trayectoria)

xp = X_ref(1,1); % x de la empuñadura en el instante 1
zp = X_ref(2,1) - H; % z medida desde q1
c2 = (xp^2 + zp^2 - L1^2 - L2^2) / (2*L1*L2); % teorema del coseno para q2
q2 = atan2(-sqrt(1 - c2^2), c2); % q2 con coseno negativo -> codo arriba
q1 = atan2(zp, xp) - atan2(L2*sin(q2), L1 + L2*cos(q2));
q3 = X_ref(3,1);
fprintf('Postura inicial: q = [%.2f %.2f %.2f] grados\n', rad2deg(q1), rad2deg(q2), rad2deg(q3));

%% 2. Tabla DH [theta d a alpha]

DH = [0,       H,  0,  pi/2;
      q1,      0,  L1, 0;
      q2-pi/2, 0,  0,  -pi/2;
      q3,      L2, 0,  0];
disp('Tabla DH (theta y alpha en grados, d y a en m):');
for i = 1:4
    fprintf('%9.2f %7.2f %7.2f %7.2f\n', rad2deg(DH(i,1)), DH(i,2), DH(i,3), rad2deg(DH(i,4)));
end

%% 3. Matrices de transformación

% matriz DH de cada fila
T0b = T_DH(DH(1,1), DH(1,2), DH(1,3), DH(1,4));
Tb1 = T_DH(DH(2,1), DH(2,2), DH(2,3), DH(2,4));
T12 = T_DH(DH(3,1), DH(3,2), DH(3,3), DH(3,4));
T23 = T_DH(DH(4,1), DH(4,2), DH(4,3), DH(4,4));

% se encadenan las matrices
T01 = T0b * Tb1;
T02 = T01 * T12;
T03 = T02 * T23;

P0 = [0; 0; 0];  % posición del suelo
Pb = T0b(1:3,4); % posición del eje de q1
P1 = T01(1:3,4); % posición del eje de q2 (codo)
P3 = T03(1:3,4); % posición del eje de q3 (empuñadura)

%% 4. Dibujo del robot

figure;
hold on; grid on; axis equal;

% une los cuatro puntos del robot y rellena los círculos para ver las
% articulaciones en rojo
plot3([P0(1) Pb(1) P1(1) P3(1)], [P0(2) Pb(2) P1(2) P3(2)], [P0(3) Pb(3) P1(3) P3(3)], ...
      '-o', 'LineWidth', 4, 'MarkerFaceColor', 'r');
l = 0.08;
zb = T0b(1:3,3);
z1 = T01(1:3,3);
z2 = T02(1:3,3);

% dibuja los ejes como segmento, la trayectoria en rojo y el hombro del
% paciente
plot3([Pb(1)-l*zb(1) Pb(1)+l*zb(1)], [Pb(2)-l*zb(2) Pb(2)+l*zb(2)], [Pb(3)-l*zb(3) Pb(3)+l*zb(3)], 'k', 'LineWidth', 3);
plot3([P1(1)-l*z1(1) P1(1)+l*z1(1)], [P1(2)-l*z1(2) P1(2)+l*z1(2)], [P1(3)-l*z1(3) P1(3)+l*z1(3)], 'm', 'LineWidth', 3);
plot3([P3(1)-l*z2(1) P3(1)+l*z2(1)], [P3(2)-l*z2(2) P3(2)+l*z2(2)], [P3(3)-l*z2(3) P3(3)+l*z2(3)], 'g', 'LineWidth', 3);
plot3(p_ref(1,:), p_ref(2,:), p_ref(3,:), 'r', 'LineWidth', 2);
plot3(P_hombro(1), P_hombro(2), P_hombro(3), 'kx', 'MarkerSize', 12, 'LineWidth', 2);
xlim([-0.2 0.9]); ylim([-0.3 0.3]); zlim([0 1]);
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Robot', 'Eje q1', 'Eje q2', 'Eje q3', 'Trayectoria', 'Hombro');
title('Arquitectura del robot RRR');
view(35, 25);
guardar_fig('t2_arquitectura');

%% 5. Dimensionado de L1 y L2

% se justifica por qué los eslabones miden 0.42m. deben cumplir 2 cosas:
% 1. llegar a toda la trayectoria 
% 2. no acercarse a singularidades

% se lee el CSV de la mujer. la columna 2 es la x y la 4 la z respecto al
% hombro. se pasan a los ejes del robot
datos_m = readmatrix('../tarea1/resultados/referencia_mujer.csv');
xm = P_hombro(1) - datos_m(:,2)';
zm = P_hombro(3) + datos_m(:,4)';
% distancia de q1 a q3 
r = [sqrt(p_ref(1,:).^2 + (p_ref(3,:) - H).^2), sqrt(xm.^2 + (zm - H).^2)];
fprintf('Distancia al eje de q1: [%.3f, %.3f] m\n', min(r), max(r));

% se prueban las parejas de L1 y L2 entre 0.3 y 0.6m
% se utilizan las dos trayectorias (hombre y mujer) para que el mismo robot
% sirva para ambos
L = 0.30:0.01:0.60;
n = length(L);
margen = NaN(n, n);
mejor = 0;
for i = 1:n
    for j = 1:n
        c = (r.^2 - L(i)^2 - L(j)^2) / (2*L(i)*L(j));
        if max(abs(c)) < 1
            q2abs = acosd(c);
            margen(i,j) = min(min(q2abs), 180 - max(q2abs));
            if margen(i,j) > mejor
                mejor = margen(i,j);
                L1_opt = L(i);
                L2_opt = L(j);
            end
        end
    end
end
fprintf('Óptimo:  L1 = %.2f, L2 = %.2f m (margen %.1f grados)\n', L1_opt, L2_opt, mejor);

c = (r.^2 - L1^2 - L2^2) / (2*L1*L2);
q2abs = acosd(c);
fprintf('Elegido: L1 = %.2f, L2 = %.2f m (margen %.1f grados)\n', L1, L2, min(min(q2abs), 180 - max(q2abs)));

figure;
contourf(L, L, margen', 30, 'LineColor', 'none');
hold on;
plot(L1, L2, 'wp', 'MarkerSize', 16, 'MarkerFaceColor', 'w');
colorbar; axis equal;
xlabel('L1 (m)'); ylabel('L2 (m)');
title('Margen a las singularidades (grados)');
guardar_fig('t2_dimensionado');

% Cálculo de márgenes

datos_h = readmatrix('../tarea1/resultados/referencia_hombre.csv');

% se prueban varias distancias robot-hombro 
xh_vec = 0.38:0.01:0.48;
for k = 1:length(xh_vec)
    xh = xh_vec(k);
    x = [xh - datos_h(:,2); xh - datos_m(:,2)];
    z = [0.92 + datos_h(:,4); 0.92 + datos_m(:,4)];
    r = sqrt(x.^2 + (z - H).^2);
    c = (r.^2 - L1^2 - L2^2) / (2*L1*L2);
    if max(abs(c)) < 1 % se comprueba que el robot llega a todos los puntos de la trayectoria
        q2abs = acosd(c);
        m = min(min(q2abs), 180 - max(q2abs));
        fprintf('xh = %.2f m -> margen %.1f grados\n', xh, m);
        % min: lo más cerca que pasa el codo de brazo estirado
        % lo más cerca que pasa el codo del brazo plegado
        % se queda con el menor, que es el peor caso para todo el ejercicio
    end
end

%% 6. Comprobación de q3

% imprime el mínimo y el máximo de q3 a lo largo de la trayectoria junto
% con sus límites
fprintf('q3 en [%.1f, %.1f] grados (límites [%d, %d])\n', rad2deg(min(X_ref(3,:))), rad2deg(max(X_ref(3,:))), q3_min, q3_max);

%% Función DH

% función para construir la matriz homogénea DH estándar a partir de los
% parámetros
function T = T_DH(theta, d, a, alpha)
T = [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
     sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
     0,           sin(alpha),             cos(alpha),            d;
     0,           0,                      0,                     1];
end

%% TAREA 2.6 - MANIPULABILIDAD
if ~exist('get_Jacobian', 'var') || ~exist('q_ref', 'var')
    T2_4_jacobiano;
end
clearvars -except getT01 getT02 getFkine getFkineX getFkineZ get_Jacobian q_ref; clc; close all;
T2_parametros;

%% 1. Índices de manipulabilidad a lo largo de la trayectoria

N = length(t);
mu_v = zeros(1, N);
mu_f = zeros(1, N);
for i = 1:N
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    mu_v(i) = sqrt(det(J*J')); % índice de yoshikawa
    mu_f(i) = sqrt(det(inv(J*J'))); % índice de fuerza
end
fprintf('mu_v: mín = %.4f, media = %.4f, máx = %.4f (máximo posible %.4f)\n', min(mu_v), mean(mu_v), max(mu_v), L1*L2);
fprintf('mu_f: mín = %.2f, media = %.2f, máx = %.2f\n', min(mu_f), mean(mu_f), max(mu_f));

figure;
subplot(2,1,1);
plot(t, mu_v, 'LineWidth', 2); grid on;
ylabel('\mu_v');
title('Índices de manipulabilidad');
subplot(2,1,2);
plot(t, mu_f, 'LineWidth', 2); grid on;
xlabel('Tiempo (s)'); ylabel('\mu_f');
guardar_fig('t2_indices_manip');

%% 2. Mapa de manipulabilidad en el espacio de trabajo

% 100 valores de cada ángulo. para q2 se evalúa solo en codo arriba
n = 100;
q1_vec = linspace(deg2rad(q1_min), deg2rad(q1_max), n);
q2_vec = linspace(deg2rad(q2_min), 0, n);
X = zeros(n, n);
Z = zeros(n, n);
M = zeros(n, n);
for i = 1:n
    for j = 1:n
        q1 = q1_vec(i);
        q2 = q2_vec(j);
        X(i,j) = getFkineX(q1, q2, 0, H, L1, L2); % ubicación de la empuñadura
        Z(i,j) = getFkineZ(q1, q2, 0, H, L1, L2);
        J = get_Jacobian(q1, q2, 0, H, L1, L2); % jacobiano
        M(i,j) = sqrt(abs(det(J*J'))); % índices
    end
end

% se rellena el plano con diferentes niveles de color y en blanco se dibuja
% la trayectoria
figure;
hold on; axis equal; grid on;
contourf(X, Z, M, 60, 'LineColor', 'none');
plot(p_ref(1,:), p_ref(3,:), 'w', 'LineWidth', 3);
colormap('jet'); colorbar;
xlabel('X (m)'); ylabel('Z (m)');
title('Manipulabilidad \mu_v y trayectoria (blanco)');
guardar_fig('t2_mapa_yoshikawa');

%% 3. Elipses de manipulabilidad

% en 7 instantes repartidos por la trayectoria
idx = round(linspace(1, N, 7));
ang = linspace(0, 2*pi, 100);
circ = [cos(ang); sin(ang)];

% velocidad. se toma la parte de posición y se dan los autovectores (direcciones de
% los ejes) y autovalores (diagonal). los semiejes de velocidad son
% sqrt(autovalores)
figure;
hold on; grid on; axis equal;
plot(p_ref(1,:), p_ref(3,:), 'k', 'LineWidth', 1.5);
for k = 1:7
    i = idx(k);
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    Jp = J(1:2,1:2);
    [V, D] = eig(Jp*Jp');
    elipse = V * diag(0.08*sqrt(diag(D))) * circ + [p_ref(1,i); p_ref(3,i)];
    plot(elipse(1,:), elipse(2,:), 'LineWidth', 2);
end
xlabel('X (m)'); ylabel('Z (m)');
title('Elipses de manipulabilidad de velocidad');
guardar_fig('t2_elipses_velocidad');

% se hace lo mismo para la fuerza
figure;
hold on; grid on; axis equal;
plot(p_ref(1,:), p_ref(3,:), 'k', 'LineWidth', 1.5);
for k = 1:7
    i = idx(k);
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    Jp = J(1:2,1:2);
    [V, D] = eig(Jp*Jp');
    elipse = V * diag(0.02./sqrt(diag(D))) * circ + [p_ref(1,i); p_ref(3,i)];
    plot(elipse(1,:), elipse(2,:), 'LineWidth', 2);
end
xlabel('X (m)'); ylabel('Z (m)');
title('Elipses de manipulabilidad de fuerza');
guardar_fig('t2_elipses_fuerza');

%% 4. Isotropía de las elipses

% para los mismos 7 instantes se imprime el mayor, el menor y su cociente
for k = 1:7
    i = idx(k);
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    Jp = J(1:2,1:2);
    s = sqrt(eig(Jp*Jp'));
    fprintf('t = %.2f s: semiejes = [%.3f %.3f], isotropía = %.2f\n', t(i), min(s), max(s), min(s)/max(s));
end

% isotropía en toda la trayectoria (los 7 instantes no incluyen el mínimo)
iso = zeros(1, N);
for i = 1:N
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    s = svd(J(1:2,1:2)); % semiejes de la elipse, de mayor a menor
    iso(i) = s(2)/s(1);
end
[iso_min, i_min] = min(iso);
[iso_max, i_max] = max(iso);
fprintf('Isotropía en toda la trayectoria: mín = %.2f (q2 = %.1fº), máx = %.2f (q2 = %.1fº)\n', ...
    iso_min, rad2deg(q_ref(2,i_min)), iso_max, rad2deg(q_ref(2,i_max)));

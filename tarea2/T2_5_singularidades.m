%% TAREA 2.5 - SINGULARIDADES
if ~exist('get_Jacobian', 'var') || ~exist('q_ref', 'var')
    T2_4_jacobiano;
end
clearvars -except getT01 getT02 getFkine getFkineX getFkineZ get_Jacobian q_ref; clc; close all;
T2_parametros;

%% 1. Determinante simbólico

syms q1_sym q2_sym q3_sym H_sym L1_sym L2_sym real
J_sym = get_Jacobian(q1_sym, q2_sym, q3_sym, H_sym, L1_sym, L2_sym);
det_J = simplify(det(J_sym));
disp('det(J) ='); disp(det_J);

%% 2. Determinante a lo largo de la trayectoria

% para cada instante se calcula J con los ángulos de q_ref y se guarda el
% determinante
N = length(t);
det_tray = zeros(1, N);
for i = 1:N
    J = get_Jacobian(q_ref(1,i), q_ref(2,i), q_ref(3,i), H, L1, L2);
    det_tray(i) = det(J);
end

% es el máximo posible, cuando el codo está a 90º
det_max = L1*L2;
fprintf('|det(J)|: mín = %.3f, máx = %.3f, máximo posible = %.3f\n', min(abs(det_tray)), max(abs(det_tray)), det_max);
fprintf('|det(J)| mínimo = %.1f %% del máximo posible\n', 100*min(abs(det_tray))/det_max);

%% 3. Margen a las singularidades

q2_deg = rad2deg(q_ref(2,:));

% lo más cerca que pasa q2 de 0º, es decir, margen respecto al brazo
% estirado
margen_estirado = min(abs(q2_deg));
% lo más cerca que pasa q2 de 180º, es decir, margen respecto al brazo
% plegado
margen_plegado  = min(180 - abs(q2_deg));
fprintf('Margen al brazo estirado (q2 = 0):    %.1f grados\n', margen_estirado);
fprintf('Margen al brazo plegado  (q2 = -180): %.1f grados\n', margen_plegado);

%% 4. Gráficas

% dibuja el determinante
figure;
hold on; grid on;
plot(t, det_tray, 'LineWidth', 2);
plot(t, zeros(size(t)), 'k--');
xlabel('Tiempo (s)'); ylabel('det(J)');
title('Determinante del Jacobiano');
guardar_fig('t2_det');

figure;
hold on; grid on;
plot(t, q2_deg, 'b', 'LineWidth', 2);
plot(t, zeros(size(t)), 'r--', 'LineWidth', 2);
plot(t, -180*ones(size(t)), 'm--', 'LineWidth', 2);
ylim([-190 10]);
xlabel('Tiempo (s)'); ylabel('q2 (grados)');
legend('q2', 'Brazo estirado (0)', 'Brazo plegado (-180)');
title('Codo q2 y configuraciones singulares');
guardar_fig('t2_q2_singularidades');

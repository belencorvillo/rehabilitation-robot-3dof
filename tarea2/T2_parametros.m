%% PARÁMETROS DEL ROBOT Y TRAYECTORIA DE REFERENCIA - TAREA 2
% Robot de rehabilitación de 3 GDL (RRR) para el ejercicio pendular de Codman
% ("Pendulum Swing"). Este script solo define datos: lo llaman los scripts
% T2_1 ... T2_6 para que todos usen los mismos valores.
%
% Sistema de referencia {0} (base del robot), en el suelo, al pie del pedestal:
%   - Eje Z0 vertical hacia arriba.
%   - Eje X0 horizontal, desde el robot hacia el paciente.
%   - Eje Y0 horizontal, lateral (completa el triedro).
% El paciente está de pie en la postura de Codman y MIRA AL ROBOT: su "delante" es el sentido -X0.
%
% Trayectoria: referencia de la Tarea 1 (tarea1/resultados/referencia_hombre.csv).
% El hombre es el sujeto que dimensiona (mayor alcance y mayores requisitos).
%
% (*) Los valores marcados con (*) son decisiones de diseño de la Tarea 2.

%% 1. Dimensiones del robot (m)
H  = 0.10;     % Altura del pedestal (altura del eje de q1 sobre el suelo)
L1 = 0.42;     % (*) Eslabón 1 ("brazo"),     gira en el plano XZ (q1, hombro)
L2 = 0.42;     % (*) Eslabón 2 ("antebrazo"), gira en el plano XZ (q2, codo).
               %     Llega hasta el centro de la empuñadura, que está sobre el eje de q3.
% L1 y L2 se eligen para que la trayectoria quede a unos 40º de las dos
% singularidades (brazo estirado, q2 = 0º, y brazo plegado, q2 = -180º).
% Ver la búsqueda en T2_1_arquitectura.m (apartado 4).

%% 2. Límites articulares (grados)
q1_min = 20;    q1_max = 150;   % (*) Límites de la articulación 1
q2_min = -160;  q2_max = -20;   % (*) Límites de la articulación 2 (solo codo arriba)
q3_min = -50;   q3_max = 50;    % Pronosupinación: límite de la Tarea 1 (Zwerus et al., 2019)

%% 3. Colocación del paciente respecto al robot
% Hombro del paciente en {0} (m):
%   z = 0.92: en la postura de Codman el tronco está casi horizontal y el hombro
%             queda a la altura de la cadera, 0.530*h (Winter, 2009, las mismas
%             proporciones de la Tarea 1), con h = 1.74 m (hombre, Tarea 1).
%   x = 0.44: (*) maximiza el margen a las singularidades con L1 = L2 = 0.42 m
%             (máximo en 0.45 m, 40.9º; se deja 1 cm porque a partir de 0.46 m
%             el margen cae rápido: el extremo trasero se acerca al brazo estirado).
P_hombro = [0.44; 0; 0.92];
sentido_paciente = -1;        % El paciente mira al robot: su X (delante) es -X0

%% 4. Trayectoria de referencia (Tarea 1)
% Variables de la tarea:  X = [x_E; z_E; q3]
%   - (x_E, z_E): centro de la empuñadura en el plano del balanceo (q1 y q2).
%   - q3: giro de la empuñadura (pronosupinación). 0º con la palma paralela a
%         la pierna, positivo en sentido horario mirando del hombro a la mano.
% El CSV da, cada 5 ms y respecto al hombro del paciente: posición, velocidad y
% aceleración de la empuñadura (calculadas de forma analítica) y q3 con sus
% derivadas. No hace falta interpolar ni derivar numéricamente.
fichero_ref = fullfile('..', 'tarea1', 'resultados', 'referencia_hombre.csv');
datos = readmatrix(fichero_ref);    % Columnas: ver la cabecera del CSV
% 1 tiempo_s | 2 x_m | 3 y_m | 4 z_m | 5 vx | 6 vz | 7 ax | 8 az | ... | 13 q3 | 14 q3_vel | 15 q3_acel
t  = datos(:,1)';
dt = t(2) - t(1);                   % Periodo de muestreo (5 ms)

% Posición, velocidad y aceleración de la empuñadura en {0}
p_ref = [P_hombro(1) + sentido_paciente*datos(:,2)';
         P_hombro(2) + datos(:,3)';
         P_hombro(3) + datos(:,4)'];
v_ref = [sentido_paciente*datos(:,5)';
         zeros(size(t));
         datos(:,6)'];
a_ref = [sentido_paciente*datos(:,7)';
         zeros(size(t));
         datos(:,8)'];

% Vector de la tarea y sus derivadas
X_ref   = [p_ref(1,:); p_ref(3,:); datos(:,13)'];
Xd_ref  = [v_ref(1,:); v_ref(3,:); datos(:,14)'];
Xdd_ref = [a_ref(1,:); a_ref(3,:); datos(:,15)'];

%% 5. Guardado de figuras para la memoria
% Cada script guarda sus figuras en PNG en memoria/figuras/ (nombres t2_*.png).
carpeta_figuras = fullfile('..', 'memoria', 'figuras');
if ~exist(carpeta_figuras, 'dir')
    mkdir(carpeta_figuras);
end
guardar_fig = @(nombre) print(gcf, fullfile(carpeta_figuras, [nombre '.png']), '-dpng', '-r200');

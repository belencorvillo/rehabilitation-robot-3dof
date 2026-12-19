%% TAREA 2 - PUNTOS 1 A 6: EJECUTA TODOS LOS SCRIPTS EN ORDEN
% T2_parametros.m contiene las dimensiones, límites, colocación del paciente y trayectoria (editar ahí).
% Ejecutar con MATLAB en esta carpeta (tarea2/): lee ../tarea1/resultados/referencia_hombre.csv.
T2_1_arquitectura;          % 1. Arquitectura del robot y tabla DH
T2_2_cinematica_directa;    % 2. Cinemática directa y espacio de trabajo
T2_3_cinematica_inversa;    % 3. Cinemática inversa (geométrica + iterativa)
T2_4_jacobiano;             % 4. Jacobiano analítico y geométrico
T2_5_singularidades;        % 5. Singularidades a lo largo de la trayectoria
T2_6_manipulabilidad;       % 6. Manipulabilidad (índices, mapa y elipsoides)

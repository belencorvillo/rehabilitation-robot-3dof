function T5 = parametros_tarea5(caso)
% Datos del modelo de Simscape, en SI. caso: 'hombre' o 'mujer'.
if nargin == 0
    caso = 'hombre';
end
raiz = fileparts(mfilename('fullpath'));
tarea3 = fullfile(raiz,'..','tarea3');
addpath(tarea3, fullfile(tarea3,'cad'));  % funciones y archivos STEP
p = parametros_tarea3();

% Geometria y montaje
T5.h0 = p.h0;
T5.L1 = p.L1;
T5.L2 = p.L2;
T5.L3 = p.L3;
T5.y1 = p.y1;
T5.y2 = p.y2;
T5.g  = p.g;
T5.mb = p.mb;  % brazo del paciente

% Masa, centro de masas e inercia de cada eslabon, en los ejes de su STEP
for c = {'E0','E1','E2','E3'}
    e = p.componentes.(c{1});
    I = e.I_cdm_kgm2;
    T5.(c{1}).m   = e.masa_kg;
    T5.(c{1}).cdm = e.cdm_m(:).';
    T5.(c{1}).I   = [I(1,1) I(2,2) I(3,3)];
    T5.(c{1}).P   = [I(2,3) I(1,3) I(1,2)];  % orden de Simscape: yz, zx, xy
end

% Trayectoria articular y pares de la Tarea 3
A = readtable(fullfile(tarea3,'resultados',['dinamica_' caso '.csv']));
T5.caso = caso;
T5.t    = A.tiempo_s;
T5.q    = [A.q1_rad A.q2_rad A.q3_rad];
T5.dq   = [A.dq1_rad_s A.dq2_rad_s A.dq3_rad_s];
T5.ddq  = [A.ddq1_rad_s2 A.ddq2_rad_s2 A.ddq3_rad_s2];
T5.tau3 = [A.tau1_Nm A.tau2_Nm A.tau3_Nm];
T5.tfin = T5.t(end);
T5.q0   = T5.q(1,:);


% Motores y reductores elegidos en la Tarea 4: hombro, codo y muneca
r = jsondecode(fileread(fullfile(raiz,'..','tarea4','resultados','resumen.json')));
T5.act = r.para_simscape_control;


% Entradas de la dinamica directa: pares calculados y fuerza del paciente
Jart = [T5.act.I_act_kgm2].*[T5.act.n].^2;  % inercia del actuador en la articulacion
T5.tau_ref = T5.tau3 + T5.ddq.*Jart;
T5.F = zeros(numel(T5.t),3);  % [Fx Fy Fz] en N, ejes de la base

end
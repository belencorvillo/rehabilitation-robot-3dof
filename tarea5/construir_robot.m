function construir_robot(m)
% Crea el modelo m.slx con la parte mecanica del robot, sin motores.
if nargin == 0
    m = 'robot_mecanico';
end
raiz = fileparts(mfilename('fullpath'));
addpath(raiz);
assignin('base','T5',parametros_tarea5());
load_system('sm_lib');
load_system('nesl_utility');
if bdIsLoaded(m)
    close_system(m,0);
end
new_system(m);

% Entorno: referencia fija, gravedad y solver
add_block('sm_lib/Frames and Transforms/World Frame',[m '/MUNDO'],'Position',[30 100 70 140]);
add_block(sprintf('sm_lib/Utilities/Mechanism\nConfiguration'),[m '/GRAVEDAD'], ...
    'Position',[30 170 70 210],'GravityVector','[0 0 -T5.g]');
add_block(sprintf('nesl_utility/Solver\nConfiguration'),[m '/SOLVER'],'Position',[30 240 70 280]);

% Eslabones: archivo STEP, datos, giro y posicion del eje de entrada y del de salida
eslabon(m,'BASE',      120,'Eslabon0_Base.step',      'T5.E0',[0.35 0.35 0.38], ...
    '',  0,             '+X', 90,'[0 T5.y1 T5.h0]');
eslabon(m,'BRAZO',     380,'Eslabon1_Brazo.step',     'T5.E1',[0.20 0.45 0.75], ...
    '+X',-90,           '+X', 90,'[T5.L1 T5.y2-T5.y1 0]');
eslabon(m,'ANTEBRAZO', 640,'Eslabon2_Antebrazo.step', 'T5.E2',[0.90 0.55 0.15], ...
    '+X',-90,           '+Y', 90,'[T5.L2 0 0]');
eslabon(m,'EMPUNADURA',900,'Eslabon3_Empunadura.step','T5.E3',[0.25 0.60 0.35], ...
    '+Y',-90,           '',  0,'[T5.L3 0 0]');

% Articulaciones, colocadas en la postura inicial del ejercicio
nombres = {'HOMBRO','CODO','MUNECA'};
for i = 1:3
    add_block('sm_lib/Joints/Revolute Joint',[m '/' nombres{i}], ...
        'Position',[260*i-10 95 260*i+40 145], ...
        'PositionTargetSpecify','on', ...
        'PositionTargetValue',sprintf('T5.q0(%d)',i),'PositionTargetValueUnits','rad', ...
        'SensePosition','on','SenseVelocity','on');
end

% Brazo del paciente: masa puntual en el centro de agarre
add_block('sm_lib/Body Elements/Spherical Solid',[m '/PACIENTE'], ...
    'Position',[1060 95 1110 145],'Orientation','left','InertiaType','PointMass','Mass','T5.mb', ...
    'SphereRadius','0.03','GraphicDiffuseColor','[0.85 0.2 0.2]','GraphicOpacity','0.5');

% Union de la cadena
cadena = {'MUNDO','BASE','HOMBRO','BRAZO','CODO','ANTEBRAZO','MUNECA','EMPUNADURA','PACIENTE'};
for i = 1:numel(cadena)-1
    unir(m,cadena{i},cadena{i+1});
end
unir(m,'GRAVEDAD','BASE');
unir(m,'SOLVER','BASE');

set_param(m,'StopTime','T5.tfin','SolverType','Variable-step','Solver','ode15s', ...
    'MaxStep','0.005','RelTol','1e-6','AbsTol','1e-8', ...
    'PreLoadFcn',['addpath(fileparts(get_param(bdroot,''FileName''))); ' ...
                  'T5 = parametros_tarea5();']);
save_system(m,fullfile(raiz,[m '.slx']));
end

function eslabon(m,nombre,x,archivo,datos,color,giroEnt,angEnt,giroSal,angSal,posSal)
% Subsistema con el solido y los cambios de ejes hasta sus dos articulaciones.
s = [m '/' nombre];
add_block('built-in/Subsystem',s,'Position',[x 90 x+90 150]);
add_block('nesl_utility/Connection Port',[s '/B'],'Position',[20 113 50 127],'Side','Left');
add_block('nesl_utility/Connection Port',[s '/F'],'Position',[390 113 420 127], ...
    'Side','Right','Orientation','left');
transformar([s '/ENTRADA'],90,giroEnt,angEnt,'');
transformar([s '/SALIDA'],290,giroSal,angSal,posSal);
add_block('sm_lib/Body Elements/File Solid',[s '/SOLIDO'],'Position',[190 20 240 70], ...
    'ExtGeomFileName',archivo,'InertiaType','Custom', ...
    'Mass',[datos '.m'],'CenterOfMass',[datos '.cdm'], ...
    'MomentsOfInertia',[datos '.I'],'ProductsOfInertia',[datos '.P'], ...
    'GraphicDiffuseColor',mat2str(color));
unir(s,'B','ENTRADA');
unir(s,'ENTRADA','SALIDA');
unir(s,'SOLIDO','SALIDA');
unir(s,'SALIDA','F');
end

function transformar(b,x,eje,angulo,posicion)
% Bloque Rigid Transform: gira alrededor de un eje y desplaza.
add_block('sm_lib/Frames and Transforms/Rigid Transform',b,'Position',[x 100 x+40 140]);
if ~isempty(eje)
    set_param(b,'RotationMethod','StandardAxis','RotationStandardAxis',eje, ...
        'RotationAngle',num2str(angulo),'RotationAngleUnits','deg');
end
if ~isempty(posicion)
    set_param(b,'TranslationMethod','Cartesian','TranslationCartesianOffset',posicion);
end
end

function unir(m,a,b)
% Conecta la salida mecanica de a con la entrada mecanica de b.
pa = get_param([m '/' a],'PortHandles');
pb = get_param([m '/' b],'PortHandles');
if isempty(pa.RConn)
    pa.RConn = pa.LConn;
end
if isempty(pb.LConn)
    pb.LConn = pb.RConn;
end
add_line(m,pa.RConn(1),pb.LConn(1),'autorouting','smart');
end

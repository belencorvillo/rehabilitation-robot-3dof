function construir_directa()
% Crea robot_directa.slx: los motores mueven el robot. Entradas: pares y fuerza.
m = 'robot_directa';
construir_robot(m);
load_system('simulink');
load_system('fl_lib');
nombres = {'HOMBRO','CODO','MUNECA'};

% Entradas del modelo
entrada([m '/PARES'],'T5.tau_ref',[120 400 200 440]);
entrada([m '/FUERZA_PACIENTE'],'T5.F',[900 400 980 440]);

% Cada articulacion recibe el par de su motor y le devuelve la velocidad
for i = 1:3
    set_param([m '/' nombres{i}],'TorqueActuationMode','InputTorque', ...
        'VelocityTargetSpecify','on');  % parte del reposo
    x = 260*i;
    actuador([m '/MOTOR_' nombres{i}],i,[x-10 230 x+70 290]);
    pa = get_param([m '/' nombres{i}],'PortHandles');
    pm = get_param([m '/MOTOR_' nombres{i}],'PortHandles');
    add_line(m,pm.LConn(1),pa.LConn(2),'autorouting','smart');
    add_line(m,pa.RConn(3),pm.RConn(1),'autorouting','smart');
    add_line(m,'PARES/1',['MOTOR_' nombres{i} '/1'],'autorouting','smart');
end

% Fuerza externa en el centro de agarre
s = [m '/FUERZA_EN_MANO'];
add_block('built-in/Subsystem',s,'Position',[1030 390 1110 450]);
add_block('simulink/Sources/In1',[s '/F'],'Position',[20 43 50 57]);
add_block('nesl_utility/Simulink-PS Converter',[s '/CONVERTIR'], ...
    'Position',[90 40 120 60],'Unit','N');
add_block('sm_lib/Forces and Torques/External Force and Torque',[s '/FUERZA'], ...
    'Position',[170 30 210 70],'EnableForce','on','ForceResolutionFrame','World');
add_block('nesl_utility/Connection Port',[s '/mano'],'Position',[270 43 300 57], ...
    'Side','Right','Orientation','left');
add_line(s,'F/1','CONVERTIR/1');
pc = get_param([s '/CONVERTIR'],'PortHandles');
pf = get_param([s '/FUERZA'],'PortHandles');
pp = get_param([s '/mano'],'PortHandles');
add_line(s,pc.RConn(1),pf.LConn(1));
add_line(s,pf.RConn(1),pp.RConn(1));
add_line(m,'FUERZA_PACIENTE/1','FUERZA_EN_MANO/1');
ps = get_param(s,'PortHandles');
pp = get_param([m '/PACIENTE'],'PortHandles');
mano = [pp.LConn pp.RConn];
add_line(m,mano(1),ps.RConn(1),'autorouting','smart');

% Salidas del modelo: q, dq y posicion de la mano
sensores(m,nombres);
salidas = {'q','dq','mano'};
for k = 1:3
    add_block('simulink/Sinks/To Workspace',[m '/' salidas{k}], ...
        'Position',[1240 500+45*k 1310 525+45*k], ...
        'VariableName',salidas{k},'SaveFormat','Timeseries');
    add_line(m,sprintf('SENSORES/%d',k),[salidas{k} '/1'],'autorouting','smart');
end

save_system(m);
end

function entrada(s,variable,posicion)
% Senal de tres componentes leida de T5.
add_block('built-in/Subsystem',s,'Position',posicion);
add_block('simulink/Sources/From Workspace',[s '/LEER'],'Position',[30 30 150 60], ...
    'VariableName',['[T5.t ' variable ']'],'SampleTime','0');
add_block('simulink/Sinks/Out1',[s '/senal'],'Position',[210 38 240 52]);
add_line(s,'LEER/1','senal/1');
end

function actuador(s,i,posicion)
% Motor con su rotor y su reductor. Recibe el par pedido en la articulacion.
a = sprintf('T5.act(%d).',i);
add_block('built-in/Subsystem',s,'Position',posicion);
add_block('simulink/Sources/In1',[s '/pares'],'Position',[20 113 50 127]);
add_block('simulink/Signal Routing/Selector',[s '/ELEGIR'],'Position',[80 105 110 135], ...
    'InputPortWidth','3','Indices',num2str(i));
add_block('simulink/Discontinuities/Saturation',[s '/LIMITE'],'Position',[140 105 170 135], ...
    'UpperLimit',[a 'tau_sat_art_Nm'],'LowerLimit',['-' a 'tau_sat_art_Nm']);
add_block('simulink/Math Operations/Gain',[s '/1_n'],'Position',[210 105 250 135], ...
    'Gain',['1/' a 'n']);
add_block('nesl_utility/Simulink-PS Converter',[s '/CONVERTIR'], ...
    'Position',[290 110 320 130],'Unit','N*m');
add_block('simulink/Sinks/To Workspace',[s '/GUARDAR'],'Position',[210 170 280 195], ...
    'VariableName',sprintf('par%d',i),'SaveFormat','Timeseries');
add_line(s,'pares/1','ELEGIR/1');
add_line(s,'ELEGIR/1','LIMITE/1');
add_line(s,'LIMITE/1','1_n/1');
add_line(s,'1_n/1','CONVERTIR/1');
add_line(s,'LIMITE/1','GUARDAR/1','autorouting','smart');

% Motor, rotor, reductor y union con la articulacion
add_block('fl_lib/Mechanical/Mechanical Sources/Ideal Torque Source',[s '/PAR_MOTOR'], ...
    'Position',[370 90 410 130]);
add_block(sprintf('fl_lib/Mechanical/Rotational Elements/Mechanical\nRotational Reference'), ...
    [s '/CARCASA'],'Position',[440 180 470 210]);
add_block('fl_lib/Mechanical/Rotational Elements/Inertia',[s '/ROTOR'], ...
    'Position',[450 20 490 60],'inertia',[a 'I_act_kgm2']);
add_block('fl_lib/Mechanical/Mechanisms/Gear Box',[s '/REDUCTOR'], ...
    'Position',[530 50 570 90],'ratio',[a 'n']);
add_block(sprintf('fl_lib/Mechanical/Multibody Interfaces/Rotational Multibody\nInterface'), ...
    [s '/INTERFAZ'],'Position',[640 80 690 130]);
add_block('nesl_utility/Connection Port',[s '/t'],'Position',[560 233 590 247], ...
    'Side','Left','Orientation','left');
add_block('nesl_utility/Connection Port',[s '/w'],'Position',[760 88 790 102], ...
    'Side','Right','Orientation','left');
c = @(b) get_param([s '/' b],'PortHandles');
cv = c('CONVERTIR');
pm = c('PAR_MOTOR');
ca = c('CARCASA');
ro = c('ROTOR');
re = c('REDUCTOR');
in = c('INTERFAZ');
pt = c('t');
pw = c('w');
conexiones = {cv.RConn(1),pm.RConn(1); pm.RConn(2),ca.LConn(1); ...
    pm.LConn(1),re.LConn(1); ro.LConn(1),re.LConn(1); re.RConn(1),in.RConn(2); ...
    ca.LConn(1),in.LConn(2); in.LConn(1),pt.RConn(1); pw.RConn(1),in.RConn(1)};
for k = 1:size(conexiones,1)
    add_line(s,conexiones{k,:},'autorouting','smart');
end
end

function sensores(m,nombres)
% Pasa a Simulink los angulos, las velocidades y la posicion de la mano.
s = [m '/SENSORES'];
add_block('built-in/Subsystem',s,'Position',[1030 530 1110 690]);
senales = {'q','dq'};
unidades = {'rad','rad/s'};
for k = 1:2
    y = 200*(k-1);
    add_block('simulink/Signal Routing/Mux',[s '/JUNTAR_' senales{k}],'Inputs','3', ...
        'Position',[190 y+30 195 y+170]);
    add_block('simulink/Sinks/Out1',[s '/' senales{k}],'Position',[260 y+93 290 y+107]);
    add_line(s,['JUNTAR_' senales{k} '/1'],[senales{k} '/1']);
    for i = 1:3
        n = sprintf('%s%d',senales{k},i);
        medir(s,n,unidades{k},y+50*i);
        add_line(s,['PS_' n '/1'],sprintf('JUNTAR_%s/%d',senales{k},i),'autorouting','smart');
        pa = get_param([m '/' nombres{i}],'PortHandles');
        ps = get_param(s,'PortHandles');
        add_line(m,pa.RConn(k+1),ps.LConn(end),'autorouting','smart');
    end
end
add_block('sm_lib/Frames and Transforms/Transform Sensor',[m '/POSICION_MANO'], ...
    'Position',[1160 230 1210 280],'SenseXYZ','on');
pt = get_param([m '/POSICION_MANO'],'PortHandles');
pw = get_param([m '/MUNDO'],'PortHandles');
pp = get_param([m '/PACIENTE'],'PortHandles');
mano = [pp.LConn pp.RConn];
add_line(m,pw.RConn(1),pt.LConn(1),'autorouting','smart');
add_line(m,mano(1),pt.RConn(1),'autorouting','smart');
medir(s,'xyz','m',450);
add_block('simulink/Sinks/Out1',[s '/mano'],'Position',[260 443 290 457]);
add_line(s,'PS_xyz/1','mano/1');
ps = get_param(s,'PortHandles');
add_line(m,pt.RConn(2),ps.LConn(end),'autorouting','smart');
end

function medir(s,nombre,unidad,y)
% Puerto fisico de entrada con su conversion a senal de Simulink.
add_block('nesl_utility/Connection Port',[s '/' nombre '_'],'Position',[20 y-7 50 y+7], ...
    'Side','Left');
add_block('nesl_utility/PS-Simulink Converter',[s '/PS_' nombre], ...
    'Position',[90 y-10 120 y+10],'Unit',unidad);
pe = get_param([s '/' nombre '_'],'PortHandles');
pc = get_param([s '/PS_' nombre],'PortHandles');
add_line(s,pe.RConn(1),pc.LConn(1));
end
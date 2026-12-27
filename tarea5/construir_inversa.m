function construir_inversa()
% Crea robot_inversa.slx: impone la trayectoria y mide los pares y los motores.
m = 'robot_inversa';
construir_robot(m);
load_system('simulink');
nombres = {'HOMBRO','CODO','MUNECA'};

for i = 1:3
    % La articulacion recibe el movimiento y calcula el par necesario
    art = [m '/' nombres{i}];
    set_param(art,'PositionTargetSpecify','off', ...
        'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque', ...
        'SenseAcceleration','on','SenseTorqueForce','on');
    x = 260*i;
    referencia([m '/REF_' nombres{i}],i,x-140);
    motor([m '/MOTOR_' nombres{i}],i,x+60);
    pa = get_param(art,'PortHandles');
    pr = get_param([m '/REF_' nombres{i}],'PortHandles');
    pm = get_param([m '/MOTOR_' nombres{i}],'PortHandles');
    add_line(m,pr.RConn(1),pa.LConn(2),'autorouting','smart');
    for k = 1:4  % posicion, velocidad, aceleracion y par
        add_line(m,pa.RConn(k+1),pm.LConn(k),'autorouting','smart');
    end
end

% Posicion del centro de agarre respecto a la base
s = [m '/POSICION_MANO'];
add_block('sm_lib/Frames and Transforms/Transform Sensor',s, ...
    'Position',[1000 280 1050 330],'SenseXYZ','on');
ps = get_param(s,'PortHandles');
pw = get_param([m '/MUNDO'],'PortHandles');
pp = get_param([m '/PACIENTE'],'PortHandles');
mano = [pp.LConn pp.RConn];
add_line(m,pw.RConn(1),ps.LConn(1),'autorouting','smart');
add_line(m,mano(1),ps.RConn(1),'autorouting','smart');
add_block('nesl_utility/PS-Simulink Converter',[m '/PS_MANO'], ...
    'Position',[1090 310 1120 330],'Unit','m');
add_block('simulink/Sinks/To Workspace',[m '/GUARDAR_MANO'], ...
    'Position',[1150 305 1220 335],'VariableName','mano','SaveFormat','Timeseries');
pc = get_param([m '/PS_MANO'],'PortHandles');
add_line(m,ps.RConn(2),pc.LConn(1),'autorouting','smart');
add_line(m,'PS_MANO/1','GUARDAR_MANO/1');

save_system(m);
end

function referencia(s,i,x)
% Lee q, dq y ddq de la trayectoria y los convierte en senal fisica.
add_block('built-in/Subsystem',s,'Position',[x 280 x+80 330]);
add_block('nesl_utility/Simulink-PS Converter',[s '/CONVERTIR'], ...
    'Position',[220 60 260 140],'Unit','rad', ...
    'FilteringAndDerivatives','provide','UdotUserProvided','2');
senales = {'q','dq','ddq'};
for k = 1:3
    add_block('simulink/Sources/From Workspace',[s '/' senales{k}], ...
        'Position',[30 45*k-10 150 45*k+15], ...
        'VariableName',sprintf('[T5.t T5.%s(:,%d)]',senales{k},i),'SampleTime','0');
    add_line(s,[senales{k} '/1'],sprintf('CONVERTIR/%d',k),'autorouting','smart');
end
add_block('nesl_utility/Connection Port',[s '/mov'],'Position',[320 93 350 107], ...
    'Side','Right','Orientation','left');
pc = get_param([s '/CONVERTIR'],'PortHandles');
pp = get_param([s '/mov'],'PortHandles');
add_line(s,pc.RConn(1),pp.RConn(1));
end

function motor(s,i,x)
% Par, corriente y tension del motor a partir de lo medido en la articulacion.
a = sprintf('T5.act(%d).',i);
add_block('built-in/Subsystem',s,'Position',[x 400 x+90 500]);
entradas = {'q','dq','ddq','tau'};
unidades = {'rad','rad/s','rad/s^2','N*m'};
for k = 1:4
    y = 60*k;
    add_block('nesl_utility/Connection Port',[s '/' entradas{k}], ...
        'Position',[20 y-7 50 y+7],'Side','Left');
    add_block('nesl_utility/PS-Simulink Converter',[s '/PS_' entradas{k}], ...
        'Position',[80 y-10 110 y+10],'Unit',unidades{k});
    pe = get_param([s '/' entradas{k}],'PortHandles');
    pc = get_param([s '/PS_' entradas{k}],'PortHandles');
    add_line(s,pe.RConn(1),pc.LConn(1));
end

% Velocidad del motor: w = n*dq
ganancia([s '/n'],[a 'n'],[170 105 230 135]);
add_line(s,'PS_dq/1','n/1');

% Par del motor: tau_m = tau/(n*eta) + J*n*ddq
ganancia([s '/reductor'],['1/(' a 'n*' a 'eta)'],[170 225 230 255]);
ganancia([s '/inercia'],[a 'I_act_kgm2*' a 'n'],[170 165 230 195]);
suma([s '/tau_m'],[270 200 290 220]);
add_line(s,'PS_tau/1','reductor/1');
add_line(s,'PS_ddq/1','inercia/1');
add_line(s,'inercia/1','tau_m/1','autorouting','smart');
add_line(s,'reductor/1','tau_m/2','autorouting','smart');

% Corriente: I = tau_m/kT + I0*signo(w)
ganancia([s '/kT'],['1/' a 'k_T_Nm_A'],[320 195 380 225]);
add_block('simulink/Math Operations/Sign',[s '/signo'],'Position',[270 140 300 170], ...
    'ZeroCross','off');
ganancia([s '/I0'],[a 'I_0_A'],[320 140 380 170]);
suma([s '/I'],[420 175 440 195]);
add_line(s,'tau_m/1','kT/1');
add_line(s,'n/1','signo/1','autorouting','smart');
add_line(s,'signo/1','I0/1');
add_line(s,'I0/1','I/1','autorouting','smart');
add_line(s,'kT/1','I/2','autorouting','smart');

% Tension: V = R*I + kE*w
ganancia([s '/R'],[a 'R_Ohm'],[470 170 530 200]);
ganancia([s '/kE'],[a 'k_E_V_s_rad'],[470 105 530 135]);
suma([s '/V'],[570 145 590 165]);
add_line(s,'I/1','R/1');
add_line(s,'n/1','kE/1');
add_line(s,'kE/1','V/1','autorouting','smart');
add_line(s,'R/1','V/2','autorouting','smart');

% Resultados: q, dq, tau, w, tau_m, I y V
add_block('simulink/Signal Routing/Mux',[s '/JUNTAR'],'Inputs','7', ...
    'Position',[660 60 665 300]);
fuentes = {'PS_q','PS_dq','PS_tau','n','tau_m','I','V'};
for k = 1:7
    add_line(s,[fuentes{k} '/1'],sprintf('JUNTAR/%d',k),'autorouting','smart');
end
add_block('simulink/Sinks/To Workspace',[s '/GUARDAR'],'Position',[710 165 780 195], ...
    'VariableName',sprintf('art%d',i),'SaveFormat','Timeseries');
add_line(s,'JUNTAR/1','GUARDAR/1');
end

function ganancia(b,valor,posicion)
add_block('simulink/Math Operations/Gain',b,'Gain',valor,'Position',posicion);
end

function suma(b,posicion)
add_block('simulink/Math Operations/Sum',b,'Inputs','++','IconShape','rectangular', ...
    'Position',posicion);
end
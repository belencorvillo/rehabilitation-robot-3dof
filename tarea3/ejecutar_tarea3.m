function [resumen, series] = ejecutar_tarea3()
% Calcula los pares durante el ejercicio con las trayectorias del hombre y de la
% mujer, hace las comprobaciones y escribe las tablas y graficas de la memoria.
raiz = fileparts(mfilename('fullpath'));
entrada = fullfile(raiz,'..','tarea1','resultados');
salida = fullfile(raiz,'resultados');
if ~isfolder(salida)
    mkdir(salida);
end
p = parametros_tarea3();
cad = jsondecode(fileread(fullfile(raiz,'parametros.json')));
cad.componentes = p.componentes;
t1 = jsondecode(fileread(fullfile(entrada,'resumen.json')));
casos = {'hombre','mujer'};
resumen = struct('masa_carga_kg',p.mb,'hombro_m',p.S.','g_m_s2',p.g);
series = struct();
plano = [];
for k = 1:numel(casos)
    s = casos{k};
    fuente = fullfile(entrada,['referencia_' s '.csv']);
    A = readtable(fuente,'VariableNamingRule','preserve');
    assert(height(A)>2 && all(isfinite(A{:,:}),'all') && all(diff(A.tiempo_s)>0), ...
        'Datos incompletos o tiempos no crecientes.');
    assert(abs(A.tiempo_s(1))<1e-7 && abs(A.tiempo_s(end)-t1.duracion_s)<1e-3, ...
        'Duracion incompatible con el resumen de T1.');
    assert(all(abs(A.y_m)<1e-9),'La referencia requiere un eje lateral no disponible.');
    [series.(s), resumen.(s)] = evaluar(A,p,cad.componentes);
    plano = [plano; p.S(1)-A.x_m, p.S(3)+A.z_m-p.h0]; %#ok<AGROW>
end
assert(isequal(series.hombre.tiempo_s,series.mujer.tiempo_s), ...
    'Los tiempos de las referencias de la Tarea 1 son distintos.');
resumen.contraste_tarea2 = contrastar_tarea2(series.hombre, ...
    fullfile(raiz,'..','tarea2','resultados','trayectoria_articular_hombre.csv'));
resumen.sensibilidad = sensibilidad(series,raiz);
resumen.envolvente = verificar_margen(plano,p,t1.config.margen_m);
resumen.paciente = fuerza_paciente(series,p);
resumen.resistencia = secciones(p,cad);
resumen.control_fusion = cad.comprobacion_CAD;  % medido en Fusion
resumen.control_fusion = rmfield(resumen.control_fusion,'posturas');
for k = 1:numel(casos)
    s = casos{k};
    r = resumen.(s);
    fprintf('%s: %d muestras, %.6f s\n',s,r.muestras,r.duracion_s);
    fprintf('  |tau| max [N m]: %.5f %.5f %.5f\n',r.tau_pico_Nm);
    fprintf('  tau RMS [N m]: %.5f %.5f %.5f\n',r.tau_rms_Nm);
    fprintf('  error de cierre: %.2g m; diferencia Newton-Euler: %.2g N m\n', ...
        r.cierre_m,r.error_newton_euler_Nm);
    writetable(series.(s),fullfile(salida,['dinamica_' s '.csv']));
end
fid = fopen(fullfile(salida,'resumen.json'),'wt','n','UTF-8');
assert(fid~=-1,'No se pudo crear el resumen');
proteccion = onCleanup(@() fclose(fid));
fprintf(fid,'%s\n',jsonencode(resumen,'PrettyPrint',true));
clear proteccion
memoria = fullfile(raiz,'..','memoria');
for subcarpeta = {'figuras','generado'}
    ruta = fullfile(memoria,subcarpeta{1});
    if ~isfolder(ruta)
        mkdir(ruta);
    end
end
graficar(series,fullfile(memoria,'figuras','t3_pares.pdf'));
graficar_rotores(series.hombre,p,fullfile(memoria,'figuras','t3_rotores.pdf'));
escribir_cifras(fullfile(memoria,'generado','tarea3.tex'),resumen,p,cad,series,t1);
end

function [tabla, r] = evaluar(A,p,cad)
% El paciente mira al robot: su x positiva es la negativa del robot.
t = A.tiempo_s;
x = p.S(1) - A.x_m;
z = p.S(3) + A.z_m - p.h0;
c2 = (x.^2 + z.^2 - p.L1^2 - p.d3^2)/(2*p.L1*p.d3);
assert(all(abs(c2)<1),'Fuera de alcance o singularidad de codo. No se recorta la referencia.');
q2 = -acos(c2);
q1 = atan2(z,x) - atan2(p.d3*sin(q2), p.L1+p.d3*cos(q2));
q = [q1 q2 A.q3_rad];
assert(all(q>=p.qmin.' & q<=p.qmax.','all'),'Se supera un limite articular');
n = numel(t);
dq = [zeros(n,2), A.q3_vel_rad_s];
ddq = [zeros(n,2), A.q3_acel_rad_s2];
T = zeros(n,3);
Tm = T;
Tc = T;
Tg = T;
res = zeros(n,11);
matrices = zeros(n,5);  % M11, M12, M22, M33 y cond(M)
eigmin = zeros(n,1);
E = zeros(n,1);  % energia mecanica
for i = 1:n
    qi = q(i,:).';
    brazo = p.L1*[cos(qi(1));sin(qi(1))];
    distal = p.d3*[cos(qi(1)+qi(2));sin(qi(1)+qi(2))];
    xy = brazo+distal;
    J = [0 -1;1 0]*[xy,distal];
    v = [-A.vx_m_s(i); A.vz_m_s(i)];
    a = [-A.ax_m_s2(i); A.az_m_s2(i)];
    dq(i,1:2) = (J\v).';
    vi = dq(i,:).';
    Jdot_v = -brazo*vi(1)^2 - distal*(vi(1)+vi(2))^2;
    ddq(i,1:2) = (J\(a-Jdot_v)).';
    ai = ddq(i,:).';
    [pares,M,C,G] = dinamica_inversa(qi,vi,ai,p);
    T(i,:) = pares.';
    Tm(i,:) = (M*ai).';
    Tc(i,:) = (C*vi).';
    Tg(i,:) = G.';
    % Newton-Euler: par total y cada termino por separado
    cero = zeros(3,1);
    tau_NE = newton_euler(qi,vi,ai,p);
    G_NE = newton_euler(qi,cero,cero,p);
    Cv_NE = newton_euler(qi,vi,cero,p,0);
    M_NE = zeros(3);
    for k = 1:3
        M_NE(:,k) = newton_euler(qi,cero,double((1:3).'==k),p,0);
    end
    err_terminos = max([norm(G_NE-G,inf),norm(Cv_NE-C*vi,inf),norm(M_NE-M,inf)]);
    % Lo mismo en los ejes del CAD, por si hay un error al pasar los datos a DH
    [tau_CAD,vel_E,acel_E] = pares_ejes_CAD(qi,vi,ai,p,cad);
    matrices(i,:) = [M(1,1),M(1,2),M(2,2),M(3,3),cond(M)];
    eigmin(i) = min(eig(M));
    % dM/dt con paso complejo
    [~,Mpaso] = dinamica_inversa(qi+1i*1e-20*vi,vi,ai,p);
    N = imag(Mpaso)/1e-20-2*C;
    E(i) = vi.'*M*vi/2+p.g*((p.m1*p.lc1+(p.m2+p.m3+p.mb)*p.L1)*sin(qi(1)) ...
        +(p.m2*p.lc2+p.m3*p.lc3+p.mb*p.d3)*sin(qi(1)+qi(2)) ...
        -p.m3*p.r3*cos(qi(3))*cos(qi(1)+qi(2)));
    res(i,:) = [norm(xy-[x(i);z(i)]),norm(vel_E-[v(1);0;v(2)]), ...
        norm(acel_E-[a(1);0;a(2)]),norm(pares-tau_NE,inf),norm(M-M.','fro'), ...
        norm(N+N.','fro'),abs(det(J)),cond(J),norm(pares-M*ai-C*vi-G,inf), ...
        norm(pares-tau_CAD,inf),err_terminos];
end
err = max(res,[],1);
assert(all(err([1:6 9:11])<1e-8) && min(eigmin)>0,'Fallo en la verificacion dinamica.');
assert(norm(q(1,:)-q(end,:)) < 1e-6 && ...
    max(abs([dq([1 end],:),ddq([1 end],:)]),[],'all') < 1e-6, ...
    'La referencia no arranca y termina en el mismo reposo.');
% El trabajo de los motores tiene que ser la variacion de energia
trabajo = cumtrapz(t,sum(T.*dq,2));
err_energia = max(abs(trabajo-(E-E(1))));
assert(err_energia<1e-3,'El balance de energia no cierra.');
[~,idel] = max(A.x_m);
[~,iat] = min(A.x_m);
[picos,ix] = max(abs(T),[],1);
Tr = ddq.*diag(p.Mm).';  % par de los rotores
eficaz = @(X) sqrt(trapz(t,X.^2)/(t(end)-t(1)));
r = struct('muestras',n,'duracion_s',t(end)-t(1),'q_min_deg',rad2deg(min(q)), ...
    'q_max_deg',rad2deg(max(q)),'q_ini_delante_atras_deg',rad2deg(q([1 idel iat],:)), ...
    'rango_radio_J1_m',[min(hypot(x,z)) max(hypot(x,z))], ...
    'dq_pico_rad_s',max(abs(dq)),'ddq_pico_rad_s2',max(abs(ddq)), ...
    'tau_pico_Nm',picos,'t_picos_s',t(ix).', ...
    'tau_rms_Nm',eficaz(T), ...
    'tau_inicio_Nm',T(1,:),'G_pico_Nm',max(abs(Tg)), ...
    'inercia_pico_Nm',max(abs(Tm)),'Coriolis_pico_Nm',max(abs(Tc)), ...
    'potencia_pico_W',max(abs(T.*dq)),'cierre_m',err(1), ...
    'error_v_m_s',err(2),'error_a_m_s2',err(3),'error_newton_euler_Nm',err(4), ...
    'error_ejes_CAD_Nm',err(10),'error_terminos_NE',err(11), ...
    'rotor_pico_Nm',max(abs(Tr)),'tau_rotor_pico_Nm',max(abs(T+Tr)), ...
    'tau_rotor_rms_Nm',eficaz(T+Tr),'M_min',min(matrices),'M_max',max(matrices), ...
    'error_energia_J',err_energia,'energia_rango_J',max(E)-min(E), ...
    'error_simetria_M',err(5),'error_antisimetria',err(6), ...
    'det_J_xz_abs_min_m2',min(res(:,7)),'cond_J_xz_max',err(8), ...
    'autovalor_min_M_kgm2',min(eigmin),'error_suma_Nm',err(9));
tabla = array2table([t q dq ddq T Tm Tc Tg],'VariableNames', ...
    {'tiempo_s','q1_rad','q2_rad','q3_rad','dq1_rad_s','dq2_rad_s','dq3_rad_s', ...
    'ddq1_rad_s2','ddq2_rad_s2','ddq3_rad_s2','tau1_Nm','tau2_Nm','tau3_Nm', ...
    'inercia1_Nm','inercia2_Nm','inercia3_Nm','C1_Nm','C2_Nm','C3_Nm', ...
    'G1_Nm','G2_Nm','G3_Nm'});
end

function [pares,ve,ae] = pares_ejes_CAD(q,dq,ddq,p,cad)
% Suma de fuerzas y momentos de los solidos en los ejes globales del CAD.
% Aqui si se tiene en cuenta que el brazo y el antebrazo no estan en el mismo plano.
R = @(a) [cos(a) 0 -sin(a);0 1 0;sin(a) 0 cos(a)];
R1 = R(q(1));
R2 = R(sum(q(1:2)));
R3 = R2*[1 0 0;0 cos(q(3)) -sin(q(3));0 sin(q(3)) cos(q(3))];
e = [0;-1;0];
k = R2(:,1);
U = [e e k];
w1 = dq(1)*e;
w2 = (dq(1)+dq(2))*e;
w3 = w2+dq(3)*k;
a1 = ddq(1)*e;
a2 = (ddq(1)+ddq(2))*e;
a3 = a2+ddq(3)*k+dq(3)*cruz(w2,k);
acc = @(w,al,v) cruz(al,v)+cruz(w,cruz(w,v));
B = R1*[p.L1;p.y2-p.y1;0];
D = p.L2*k;
P1 = [0;p.y1;p.h0];
P2 = P1+B;
P3 = P2+D;
O = [P1 P2 P3 P3];
ac2 = acc(w1,a1,B);
ac3 = ac2 + acc(w2,a2,D);
AO = [zeros(3,1),ac2,ac3,ac3];
W = [w1,w2,w3,w3];
Al = [a1,a2,a3,a3];
A = {R1,R2,R3,R3};
E = R3*[p.L3;0;0];
ve = cruz(w1,B)+cruz(w2,D)+cruz(w3,E);
ae = ac3+acc(w3,a3,E);
paciente = struct('masa_kg',p.mb,'cdm_m',[p.L3;0;0],'I_cdm_kgm2',zeros(3));
solidos = {cad.E1,cad.E2,cad.E3,paciente};
pares = zeros(3,1);
for i = 1:4
    b = solidos{i};
    dp = A{i}*b.cdm_m(:);
    F = b.masa_kg*(AO(:,i)+acc(W(:,i),Al(:,i),dp)+[0;0;p.g]);
    I = A{i}*b.I_cdm_kgm2*A{i}.';
    H = I*Al(:,i)+cruz(W(:,i),I*W(:,i));
    for j = 1:min(3,i)
        pares(j) = pares(j)+U(:,j).'*(H+cruz(O(:,i)+dp-O(:,j),F));
    end
end
end

function u = cruz(v,w)
u = [v(2)*w(3)-v(3)*w(2); v(3)*w(1)-v(1)*w(3); v(1)*w(2)-v(2)*w(1)];
end

function env = verificar_margen(P,p,margen)
% Angulos en el borde del volumen de trabajo con margen. No hay singularidades
% dentro, asi que los extremos de q1 y q2 estan en el borde.
indices = convhull(P(:,1),P(:,2));
V = P(indices,:);
w = linspace(0,1,101).';
lados = zeros(0,2);
for i = 1:size(V,1)-1
    lados = [lados; V(i,:)+w.*(V(i+1,:)-V(i,:))]; %#ok<AGROW>
end
a = linspace(0,2*pi,721);
x = lados(:,1)+margen*cos(a);
z = lados(:,2)+margen*sin(a);
r = hypot(x,z);
c2 = (r.^2-p.L1^2-p.d3^2)/(2*p.L1*p.d3);
assert(all(abs(c2)<1,'all'),'El margen sale del alcance.');
q2 = -acos(c2);
q1 = atan2(z,x)-atan2(p.d3*sin(q2),p.L1+p.d3*cos(q2));
rango = @(A) [min(A,[],'all') max(A,[],'all')];
c1 = rango(q1);
c2 = rango(q2);
assert(c1(1)>=p.qmin(1) && c1(2)<=p.qmax(1) && c2(1)>=p.qmin(2) && c2(2)<=p.qmax(2), ...
    'El volumen de trabajo con margen no cabe en los limites.');
env = struct('margen_sagital_m',margen,'radio_J1_m',rango(r),'cota_q1_deg',rad2deg(c1), ...
    'cota_q2_deg',rad2deg(c2),'ajuste_lateral_previo_m',margen, ...
    'nota','El ajuste lateral se realiza al colocar la base o el paciente. No es un GDL activo.');
end

function c = contrastar_tarea2(S,ruta)
% Diferencia con la trayectoria articular de la Tarea 2
B = readmatrix(ruta);
A = S{:,1:10};
assert(isequal(size(B),size(A)),'La trayectoria de la Tarea 2 tiene otro tamano.');
d = max(abs(A-B),[],1);
c = struct('dif_max_q_rad',max(d(2:4)),'dif_max_dq_rad_s',max(d(5:7)), ...
    'dif_max_ddq_rad_s2',max(d(8:10)));
assert(max(d(2:10))<2e-5,'La cinematica no coincide con la Tarea 2.');
end

function T = sensibilidad(S,raiz)
% Pares para distintas masas del paciente
f = jsondecode(fileread(fullfile(raiz,'parametros.json'))).carga;
personas = [0 50 75 100];
T = struct('masa_persona_kg',personas,'masa_brazo_kg',personas*sum(f.fracciones_de_Leva), ...
    'tau_pico_Nm',zeros(4,3),'tau_rms_Nm',zeros(4,3));
for k = 1:4
    p = parametros_tarea3(T.masa_brazo_kg(k));
    for s = {'hombre','mujer'}
        A = S.(s{1}){:,1:10};
        tau = zeros(size(A,1),3);
        for i = 1:size(A,1)
            tau(i,:) = dinamica_inversa(A(i,2:4).',A(i,5:7).',A(i,8:10).',p).';
        end
        T.tau_pico_Nm(k,:) = max(T.tau_pico_Nm(k,:),max(abs(tau)));
        T.tau_rms_Nm(k,:) = max(T.tau_rms_Nm(k,:),sqrt(trapz(A(:,1),tau.^2)/A(end,1)));
    end
end
end

function s = fuerza_paciente(S,p)
% Par que anade cada motor si el paciente hace una fuerza de 10 N en el mango
F = 10;
s = struct('fuerza_N',F,'horizontal_Nm',[0 0 0],'vertical_Nm',[0 0 0], ...
    'peor_direccion_Nm',[0 0 0],'error_newton_euler_Nm',0);
for c = {'hombre','mujer'}
    Q = S.(c{1}){:,2:4};
    for i = 1:size(Q,1)
        q = Q(i,:).';
        brazo = p.L1*[cos(q(1));sin(q(1))];
        distal = p.d3*[cos(q(1)+q(2));sin(q(1)+q(2))];
        J = [[0 -1;1 0]*[brazo+distal,distal],[0;0]];
        s.horizontal_Nm = max(s.horizontal_Nm,F*abs(J(1,:)));
        s.vertical_Nm = max(s.vertical_Nm,F*abs(J(2,:)));
        s.peor_direccion_Nm = max(s.peor_direccion_Nm,F*vecnorm(J));
        if mod(i,50) == 1
            f = F*[cosd(30);sind(30)];
            cero = zeros(3,1);
            d = newton_euler(q,cero,cero,p,p.g,[f;0])-newton_euler(q,cero,cero,p)+J.'*f;
            s.error_newton_euler_Nm = max(s.error_newton_euler_Nm,norm(d,inf));
        end
    end
end
assert(s.error_newton_euler_Nm<1e-9,'La fuerza del paciente no coincide con Newton-Euler.');
end

function s = secciones(p,cad)
% Tensiones con el brazo y el antebrazo estirados en horizontal, como vigas
u = cad.cotas_mm;
E = 68.9e9;  % Pa, aluminio 6061-T6
Re = 275e6;  % Pa
R = p.L1+p.d3;
masas = [p.m1,p.m2,p.m3,p.mb];
F = masas*p.g;
brazos = [p.lc1,p.L1+p.lc2,p.L1+p.lc3,R];
Y = [p.y1,p.y2,p.y2,p.y2];
M1 = sum(F.*(brazos-u.e1_cubo_D/2000));
Mt1 = sum(F.*(Y-p.y1));
M2 = sum(F(2:4).*(brazos(2:4)-p.L1-u.e2_cubo_D/2000));
Mp = hypot(sum(F.*brazos),sum(F.*Y));
M3 = p.g*(p.mb*p.L3+p.m3*(p.lc3-p.L2));
% Escuadra: se toma el peso de la empunadura en su punto mas alejado
brazo_L = p.L3-(u.e3_brida_t+u.e3_soporte_sep)/1000;
M_L = p.g*(p.mb*brazo_L + p.m3*(brazo_L+u.e3_guarda_D/2000));
b = u.e1_ancho/1000;
h = u.e1_alto/1000;
e = u.e1_esp/1000;
I1 = (b*h^3-(b-2*e)*(h-2*e)^3)/12;
W1 = I1/(h/2);
tau1 = Mt1/(2*(b-e)*(h-e)*e);
D = u.e2_tubo_D/1000;
t = u.e2_tubo_esp/1000;
I2 = pi*(D^4-(D-2*t)^4)/64;
W2 = I2/(D/2);
Dp = u.ped_D/1000;
tp = u.ped_t/1000;
Ip = pi*(Dp^4-(Dp-2*tp)^4)/64;
Ap = pi*(Dp^2-(Dp-2*tp)^2)/4;
Np = (sum(masas)+cad.componentes.E0.masa_kg-cad.componentes.E0.solidos.Placa_base.masa_kg)*p.g;
W3 = pi*(u.e3_eje_D/1000)^3/32;
WL = (u.e3_soporte_ancho/1000)*(u.e3_soporte_t/1000)^2/6;
sigma = [hypot(M1/W1,sqrt(3)*tau1),M2/W2,Mp*(Dp/2)/Ip+Np/Ap,M3/W3,M_L/WL];
% Flecha por el peso del brazo del paciente
flecha = p.mb*p.g/(3*E)*((R^3-p.d3^3)/I1+p.d3^3/I2);
% Fuerza en el mango con la que el coeficiente de seguridad baja a 3
palancas = [R-u.e1_cubo_D/2000, p.d3-u.e2_cubo_D/2000, p.L3, brazo_L];
F_adm = (Re/3-sigma([1 2 4 5])).*[W1,W2,W3,WL]./palancas;
% Centro de masas del conjunto sobre la placa
m0 = cad.componentes.E0.masa_kg;
r0 = cad.componentes.E0.cdm_m(1:2);
cdm = (m0*r0(:)+[brazos;Y]*masas.')/(m0+sum(masas));
s = struct('caso','Eslabones horizontales, q3 neutra, solo gravedad', ...
    'secciones',{{'brazo','antebrazo','pedestal','eje','escuadra'}}, ...
    'momento_Nm',[M1,M2,Mp,M3,M_L],'torsion_brazo_Nm',Mt1, ...
    'sigma_MPa',sigma/1e6,'cociente_elastico',Re./sigma, ...
    'fuerza_adm_N',min(F_adm),'fuerza_vuelco_N', ...
    (m0+sum(masas))*p.g*(u.base_D/2000-norm(cdm))/(R-u.base_D/2000), ...
    'flecha_carga_mm',1000*flecha,'radio_cdm_mm',1000*norm(cdm), ...
    'distancia_borde_mm',u.base_D/2-1000*norm(cdm));
end

function graficar(S,destino)
f = figure('Visible','off','Units','centimeters','Position',[1 1 16.3 10.2], ...
    'Color','white','DefaultAxesFontName','Helvetica','DefaultAxesFontSize',9);
fin = onCleanup(@() close(f));
L = tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
colores = [37 125 224;244 114 48]/255;
nombres = {'Hombro','Codo','Muñeca'};
for i = 1:3
    ax = nexttile(L);
    key = sprintf('tau%d_Nm',i);
    plot(ax,S.hombre.tiempo_s,S.hombre.(key),'-','Color',colores(1,:),'LineWidth',1.35);
    hold(ax,'on');
    plot(ax,S.mujer.tiempo_s,S.mujer.(key),'--','Color',colores(2,:),'LineWidth',1.25);
    grid(ax,'on');
    ax.GridAlpha = 0.12;
    ax.Box = 'off';
    ax.YLimitMethod = 'padded';
    ax.XLim = [0,S.hombre.tiempo_s(end)];
    ax.XTick = 0:4:ax.XLim(2);
    if i == 3
        ylabel(ax,'Muñeca [N m]');
        xlabel(ax,'Tiempo [s]');
    else
        ylabel(ax,[nombres{i},' [N m]']);
        ax.XTickLabel = [];
    end
    if i == 1
        leyenda = legend(ax,{'Hombre','Mujer'},'Orientation','horizontal','Box','off');
        leyenda.Layout.Tile = 'north';
    end
end
exportgraphics(f,destino,'ContentType','vector','BackgroundColor','white');
end

function graficar_rotores(S,p,destino)
% Efecto de la inercia del rotor en el hombro
f = figure('Visible','off','Units','centimeters','Position',[1 1 16.3 8.6], ...
    'Color','white','DefaultAxesFontName','Helvetica','DefaultAxesFontSize',9);
fin = onCleanup(@() close(f));
L = tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
colores = [37 125 224;244 114 48]/255;
rotor = p.Mm(1,1)*S.ddq1_rad_s2;
datos = {[S.inercia1_Nm,rotor],[S.tau1_Nm,S.tau1_Nm+rotor]};
nombres = {{'Eslabones y paciente','Rotor'},{'Actuador ideal','Con la inercia del rotor'}};
ejes = {'Par de inercia [N m]','Par total [N m]'};
for i = 1:2
    ax = nexttile(L);
    plot(ax,S.tiempo_s,datos{i}(:,1),'-','Color',colores(1,:),'LineWidth',1.35);
    hold(ax,'on');
    plot(ax,S.tiempo_s,datos{i}(:,2),'--','Color',colores(2,:),'LineWidth',1.25);
    grid(ax,'on');
    ax.GridAlpha = 0.12;
    ax.Box = 'off';
    ax.YLimitMethod = 'padded';
    ax.XLim = [0,S.tiempo_s(end)];
    ax.XTick = 0:4:ax.XLim(2);
    ylabel(ax,ejes{i});
    legend(ax,nombres{i},'Orientation','horizontal','Box','off','Location','northoutside');
end
xlabel(ax,'Tiempo [s]');
exportgraphics(f,destino,'ContentType','vector','BackgroundColor','white');
end

function escribir_cifras(destino,r,p,cad,S,t1)
% Comandos de LaTeX con las cifras que usa la memoria
fid = fopen(destino,'wt','n','UTF-8');
assert(fid ~= -1, 'No se pudo abrir la salida LaTeX de la memoria');
fin = onCleanup(@() fclose(fid));
fprintf(fid,'%% Generado por tarea3/ejecutar_tarea3.m. No editar a mano.\n');
macro = @(nombre,valor) fprintf(fid,'\\newcommand{\\Tt%s}{%s}\n',nombre,valor);
escribir_piezas(macro,cad);
macro('Tiempo',sprintf('%.3f',r.hombre.duracion_s));
macro('Muestras',sprintf('%d',r.hombre.muestras));
macro('Montaje',sprintf('%.0f,%.0f,%.0f',1000*p.S));
macro('LargoBrazo',sprintf('%.0f',1000*p.L1));
macro('LargoTubo',sprintf('%.0f',1000*p.L2));
macro('LargoMango',sprintf('%.0f',1000*p.L3));
macro('LargoDistal',sprintf('%.0f',1000*p.d3));
macro('Altura',sprintf('%.0f',1000*p.h0));
macro('RadioMin',sprintf('%.1f',1000*r.envolvente.radio_J1_m(1)));
macro('RadioMax',sprintf('%.1f',1000*r.envolvente.radio_J1_m(2)));
macro('CotaH',sprintf('[%.1f,%.1f]',r.envolvente.cota_q1_deg));
macro('CotaC',sprintf('[%.1f,%.1f]',r.envolvente.cota_q2_deg));
macro('MasaMovil',sprintf('%.3f',p.m1+p.m2+p.m3));
macro('MasaTotal',sprintf('%.3f',cad.masa_total_sin_paciente_kg));
macro('Carga',sprintf('%.1f',p.mb));
macro('RadioMangoAbs',sprintf('%.1f',1000*abs(p.r3)));
macro('CentroMango',sprintf('%.3f',1000*p.lc3));
k = r.control_fusion;
macro('Nposturas',sprintf('%d',k.numero_posturas));
if isfield(k,'holguras_mm')
    macro('HolguraBrazo',sprintf('%.0f',k.holguras_mm.empunadura_brazo.minima));
    macro('HolguraBase',sprintf('%.0f',k.holguras_mm.empunadura_base.minima));
    macro('HolguraAntebrazo',sprintf('%.0f',k.holguras_mm.antebrazo_base.minima));
    macro('AlturaMin',sprintf('%.0f',k.altura_min_empunadura_mm));
end
macro('FuerzaAdm',sprintf('%.0f',10*floor(r.resistencia.fuerza_adm_N/10)));
macro('FuerzaVuelco',sprintf('%.0f',10*floor(r.resistencia.fuerza_vuelco_N/10)));
z = r.sensibilidad;
fs = cell(1,4);
for i = 1:4
    fs{i} = sprintf('%d & %.2f & %.1f & %.1f & %.1f & %.1f',z.masa_persona_kg(i),z.masa_brazo_kg(i), ...
        z.tau_pico_Nm(i,1),z.tau_rms_Nm(i,1),z.tau_pico_Nm(i,2),z.tau_rms_Nm(i,2));
end
fs{1} = regexprep(fs{1},'^0','Sin paciente');
macro('Sensibilidad',filas(fs));
macro('RobotSolo',sprintf('%.1f',z.tau_pico_Nm(1,1)));
macro('EnergiaRango',sprintf('%.2f',max(r.hombre.energia_rango_J,r.mujer.energia_rango_J)));
macro('Flecha',sprintf('%.2f',r.resistencia.flecha_carga_mm));
macro('MargenBase',sprintf('%.1f',r.resistencia.distancia_borde_mm));
macro('RadioBase',sprintf('%.1f',r.resistencia.radio_cdm_mm));
macro('Torsion',sprintf('%.2f',r.resistencia.torsion_brazo_Nm));

nombres = {'Base','Brazo','Antebrazo','Empuñadura'};
centros = cell(1,4);
inercias = cell(1,4);
for i = 1:4
    cuerpo = cad.componentes.(['E' num2str(i-1)]);
    centros{i} = sprintf('%s & %.4f & $%.3f$ & $%.3f$ & $%.3f$', ...
        nombres{i},cuerpo.masa_kg,1000*cuerpo.cdm_m(:));
    A = 1000*cuerpo.I_cdm_kgm2;
    inercias{i} = sprintf('%s & %.4f & %.4f & %.4f & $%.4f$ & $%.4f$ & $%.4f$', ...
        nombres{i},A(1,1),A(2,2),A(3,3),A(1,2),A(1,3),A(2,3));
end
macro('Centros',filas(centros));
macro('Tensores',filas(inercias));

ref = {'hombre','mujer'};
etiquetas = {'Hombre','Mujer'};
art = {'Hombro','Codo','Muñeca'};
pares = cell(1,6);
rangos = cell(1,3);
for i = 1:3
    rangos{i} = sprintf('%s & $[%.0f,%.0f]$ & $[%.1f,%.1f]$ & $[%.1f,%.1f]$', ...
        art{i},cad.limites_deg(i,1),cad.limites_deg(i,2),r.hombre.q_min_deg(i), ...
        r.hombre.q_max_deg(i),r.mujer.q_min_deg(i),r.mujer.q_max_deg(i));
    for k = 1:2
        a = r.(ref{k});
        if i < 3
            formato = '%s & %s & %.3f & %.3f & %.2f & %.2f';
        else
            formato = '%s & %s & %.3f & %.3f & %.4f & %.4f';
        end
        pares{2*i-2+k} = sprintf(formato,art{i},etiquetas{k},a.dq_pico_rad_s(i), ...
            a.ddq_pico_rad_s2(i),a.tau_pico_Nm(i),a.tau_rms_Nm(i));
    end
end
macro('Rangos',filas(rangos));
macro('Pares',filas(pares));
maxi = @(campo,i) max(r.hombre.(campo)(i),r.mujer.(campo)(i));
macro('PicoH',sprintf('%.1f',maxi('tau_pico_Nm',1)));
macro('PicoC',sprintf('%.1f',maxi('tau_pico_Nm',2)));
macro('PicoM',sprintf('%.3f',maxi('tau_pico_Nm',3)));
macro('PicoG',sprintf('%.1f',maxi('G_pico_Nm',1)));
macro('PicoInercia',sprintf('%.2f',maxi('inercia_pico_Nm',1)));
macro('PicoCor',sprintf('%.2f',maxi('Coriolis_pico_Nm',1)));
% Inercia de los rotores
filas_rotor = cell(1,3);
for i = 1:3
    d = 2+2*(i==3);
    filas_rotor{i} = sprintf('%s & %.0f & %.0f & %.3f & %.*f & %.*f & %.*f', ...
        art{i},p.I_rotor(i)*1e7,p.n_reductor(i),p.Mm(i,i),d,maxi('rotor_pico_Nm',i), ...
        d,maxi('tau_pico_Nm',i),d,maxi('tau_rotor_pico_Nm',i));
end
macro('Rotores',filas(filas_rotor));
macro('RotorH',sprintf('%.1f',maxi('rotor_pico_Nm',1)));
macro('PicoRotorH',sprintf('%.1f',maxi('tau_rotor_pico_Nm',1)));
macro('SubeRotorH',sprintf('%.0f',100*(maxi('tau_rotor_pico_Nm',1)/maxi('tau_pico_Nm',1)-1)));
macro('EficazRotorH',sprintf('%.1f',maxi('tau_rotor_rms_Nm',1)));
macro('EficazH',sprintf('%.1f',maxi('tau_rms_Nm',1)));
% Valores extremos de M en el ejercicio
mini = @(i) min(r.hombre.M_min(i),r.mujer.M_min(i));
terminos = {'Hombro','Acoplamiento','Codo','Muneca'};
for i = 1:4
    d = 2+2*(i==4);
    macro(['M' terminos{i} 'Min'],sprintf('%.*f',d,mini(i)));
    macro(['M' terminos{i} 'Max'],sprintf('%.*f',d,maxi('M_max',i)));
end
razon = @(x) (maxi('M_max',1)+x)/(mini(1)+x);
macro('RazonM',sprintf('%.1f',razon(0)));
macro('RazonMRotor',sprintf('%.1f',razon(p.Mm(1,1))));
% Fuerza del paciente
w = r.paciente;
macro('FuerzaHPct',sprintf('%.0f',100*w.peor_direccion_Nm(1)/maxi('tau_pico_Nm',1)));
macro('Fuerza',sprintf('%.0f',w.fuerza_N));
macro('FuerzaFilas',filas({sprintf('Horizontal & %.1f & %.1f & %.0f',w.horizontal_Nm), ...
    sprintf('Vertical & %.1f & %.1f & %.0f',w.vertical_Nm), ...
    sprintf('La más desfavorable & %.1f & %.1f & %.0f',w.peor_direccion_Nm)}));
macro('FuerzaH',sprintf('%.1f',w.peor_direccion_Nm(1)));
macro('FuerzaC',sprintf('%.1f',w.peor_direccion_Nm(2)));
macro('Reposo',sprintf('%.1f',r.hombre.tau_inicio_Nm(1)));
macro('ReposoC',sprintf('%.1f',abs(r.hombre.tau_inicio_Nm(2))));

seccion = {'Brazo, junto al cubo','Antebrazo, junto al codo','Pedestal', ...
    'Eje de la empuñadura','Escuadra inferior'};
res = cell(1,numel(seccion));
for i = 1:numel(seccion)
    res{i} = sprintf('%s & %.2f & %.2f & %.1f',seccion{i},r.resistencia.momento_Nm(i), ...
        r.resistencia.sigma_MPa(i),r.resistencia.cociente_elastico(i));
end
macro('Secciones',filas(res));

% Curvas del esquema: un ciclo, con menos puntos
for k = 1:2
    B = S.(ref{k});
    ix = find(B.tiempo_s>=t1.periodo_s & B.tiempo_s<=2*t1.periodo_s);
    ix = unique([ix(1:12:end);ix(end)]);
    x = p.L1*cos(B.q1_rad(ix))+p.d3*cos(B.q1_rad(ix)+B.q2_rad(ix));
    z = p.h0+p.L1*sin(B.q1_rad(ix))+p.d3*sin(B.q1_rad(ix)+B.q2_rad(ix));
    macro(['Curva' etiquetas{k}],sprintf('(%.5f,%.5f)',[x z].'));
end
q0 = r.hombre.q_ini_delante_atras_deg(1,:);
J = [0,p.h0]+p.L1*[cosd(q0(1)),sind(q0(1))];
P = J+p.d3*[cosd(sum(q0(1:2))),sind(sum(q0(1:2)))];
macro('Base',sprintf('(0,%.5f)',p.h0));
macro('Codo',sprintf('(%.5f,%.5f)',J));
macro('Mano',sprintf('(%.5f,%.5f)',P));
macro('Paciente',sprintf('(%.5f,%.5f)',p.S([1 3])));
macro('AnguloBrazo',sprintf('%.3f',q0(1)));
macro('AnguloTubo',sprintf('%.3f',sum(q0(1:2))));
end

function escribir_piezas(macro,cad)
% Tabla de piezas, sin los motores
u = cad.cotas_mm;
e = cad.componentes;
base = e.E0.solidos;
brazo = e.E1.solidos;
antebrazo = e.E2.solidos;
mango = e.E3.solidos;
partes = [base.Placa_base,base.Pedestal,brazo.Estructura_E1, ...
          antebrazo.Estructura_E2,mango.Nucleo_E3,mango.Empunadura];
accionamientos = [base.Actuador_q1,brazo.Actuador_q2,antebrazo.Actuador_q3];
masas = [partes.masa_kg];
motores = [accionamientos.masa_kg];
solidos = [partes,accionamientos];
masa_volumen = [solidos.volumen_m3].*[solidos.densidad_kg_m3];
assert(max(abs(masa_volumen - [solidos.masa_kg])) < 1e-7, ...
    'Las masas de los solidos no coinciden con la densidad por el volumen.');
masa_placa = pi*(u.base_D/2000)^2*(u.base_t/1000)*base.Placa_base.densidad_kg_m3;
assert(abs(masa_placa-masas(1)) < 1e-6, 'Revisar la geometria de la placa circular.');
por_conjunto = [sum(masas(1:2)),masas(3),masas(4),sum(masas(5:6))] + [motores,0];
por_cad = [e.E0.masa_kg,e.E1.masa_kg,e.E2.masa_kg,e.E3.masa_kg];
assert(max(abs(por_conjunto-por_cad)) < 1e-7 && ...
       abs(sum(por_conjunto)-cad.masa_total_sin_paciente_kg) < 1e-7, ...
       'Revisar el reparto de masas entre los cuatro componentes.');

% Dimensiones en mm
cil = @(d,l) sprintf('$\\varnothing\\,%g\\times%g$',d,l);
perfil = @(b,h,t) sprintf('$%g\\times%g\\times%g$',b,h,t);
nombres = {'Placa circular','Pedestal y alojamiento','Brazo y cubos', ...
           'Antebrazo y cubos','Núcleo y escuadra','Revestimiento del mango'};
cotas = {cil(u.base_D,u.base_t), ...
         ['Tubo ' cil(u.ped_D,u.ped_t) '; casquillo ' cil(u.ped_casq_D,u.ped_casq_t)], ...
         ['Perfil ' perfil(u.e1_ancho,u.e1_alto,u.e1_esp)], ...
         ['Tubo ' cil(u.e2_tubo_D,u.e2_tubo_esp)], ...
         ['Brida ' cil(u.e3_brida_D,u.e3_brida_t) '; escuadra ' ...
          sprintf('$%g\\times%g$',u.e3_soporte_ancho,u.e3_soporte_t)], ...
         cil(u.e3_mango_D,u.e3_mango_L)};
lineas = cell(1,numel(partes));
for i = 1:numel(partes)
    mat = strrep(partes(i).material,'Aluminio 6061','Al 6061');
    lineas{i} = sprintf('%s & %s & %s & %.3f',nombres{i},cotas{i},mat,masas(i));
end
macro('Piezas',filas(lineas));
macro('MasaPiezas',sprintf('%.3f',sum(masas)));
macro('MasaMotores',sprintf('%.3f',sum(motores)));
macro('MasaPlaca',sprintf('%.3f',masa_placa));
macro('EspesorPlaca',sprintf('%g',u.base_t));
macro('DiametroPlaca',sprintf('%g',u.base_D));
macro('DiametroEje',sprintf('%g',u.e3_eje_D));
macro('DensAcero',sprintf('%g',base.Placa_base.densidad_kg_m3));
macro('DensAl',sprintf('%g',brazo.Estructura_E1.densidad_kg_m3));
macro('DensCaucho',sprintf('%g',mango.Empunadura.densidad_kg_m3));
macro('MotorH',sprintf('%.3f',motores(1)));
macro('MotorC',sprintf('%.3f',motores(2)));
macro('MotorM',sprintf('%.3f',motores(3)));
end

function cadena = filas(x)
% strjoin interpreta las barras de LaTeX, por eso se concatena a mano
cadena = x{1};
for i = 2:numel(x)
    cadena = [cadena ' \\' newline '    ' x{i}]; %#ok<AGROW>
end
end

function p = parametros_tarea3(masa_equivalente_kg)
% Datos del robot para el modelo dinamico, en SI. Se leen de parametros.json.
% Se puede dar otra masa para el brazo del paciente; con 0, el robot va sin paciente.
carpeta = fileparts(mfilename('fullpath'));
a = jsondecode(fileread(fullfile(carpeta,'parametros.json')));
u = a.cotas_mm;
p.L1 = u.L1/1000;
p.L2 = u.L2/1000;
p.L3 = u.L3/1000;
p.d3 = p.L2 + p.L3;
p.a3 = u.a3/1000;
p.h0 = u.h0/1000;
p.g = a.carga.g_m_s2;
p.S = a.montaje.hombro_paciente_m(:);
p.y1 = a.montaje.y_E1_m;
p.y2 = a.montaje.y_E2_m;
p.qmin = deg2rad(a.limites_deg(:,1));
p.qmax = deg2rad(a.limites_deg(:,2));
p.signoFusion = a.signo_Fusion(:);
if nargin == 0
    masa_equivalente_kg = a.carga.masa_equivalente_kg;
end
validateattributes(masa_equivalente_kg,{'numeric'},{'real','scalar','finite','nonnegative'});
p.mb = double(masa_equivalente_kg);
% Giro de los ejes del CAD a los ejes DH
R1 = [1 0 0; 0 0 1; 0 -1 0];
R23 = [0 0 -1; 0 1 0; 1 0 0];
% Los valores nulos por simetria salen de Fusion con error de redondeo
for c = {'E0','E1','E2','E3'}
    r = a.componentes.(c{1}).cdm_m;
    A = a.componentes.(c{1}).I_cdm_kgm2;
    r(abs(r)<1e-7) = 0;
    A(abs(A)<1e-8) = 0;
    a.componentes.(c{1}).cdm_m = r;
    a.componentes.(c{1}).I_cdm_kgm2 = A;
end
p.componentes = a.componentes;
e = a.componentes;
p.m1 = e.E1.masa_kg;
p.m2 = e.E2.masa_kg;
p.m3 = e.E3.masa_kg;
p.lc1 = e.E1.cdm_m(1);
p.lc2 = e.E2.cdm_m(1);
p.lc3 = p.L2 + e.E3.cdm_m(1);  % desde el codo
p.r3 = -e.E3.cdm_m(3);
p.I1 = R1*e.E1.I_cdm_kgm2*R1.';
p.I2 = R23*e.E2.I_cdm_kgm2*R23.';
p.I3 = R23*e.E3.I_cdm_kgm2*R23.';
p.I1xx = p.I1(1,1);
p.I1yy = p.I1(2,2);
p.I1zz = p.I1(3,3);
p.I2xx = p.I2(1,1);
p.I2yy = p.I2(2,2);
p.I2zz = p.I2(3,3);
p.I3xx = p.I3(1,1);
p.I3yy = p.I3(2,2);
p.I3zz = p.I3(3,3);
p.I3xz = p.I3(1,3);
% Motores de referencia. La inercia del rotor es la del catalogo de maxon (500267,
% 647694 y 402687) y las reducciones son supuestas. dinamica_inversa no los usa.
p.I_rotor = [5060; 810; 181]*1e-7;  % kg m^2
p.n_reductor = [100; 100; 50];
p.Mm = diag(p.I_rotor.*p.n_reductor.^2);
assert(all(p.qmin < p.qmax) && p.a3 == 0 && abs(p.y2-p.S(2)) < 1e-9, ...
    'La referencia plana exige un mango centrado y la alineacion lateral del paciente.');
assert(all([e.E1.cdm_m(2:3);e.E2.cdm_m(2:3);e.E3.cdm_m(2)] == 0), ...
    'Los centros no cumplen las simetrias del modelo reducido.');
for k = 1:3
    A = p.(['I',num2str(k)]);
    assert(norm(A-A.','fro') < 1e-12 && min(eig(A)) > 0,'Tensor central no valido.');
end
assert(norm(p.I1-diag(diag(p.I1)),'fro') < 1e-10 && ...
       norm(p.I2-diag(diag(p.I2)),'fro') < 1e-10 && ...
       norm(p.I3(2,[1 3])) < 1e-10, 'Revisar simetrias de los tensores.');
end

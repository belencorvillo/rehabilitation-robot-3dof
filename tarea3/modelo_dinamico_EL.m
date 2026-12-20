function [Mc, Cc, Gc] = modelo_dinamico_EL()
% Modelo dinamico del robot por Euler-Lagrange, en simbolico.
% El procedimiento es el de la practica 4. Al final se compara el resultado con
% dinamica_inversa.m y con newton_euler.m.


%% Variables simbolicas
syms q1 q2 q3 dq1 dq2 dq3 ddq1 ddq2 ddq3 real
syms L1 d3 lc1 lc2 lc3 g m1 m2 m3 mb positive
syms r3 real
syms I1xx I1yy I1zz I2xx I2yy I2zz I3xx I3yy I3zz positive
syms I3xz real

q   = [q1; q2; q3];
dq  = [dq1; dq2; dq3];
ddq = [ddq1; ddq2; ddq3];

%% Cinematica
% x0 apunta hacia el paciente, y0 hacia arriba y z0 es el eje del hombro.
% El sistema 3 esta en el centro de agarre.
% theta, d, a, alpha
DH_param = [q1,            0,  L1,  0;
            q2-sym(pi)/2,  0,  0,  -sym(pi)/2;
            q3,            d3, 0,   0];
T_DH = @(theta, d, a, alpha) [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
                              sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
                              0,           sin(alpha),             cos(alpha),            d;
                              0,           0,                      0,                     1];
A0 = cell(1,3);
T0 = sym(eye(4));
for i = 1:3
    T0 = simplify(T0*T_DH(DH_param(i,1), DH_param(i,2), DH_param(i,3), DH_param(i,4)));
    A0{i} = T0;
end
% Ejes de giro
z = {sym([0;0;1]), A0{1}(1:3,3), A0{2}(1:3,3)};
o = {sym([0;0;0]), A0{1}(1:3,4), A0{2}(1:3,4)};

%% Energia cinetica
% El cuarto cuerpo es el brazo del paciente, una masa puntual en el centro de agarre.
% r3 e I3xz aparecen por la escuadra de la empunadura.
masa    = {m1, m2, m3, mb};
eslabon = [1, 2, 3, 3];
rc = {[lc1-L1;0;0], [0;0;lc2], [r3;0;lc3-d3], [0;0;0]};
I  = {diag([I1xx, I1yy, I1zz]), diag([I2xx, I2yy, I2zz]), ...
      [I3xx, 0, I3xz; 0, I3yy, 0; I3xz, 0, I3zz], sym(zeros(3))};
pc = cell(1,4);
T  = sym(0);
for k = 1:4
    i = eslabon(k);
    R = A0{i}(1:3,1:3);
    pc{k} = simplify(A0{i}(1:3,4) + R*rc{k});  % centro de masas
    Jp = sym(zeros(3));
    Jo = sym(zeros(3));
    for j = 1:i
        Jp(:,j) = cross(z{j}, pc{k}-o{j});
        Jo(:,j) = z{j};
    end
    assert(all(all(simplify(Jp-jacobian(pc{k},q)) == 0)), 'Jacobiano geometrico incorrecto');
    T = T + masa{k}*dq.'*(Jp.'*Jp)*dq/2 + dq.'*Jo.'*R*I{k}*R.'*Jo*dq/2;
end
T = simplify(T);

%% Energia potencial
g0 = [0; -g; 0];
U = sym(0);
for k = 1:4
    U = U - masa{k}*g0.'*pc{k};
end
U = simplify(U);

%% Matrices M, C y G
% T = dq'*M*dq/2
M = simplify(hessian(T, dq));

% Simbolos de Christoffel
C = sym(zeros(3));
for i = 1:3
    for j = 1:3
        for k = 1:3
            c_ijk = (diff(M(i,j), q(k)) + diff(M(i,k), q(j)) - diff(M(j,k), q(i)))/2;
            C(i,j) = C(i,j) + c_ijk*dq(k);
        end
    end
end
C = simplify(C);

G = simplify(jacobian(U, q).');

tau = M*ddq + C*dq + G;

%% Comprobacion con las ecuaciones de Lagrange
Lag    = T - U;
dLddq  = jacobian(Lag, dq).';
tau_EL = jacobian(dLddq, q)*dq + jacobian(dLddq, dq)*ddq - jacobian(Lag, q).';
assert(all(simplify(tau_EL - tau) == 0), 'El modelo no coincide con las ecuaciones de Lagrange');

% M tiene que ser simetrica y dM/dt - 2C, antisimetrica
assert(all(all(simplify(M - M.') == 0)), 'M no es simetrica');
dM = sym(zeros(3));
for k = 1:3
    dM = dM + diff(M, q(k))*dq(k);
end
N = simplify(dM - 2*C);
assert(all(all(simplify(N + N.') == 0)), 'dM/dt - 2C no es antisimetrica');
disp('OK: tau = M*ddq + C*dq + G coincide con Lagrange; M simetrica; dM/dt - 2C antisimetrica.');

%% Forma compacta, la que se usa en dinamica_inversa.m
a1    = I1zz + m1*lc1^2 + (m2 + m3 + mb)*L1^2;
a2    = I2yy + m2*lc2^2 + m3*lc3^2 + mb*d3^2;
h     = m2*lc2 + m3*lc3 + mb*d3;
rho   = m3*r3;
Jr    = m3*r3^2;
pxz   = m3*lc3*r3 - I3xz;
kd    = I3xx - I3yy - Jr;
j3    = I3yy + Jr + kd*sin(q3)^2;
b     = L1*(h*cos(q2) + rho*cos(q3)*sin(q2));
beta  = L1*(h*sin(q2) - rho*cos(q2)*cos(q3));
gam   = -L1*rho*sin(q2)*sin(q3);
kappa = kd*sin(2*q3);
dq12  = dq1 + dq2;

Mc = [a1 + a2 + j3 + 2*b,           a2 + j3 + b,   (pxz + L1*rho*cos(q2))*sin(q3);
      a2 + j3 + b,                  a2 + j3,       pxz*sin(q3);
      (pxz + L1*rho*cos(q2))*sin(q3), pxz*sin(q3), I3zz + Jr];
Cc = [-beta*dq2 + (gam + kappa/2)*dq3, -beta*dq12 + (gam + kappa/2)*dq3, (gam + kappa/2)*dq12 + (pxz + L1*rho*cos(q2))*cos(q3)*dq3;
       beta*dq1 + kappa*dq3/2,          kappa*dq3/2,                      kappa*dq12/2 + pxz*cos(q3)*dq3;
      -(gam + kappa/2)*dq1 - kappa*dq2/2, -kappa*dq12/2,                  0];
Gc = g*[(m1*lc1 + (m2 + m3 + mb)*L1)*cos(q1) + h*cos(q1 + q2) + rho*cos(q3)*sin(q1 + q2);
        h*cos(q1 + q2) + rho*cos(q3)*sin(q1 + q2);
        rho*sin(q3)*cos(q1 + q2)];

assert(all(all(simplify(M - Mc) == 0)), 'M no coincide con la forma cerrada');
assert(all(all(simplify(C - Cc) == 0)), 'C no coincide con la forma cerrada');
assert(all(simplify(G - Gc) == 0), 'G no coincide con la forma cerrada');
disp('OK: la forma cerrada compacta coincide con la derivacion simbolica.');

%% Comparacion con Newton-Euler (practica 5)
ps = struct('L1',L1,'d3',d3,'lc1',lc1,'lc2',lc2,'lc3',lc3,'r3',r3, ...
    'm1',m1,'m2',m2,'m3',m3,'mb',mb);
ps.I1 = I{1};
ps.I2 = I{2};
ps.I3 = I{3};
assert(all(simplify(expand(newton_euler(q, dq, ddq, ps, g) - tau)) == 0), ...
    'Newton-Euler y Euler-Lagrange no coinciden');
disp('OK: Newton-Euler recursivo coincide de forma exacta con Euler-Lagrange.');

%% Comparacion numerica con dinamica_inversa.m
p = parametros_tarea3();
simbolos = [L1 d3 lc1 lc2 lc3 r3 g m1 m2 m3 mb I1xx I1yy I1zz I2xx I2yy I2zz I3xx I3yy I3zz I3xz];
valores  = [p.L1 p.d3 p.lc1 p.lc2 p.lc3 p.r3 p.g p.m1 p.m2 p.m3 p.mb ...
            p.I1xx p.I1yy p.I1zz p.I2xx p.I2yy p.I2zz p.I3xx p.I3yy p.I3zz p.I3xz];
fn = matlabFunction(subs([Mc, Cc, Gc], simbolos, valores), 'Vars', {q, dq});
for signo = [-1 1]
    qi = [1.3; -1.8; signo*0.64];
    vi = [0.37; -0.46; signo*0.72];
    [~,Mi,Ci,Gi] = dinamica_inversa(qi,vi,zeros(3,1),p);
    assert(norm(fn(qi,vi)-[Mi,Ci,Gi],'fro') < 1e-9, 'Diferencia con la implementacion numerica');
end
disp('OK: M, C y G simbolicas concuerdan con dinamica_inversa.');
end

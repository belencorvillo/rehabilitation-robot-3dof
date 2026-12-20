function [tau, M, C, G] = dinamica_inversa(q, dq, ddq, p)
% Pares de los motores [N m] y matrices M, C y G del modelo de Euler-Lagrange.
% q, dq y ddq en rad, rad/s y rad/s^2, en el orden hombro, codo y muneca.
% Las expresiones salen de modelo_dinamico_EL.m.
%
% q1 = 0 con el brazo horizontal hacia el paciente; q1 y q2 crecen hacia arriba.

if nargin < 4
    p = parametros_tarea3();
end
q = q(:);
dq = dq(:);
ddq = ddq(:);

c2 = cos(q(2));
s2 = sin(q(2));
c3 = cos(q(3));
s3 = sin(q(3));
c12 = cos(q(1) + q(2));
s12 = sin(q(1) + q(2));
dq12 = dq(1) + dq(2);

% Constantes del robot
a1  = p.I1zz + p.m1*p.lc1^2 + (p.m2 + p.m3 + p.mb)*p.L1^2;
a2  = p.I2yy + p.m2*p.lc2^2 + p.m3*p.lc3^2 + p.mb*p.d3^2;
h   = p.m2*p.lc2 + p.m3*p.lc3 + p.mb*p.d3;
rho = p.m3*p.r3 + p.mb*p.a3;
Jr  = p.m3*p.r3^2 + p.mb*p.a3^2;
pxz = p.m3*p.lc3*p.r3 + p.mb*p.d3*p.a3 - p.I3xz;
kd  = p.I3xx - p.I3yy - Jr;

% Terminos que dependen de la postura
j3    = p.I3yy + Jr + kd*s3^2;
b     = p.L1*(h*c2 + rho*c3*s2);
beta  = p.L1*(h*s2 - rho*c2*c3);
gam   = -p.L1*rho*s2*s3;
kappa = kd*sin(2*q(3));
m13   = (pxz + p.L1*rho*c2)*s3;
m23   = pxz*s3;

M = [a1 + a2 + j3 + 2*b,  a2 + j3 + b,  m13;
     a2 + j3 + b,         a2 + j3,      m23;
     m13,                 m23,          p.I3zz + Jr];

C = [-beta*dq(2) + (gam + kappa/2)*dq(3),      -beta*dq12 + (gam + kappa/2)*dq(3),  (gam + kappa/2)*dq12 + (pxz + p.L1*rho*c2)*c3*dq(3);
      beta*dq(1) + kappa*dq(3)/2,               kappa*dq(3)/2,                      kappa*dq12/2 + pxz*c3*dq(3);
     -(gam + kappa/2)*dq(1) - kappa*dq(2)/2,   -kappa*dq12/2,                       0];

G = p.g*[(p.m1*p.lc1 + (p.m2 + p.m3 + p.mb)*p.L1)*cos(q(1)) + h*c12 + rho*c3*s12;
         h*c12 + rho*c3*s12;
         rho*s3*c12];

tau = M*ddq + C*dq + G;
end

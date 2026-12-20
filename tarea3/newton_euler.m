function tau = newton_euler(q, dq, ddq, p, g, Fp)
% Pares articulares con el algoritmo recursivo de Newton-Euler.
% g es la gravedad (por defecto, p.g) y Fp, la fuerza que hace el paciente en el
% mango, en los ejes de la base del modelo DH (por defecto, nula).
%
% Con dq = ddq = 0 se obtiene G. Con g = 0 y ddq = 0, C*dq. Con g = 0, dq = 0 y
% una sola aceleracion igual a 1, la columna correspondiente de M.
if nargin < 5
    g = p.g;
end
if nargin < 6
    Fp = zeros(3,1);
end
z0 = [0;0;1];
mediapi = pi/2;
if isa(q,'sym')
    mediapi = sym(pi)/2;
end

% theta, d, a, alpha
DH = {q(1), 0, p.L1, 0; q(2)-mediapi, 0, 0, -mediapi; q(3), p.d3, 0, 0};
m = {p.m1, p.m2, p.m3};
I = {p.I1, p.I2, p.I3};
r = {[p.L1;0;0], [0;0;0], [0;0;p.d3]};      % del origen i-1 al i
rc = {[p.lc1-p.L1;0;0], [0;0;p.lc2], [p.r3;0;p.lc3-p.d3]};  % del origen i al CdM

% De la base a la empunadura: velocidades y aceleraciones
w = [0;0;0];
wd = [0;0;0];
pdd = [0;g;0];   % la gravedad entra como aceleracion de la base
R = cell(1,3);
W = cell(1,3);
Wd = cell(1,3);
Pc = cell(1,3);
R0 = eye(3);
for i = 1:3
    [th,al] = DH{i,[1 4]};
    R{i} = [cos(th), -sin(th)*cos(al),  sin(th)*sin(al);
            sin(th),  cos(th)*cos(al), -cos(th)*sin(al);
            0,        sin(al),          cos(al)];
    R0 = R0*R{i};
    wd = R{i}.'*(wd + ddq(i)*z0 + dq(i)*cruz(w,z0));
    w = R{i}.'*(w + dq(i)*z0);
    pdd = R{i}.'*pdd + cruz(wd,r{i}) + cruz(w,cruz(w,r{i}));
    Pc{i} = pdd + cruz(wd,rc{i}) + cruz(w,cruz(w,rc{i}));
    W{i} = w;
    Wd{i} = wd;
end

% De la empunadura a la base: fuerzas y momentos
f = p.mb*pdd - R0.'*Fp;
mu = [0;0;0];
Rs = eye(3);
pares = cell(3,1);
for i = 3:-1:1
    fs = Rs*f;
    f = fs + m{i}*Pc{i};
    mu = -cruz(f,r{i}+rc{i}) + Rs*mu + cruz(fs,rc{i}) + I{i}*Wd{i} + cruz(W{i},I{i}*W{i});
    pares{i} = mu.'*(R{i}.'*z0);
    Rs = R{i};
end
tau = [pares{1}; pares{2}; pares{3}];
end

function u = cruz(v,w)
u = [v(2)*w(3)-v(3)*w(2); v(3)*w(1)-v(1)*w(3); v(1)*w(2)-v(2)*w(1)];
end

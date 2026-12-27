function res = ejecutar_inversa()
% Simula las trayectorias del hombre y de la mujer con el movimiento impuesto y
% compara los pares con la Tarea 3 y los motores con la Tarea 4.
raiz = fileparts(mfilename('fullpath'));
addpath(raiz);
m = 'robot_inversa';
if ~isfile(fullfile(raiz,[m '.slx']))
    construir_inversa();
end
load_system(m);
nombres = {'Hombro','Codo','Muneca'};
for caso = {'hombre','mujer'}
    c = caso{1};
    T5 = parametros_tarea5(c);
    assignin('base','T5',T5);
    sal = sim(m,'ReturnWorkspaceOutputs','on');
    A4 = readtable(fullfile(raiz,'..','tarea4','resultados',['actuadores_' c '.csv']));
    r = struct('t',T5.t);
    fprintf('\n%s\n%-8s %10s %10s %12s %8s %8s %8s %12s\n',upper(c),'', ...
        'tau [Nm]','Tarea 3','dif. [Nm]','tau_m','I [A]','V [V]','dif. tau_m');
    for i = 1:3
        X = muestrear(sal.get(sprintf('art%d',i)),T5.t);
        r.q(:,i)     = X(:,1);
        r.tau(:,i)   = X(:,3);
        r.w_m(:,i)   = X(:,4);
        r.tau_m(:,i) = X(:,5);
        r.I_m(:,i)   = X(:,6);
        r.V_m(:,i)   = X(:,7);
        dif3 = max(abs(r.tau(:,i)-T5.tau3(:,i)));
        dif4 = max(abs(r.tau_m(:,i)-A4.(sprintf('tau_m%d_Nm',i))));
        fprintf('%-8s %10.3f %10.3f %12.1e %8.3f %8.2f %8.2f %12.1e\n',nombres{i}, ...
            max(abs(r.tau(:,i))),max(abs(T5.tau3(:,i))),dif3, ...
            max(abs(r.tau_m(:,i))),max(abs(r.I_m(:,i))),max(abs(r.V_m(:,i))),dif4);
        assert(dif3 < 1e-2,'Los pares no coinciden con la Tarea 3.');
        assert(dif4 < 1e-3,'El par del motor no coincide con la Tarea 4.');
    end

    % Posicion de la mano: Simscape frente a la cinematica directa
    r.mano = muestrear(sal.get('mano'),T5.t);
    a = T5.q(:,1);
    b = T5.q(:,1)+T5.q(:,2);
    L = T5.L2+T5.L3;
    mano = [T5.L1*cos(a)+L*cos(b), T5.y2*ones(size(a)), T5.h0+T5.L1*sin(a)+L*sin(b)];
    dif = max(vecnorm(r.mano-mano,2,2));
    fprintf('Diferencia maxima en la posicion de la mano: %.1e m\n',dif);
    assert(dif < 1e-4,'La mano no sigue la trayectoria.');
    res.(c) = r;
end
end

function X = muestrear(serie,t)
% Lleva un resultado de Simulink a los instantes de la trayectoria.
X = squeeze(serie.Data);
if size(X,1) ~= numel(serie.Time)
    X = X.';
end
[tu,k] = unique(serie.Time,'last');
X = interp1(tu,X(k,:),t,'linear','extrap');
end
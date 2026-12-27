function resumen = resultados_tarea5()
% Lanza las dos simulaciones, comprueba el paso del solver y guarda series y graficas.
raiz = fileparts(mfilename('fullpath'));
addpath(raiz);
salida = fullfile(raiz,'resultados');
figuras = fullfile(raiz,'..','memoria','figuras');
if ~isfolder(salida)
    mkdir(salida);
end
inv = ejecutar_inversa();
directa = ejecutar_directa();

% Repite la dinamica inversa del hombre con la mitad de paso
T5 = parametros_tarea5('hombre');
assignin('base','T5',T5);
pasos = [0.005 0.0025];
pares = cell(1,2);
for k = 1:2
    sal = sim('robot_inversa','MaxStep',num2str(pasos(k)),'ReturnWorkspaceOutputs','on');
    for i = 1:3
        serie = sal.get(sprintf('art%d',i));
        [tu,j] = unique(serie.Time,'last');
        pares{k}(:,i) = interp1(tu,serie.Data(j,3),T5.t,'linear','extrap');
    end
end
cambio = max(abs(pares{1}-pares{2}),[],'all');
fprintf('\nCambio de los pares con la mitad de paso: %.1e N m\n',cambio);
assert(cambio < 1e-2,'El resultado depende del paso del solver.');

% Series y resumen
resumen = struct('paso_max_s',pasos(1),'cambio_medio_paso_Nm',cambio);
for caso = {'hombre','mujer'}
    c = caso{1};
    r = inv.(c);
    D = parametros_tarea5(c);
    tabla = array2table([r.t r.q r.tau r.w_m r.tau_m r.I_m r.V_m r.mano], ...
        'VariableNames',{'tiempo_s','q1_rad','q2_rad','q3_rad', ...
        'tau1_Nm','tau2_Nm','tau3_Nm','w_m1_rad_s','w_m2_rad_s','w_m3_rad_s', ...
        'tau_m1_Nm','tau_m2_Nm','tau_m3_Nm','I_m1_A','I_m2_A','I_m3_A', ...
        'V_m1_V','V_m2_V','V_m3_V','x_m','y_m','z_m'});
    writetable(tabla,fullfile(salida,['simscape_' c '.csv']));
    s = struct();
    s.par_max_Nm = max(abs(r.tau));
    s.dif_tarea3_Nm = max(abs(r.tau-D.tau3));
    s.par_motor_max_Nm = max(abs(r.tau_m));
    s.corriente_max_A = max(abs(r.I_m));
    s.corriente_eficaz_A = sqrt(trapz(r.t,r.I_m.^2)/r.t(end));
    s.tension_max_V = max(abs(r.V_m));
    resumen.(c) = s;
end
L = directa.lazo_abierto;
resumen.fuerza_dif_deg = directa.fuerza.dif_deg;
resumen.sin_control_t_1deg_s = L.t(find(L.error_deg > 1,1));
resumen.sin_control_t_30deg_s = L.t(find(L.error_deg > 30,1));
fid = fopen(fullfile(salida,'resumen.json'),'wt','n','UTF-8');
fprintf(fid,'%s\n',jsonencode(resumen,'PrettyPrint',true));
fclose(fid);

grafica_pares(inv,fullfile(figuras,'t5_pares.pdf'));
grafica_motores(inv.hombre,T5,fullfile(figuras,'t5_motores.pdf'));
grafica_directa(L,T5,fullfile(figuras,'t5_directa.pdf'));
end

function grafica_pares(inv,archivo)
% Pares de Simscape y de las ecuaciones de la Tarea 3.
f = figure('Visible','off','Color','w','Units','centimeters','Position',[2 2 17 15]);
tl = tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
nombres = {'Hombro','Codo','Muñeca'};
casos = {'hombre','mujer'};
colores = [37 125 224; 244 114 48]/255;
for i = 1:3
    ax = nexttile(tl);
    hold(ax,'on');
    for k = 1:2
        r = inv.(casos{k});
        D = parametros_tarea5(casos{k});
        plot(ax,r.t,r.tau(:,i),'Color',colores(k,:),'LineWidth',1.6, ...
            'DisplayName',['Simscape, ' casos{k}]);
        h = plot(ax,D.t,D.tau3(:,i),'k:','LineWidth',1,'DisplayName','Euler–Lagrange');
        if k == 1
            h.HandleVisibility = 'off';
        end
    end
    formato(ax,[nombres{i} ' [N m]'],r.t(end));
    if i == 1
        legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
    end
end
xlabel(ax,'Tiempo [s]');
exportgraphics(f,archivo,'ContentType','vector');
close(f);
end

function grafica_motores(r,T5,archivo)
% Corriente y tension de los tres motores, con la corriente nominal de cada uno.
f = figure('Visible','off','Color','w','Units','centimeters','Position',[2 2 17 12]);
tl = tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
nombres = {'Hombro','Codo','Muñeca'};
colores = [37 125 224; 244 114 48; 60 160 90]/255;
datos = {abs(r.I_m),abs(r.V_m)};
titulos = {'Corriente [A]','Tensión [V]'};
for k = 1:2
    ax = nexttile(tl);
    hold(ax,'on');
    for i = 1:3
        plot(ax,r.t,datos{k}(:,i),'Color',colores(i,:),'LineWidth',1.2, ...
            'DisplayName',nombres{i});
        if k == 1
            yline(ax,T5.act(i).I_nom_A,'--','Color',colores(i,:), ...
                'HandleVisibility','off');
        end
    end
    formato(ax,titulos{k},r.t(end));
    if k == 1
        legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
    end
end
xlabel(ax,'Tiempo [s]');
exportgraphics(f,archivo,'ContentType','vector');
close(f);
end

function grafica_directa(L,T5,archivo)
% Angulos con los pares calculados y sin controlador, hasta un error de 30 grados.
k = L.t <= L.t(find(L.error_deg > 30,1));
f = figure('Visible','off','Color','w','Units','centimeters','Position',[2 2 17 12]);
tl = tiledlayout(f,2,1,'TileSpacing','compact','Padding','compact');
ax = nexttile(tl);
hold(ax,'on');
nombres = {'Hombro','Codo'};
colores = [37 125 224; 244 114 48]/255;
for i = 1:2
    plot(ax,L.t(k),rad2deg(L.q(k,i)),'Color',colores(i,:),'LineWidth',1.4, ...
        'DisplayName',[nombres{i} ', simulado']);
    plot(ax,L.t(k),rad2deg(interp1(T5.t,T5.q(:,i),L.t(k))),'--','Color',colores(i,:), ...
        'LineWidth',1,'DisplayName',[nombres{i} ', referencia']);
end
formato(ax,'Ángulo [°]',max(L.t(k)));
legend(ax,'Location','northoutside','Orientation','horizontal','Box','off');
ax = nexttile(tl);
plot(ax,L.t(k),L.error_deg(k),'k','LineWidth',1.4);
formato(ax,'Error máximo [°]',max(L.t(k)));
xlabel(ax,'Tiempo [s]');
exportgraphics(f,archivo,'ContentType','vector');
close(f);
end

function formato(ax,eje,tfin)
grid(ax,'on');
box(ax,'off');
xlim(ax,[0 tfin]);
ylabel(ax,eje);
set(ax,'FontName','Helvetica','FontSize',9,'GridAlpha',0.12);
end
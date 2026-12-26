function [resumen, series] = ejecutar_tarea4()
% Dimensiona y verifica los conjuntos motor maxon (EC flat / ECX FLAT, bus unificado a 48 V)
% + reductor Harmonic Drive CSD-2UH a partir de las series dinamicas de la Tarea 3.
%
% Separacion fisica entrada/salida:
%   - El REDUCTOR se verifica frente al par de carga en su eje de SALIDA (sin la
%     inercia del rotor ni del generador de ondas, ya que ambos estan en el eje de
%     entrada y no atraviesan el flexspline).
%   - El MOTOR se verifica en el eje de ENTRADA incluyendo el rendimiento eta, la
%     inercia conjunta J_act = J_m + J_red y la corriente en vacio I_0.

raiz = fileparts(mfilename('fullpath'));
dir_t3 = fullfile(raiz, '..', 'tarea3');
dir_t3_res = fullfile(dir_t3, 'resultados');
salida = fullfile(raiz, 'resultados');
if ~isfolder(salida)
    mkdir(salida);
end

cat = catalogo_actuadores();
cfg = cat.cfg;
t3 = jsondecode(fileread(fullfile(dir_t3_res, 'resumen.json')));
cad = jsondecode(fileread(fullfile(dir_t3, 'parametros.json')));

casos = {'hombre', 'mujer'};
series = struct();
eval_caso = struct();
for k = 1:numel(casos)
    s = casos{k};
    T3 = readtable(fullfile(dir_t3_res, ['dinamica_' s '.csv']), 'VariableNamingRule', 'preserve');
    assert(height(T3) > 2 && all(isfinite(T3{:,:}), 'all') && all(diff(T3.tiempo_s) > 0), ...
        'Series de la Tarea 3 incompletas o con tiempos no crecientes.');
    [series.(s), eval_caso.(s)] = evaluar_caso(T3, cat, t3);
    writetable(series.(s), fullfile(salida, ['actuadores_' s '.csv']));
end
assert(isequal(series.hombre.tiempo_s, series.mujer.tiempo_s), ...
    'Los instantes de tiempo de hombre y mujer no coinciden.');

% Peor caso entre hombre y mujer y calculo de requisitos y factores de seguridad
idx_M = [1, 3, 4];  % indices de M11, M22, M33 en t3.(s).M_max
art_res = cell(1, 3);
para_simscape = cell(1, 3);
for i = 1:3
    a = cat.art(i);
    m = a.motor;
    r = a.reductor;
    eh = eval_caso.hombre.art(i);
    em = eval_caso.mujer.art(i);

    J_act = m.I_rotor + r.I_red;
    J_act_reflejada_art = J_act * r.n^2;
    k_E = 1.0 / (m.k_V_rpm_V * 2*pi / 60.0);  % [V/(rad/s)]
    I_pico_driver = cfg.factor_I_pico_driver * m.I_nom;
    T_pico_driver = m.k_T * I_pico_driver;
    T_nom_motor_salida = m.T_nom * r.n * r.eta;

    w_q_max = max(eh.w_q_max_rad_s, em.w_q_max_rad_s);
    ddq_max = max(eh.ddq_max_rad_s2, em.ddq_max_rad_s2);
    tau_ideal_pico = max(eh.tau_ideal_pico_Nm, em.tau_ideal_pico_Nm);
    tau_ideal_ef = max(eh.tau_ideal_ef_Nm, em.tau_ideal_ef_Nm);
    tau_act_pico = max(eh.tau_act_pico_Nm, em.tau_act_pico_Nm);

    % Pares de salida del reductor (SIN inercia de rotor ni generador de ondas)
    tau_red_ef = max(eh.tau_red_ef_Nm, em.tau_red_ef_Nm);
    tau_red_pico_nom = max(eh.tau_red_pico_nom_Nm, em.tau_red_pico_nom_Nm);
    tau_esp = eh.tau_esp_Nm;
    tau_red_pico_esp = max(eh.tau_red_pico_esp_Nm, em.tau_red_pico_esp_Nm);

    % Requisitos de diseno del Paso 1 (FS = 1.5 sobre par base, F_esp = 25 N, muneca biomecanica)
    if i < 3
        tau_nom_diseno = cfg.FS_objetivo * tau_ideal_ef;
        tau_pico_base = cfg.FS_objetivo * tau_ideal_pico;
        tau_pico_diseno = tau_pico_base + tau_esp;
    else
        tau_nom_diseno = cfg.tau_muneca_nom_diseno_Nm;
        tau_pico_base = NaN;
        tau_pico_diseno = cfg.tau_muneca_pico_diseno_Nm;
    end

    w_m_max_rad_s = max(eh.w_m_max_rad_s, em.w_m_max_rad_s);
    w_m_max_rpm = max(eh.w_m_max_rpm, em.w_m_max_rpm);
    tau_m_rms = max(eh.tau_m_rms_Nm, em.tau_m_rms_Nm);
    tau_m_pico_nom = max(eh.tau_m_pico_nom_Nm, em.tau_m_pico_nom_Nm);
    tau_m_pico_esp = max(eh.tau_m_pico_esp_Nm, em.tau_m_pico_esp_Nm);
    I_m_rms = max(eh.I_m_rms_A, em.I_m_rms_A);
    I_m_pico_nom = max(eh.I_m_pico_nom_A, em.I_m_pico_nom_A);
    I_m_pico_esp = max(eh.I_m_pico_esp_A, em.I_m_pico_esp_A);
    V_pico_nom = max(eh.V_pico_nom_V, em.V_pico_nom_V);
    V_pico_esp = max(eh.V_pico_esp_V, em.V_pico_esp_V);
    P_art_pico = max(eh.P_art_pico_W, em.P_art_pico_W);
    P_elec_pico = max(eh.P_elec_pico_W, em.P_elec_pico_W);

    % Factores de seguridad del reductor (contra carga en su eje de salida)
    fs_red = struct( ...
        'TN_sobre_ef', r.T_N / tau_red_ef, ...
        'TA_sobre_ef', r.T_A / tau_red_ef, ...
        'TR_sobre_pico_nom', r.T_R / tau_red_pico_nom, ...
        'TR_sobre_pico_esp', r.T_R / tau_red_pico_esp, ...
        'TM_sobre_pico_esp', r.T_M / tau_red_pico_esp, ...
        'TN_sobre_nom_diseno', r.T_N / tau_nom_diseno, ...
        'TR_sobre_pico_diseno', r.T_R / tau_pico_diseno, ...
        'w_in_max_sobre_w_m', r.w_in_max_rpm / w_m_max_rpm, ...
        'w_in_med_sobre_w_m', r.w_in_med_rpm / w_m_max_rpm);

    % Factores de seguridad del motor y electronica (incluye J_act, eta e I_0)
    fs_mot = struct( ...
        'Tnom_sobre_rms', m.T_nom / tau_m_rms, ...
        'Inom_sobre_I_rms', m.I_nom / I_m_rms, ...
        'Tnom_salida_sobre_nom_diseno', T_nom_motor_salida / tau_nom_diseno, ...
        'Tpico_driver_sobre_pico_esp', T_pico_driver / tau_m_pico_esp, ...
        'Ipico_driver_sobre_I_pico_esp', I_pico_driver / I_m_pico_esp, ...
        'Tstall_sobre_pico_esp', m.T_stall / tau_m_pico_esp, ...
        'wnom_sobre_w_m', m.w_nom_rpm / w_m_max_rpm, ...
        'Vnom_sobre_V_pico_esp', m.V_nom / V_pico_esp);

    % Coherencia de masa con el CAD de la Tarea 3 (con signo: < 0 si es mas ligero)
    masa_conj = m.masa + r.masa;
    masa_cad = cad.componentes.(a.cad_eslabon).solidos.(a.cad_solido).masa_kg;
    dif_masa = masa_conj - masa_cad;

    % Relacion de inercias (carga reflejada / inercia total de entrada) y N optimo (1:1)
    M_carga_max = max(t3.hombre.M_max(idx_M(i)), t3.mujer.M_max(idx_M(i)));
    I_carga_reflejada = M_carga_max / (r.n^2);
    relacion_inercias = I_carga_reflejada / J_act;
    N_optimo_rotor = sqrt(M_carga_max / m.I_rotor);
    N_optimo_act = sqrt(M_carga_max / J_act);

    % Verificaciones automaticas: requisitos de diseno Paso 1
    assert(r.T_N >= tau_nom_diseno, ...
        'Reductor %s: T_N (%.2f) < tau_nom_diseno (%.2f).', a.nombre, r.T_N, tau_nom_diseno);
    assert(r.T_R >= tau_pico_diseno, ...
        'Reductor %s: T_R (%.2f) < tau_pico_diseno (%.2f).', a.nombre, r.T_R, tau_pico_diseno);
    assert(r.T_M >= tau_pico_diseno, ...
        'Reductor %s: T_M (%.2f) < tau_pico_diseno (%.2f).', a.nombre, r.T_M, tau_pico_diseno);
    assert(T_nom_motor_salida >= tau_nom_diseno, ...
        'Motor %s: T_nom salida (%.2f) < tau_nom_diseno (%.2f).', a.nombre, T_nom_motor_salida, tau_nom_diseno);

    % Verificaciones automaticas: salida reductor, motor (con J_act e I_0) y masa CAD
    if i < 3
        assert(abs(dif_masa) < 1e-3, 'Masa de %s (%.4f kg) no coincide con CAD (%.4f kg).', ...
            a.nombre, masa_conj, masa_cad);
    else
        assert(masa_conj <= masa_cad + 1e-3, ...
            'Masa de %s (%.4f kg) supera la del CAD (%.4f kg).', a.nombre, masa_conj, masa_cad);
    end
    assert(fs_red.TN_sobre_ef >= cfg.FS_objetivo, ...
        'Reductor %s: FS_TN = %.2f < %.2f.', a.nombre, fs_red.TN_sobre_ef, cfg.FS_objetivo);
    assert(fs_red.TR_sobre_pico_esp >= cfg.FS_objetivo, ...
        'Reductor %s: FS_TR_esp = %.2f < %.2f.', a.nombre, fs_red.TR_sobre_pico_esp, cfg.FS_objetivo);
    assert(fs_red.TM_sobre_pico_esp >= cfg.FS_objetivo, ...
        'Reductor %s: FS_TM_esp = %.2f < %.2f.', a.nombre, fs_red.TM_sobre_pico_esp, cfg.FS_objetivo);
    assert(w_m_max_rpm <= r.w_in_max_rpm && w_m_max_rpm <= m.w_nom_rpm, ...
        'Velocidad de entrada de %s supera el limite.', a.nombre);
    assert(fs_mot.Tnom_sobre_rms >= cfg.FS_objetivo, ...
        'Motor %s: FS_Tnom = %.2f < %.2f.', a.nombre, fs_mot.Tnom_sobre_rms, cfg.FS_objetivo);
    assert(I_m_rms <= m.I_nom, ...
        'Motor %s: I_rms (%.3f A) > I_nom (%.3f A).', a.nombre, I_m_rms, m.I_nom);
    assert(I_m_pico_esp <= I_pico_driver, ...
        'Motor %s: I_pico_esp (%.3f A) > I_pico_driver (%.3f A).', a.nombre, I_m_pico_esp, I_pico_driver);
    assert(fs_mot.Tpico_driver_sobre_pico_esp >= cfg.FS_objetivo, ...
        'Motor %s: FS_Tpico_driver = %.2f < %.2f.', a.nombre, fs_mot.Tpico_driver_sobre_pico_esp, cfg.FS_objetivo);
    assert(fs_mot.Tstall_sobre_pico_esp >= cfg.FS_objetivo, ...
        'Motor %s: FS_Tstall = %.2f < %.2f.', a.nombre, fs_mot.Tstall_sobre_pico_esp, cfg.FS_objetivo);
    assert(V_pico_esp <= m.V_nom, ...
        'Tension pico en %s (%.2f V) supera V_nom (%.1f V).', a.nombre, V_pico_esp, m.V_nom);

    % Par maximo saturado disponible en articulacion (limitado por driver o reductor T_R)
    tau_sat_driver_art = T_pico_driver * r.n * r.eta;
    tau_sat_art = min(tau_sat_driver_art, r.T_R);

    art_res{i} = struct( ...
        'articulacion', a.nombre, ...
        'simbolo', a.simbolo, ...
        'motor', m, ...
        'reductor', r, ...
        'I_act_kgm2', J_act, ...
        'I_act_reflejada_art_kgm2', J_act_reflejada_art, ...
        'k_E_V_s_rad', k_E, ...
        'I_pico_driver_A', I_pico_driver, ...
        'T_pico_driver_Nm', T_pico_driver, ...
        'T_nom_motor_salida_Nm', T_nom_motor_salida, ...
        'requisitos_diseno', struct( ...
            'tau_ef_nominal_Nm', tau_ideal_ef, ...
            'tau_nom_diseno_Nm', tau_nom_diseno, ...
            'tau_max_nominal_Nm', tau_ideal_pico, ...
            'tau_pico_base_Nm', tau_pico_base, ...
            'delta_tau_esp_Nm', tau_esp, ...
            'tau_pico_diseno_Nm', tau_pico_diseno), ...
        'requisitos_reductor', struct( ...
            'w_max_rad_s', w_q_max, ...
            'ddq_max_rad_s2', ddq_max, ...
            'tau_red_ef_Nm', tau_red_ef, ...
            'tau_red_pico_nom_Nm', tau_red_pico_nom, ...
            'tau_esp_Nm', tau_esp, ...
            'tau_red_pico_esp_Nm', tau_red_pico_esp, ...
            'tau_act_inercia_entrada_Nm', tau_act_pico, ...
            'P_art_pico_W', P_art_pico), ...
        'requisitos_motor', struct( ...
            'w_max_rad_s', w_m_max_rad_s, ...
            'w_max_rpm', w_m_max_rpm, ...
            'tau_rms_Nm', tau_m_rms, ...
            'tau_pico_nom_Nm', tau_m_pico_nom, ...
            'tau_pico_esp_Nm', tau_m_pico_esp, ...
            'I_rms_A', I_m_rms, ...
            'I_pico_nom_A', I_m_pico_nom, ...
            'I_pico_esp_A', I_m_pico_esp, ...
            'V_pico_nom_V', V_pico_nom, ...
            'V_pico_esp_V', V_pico_esp, ...
            'P_elec_pico_W', P_elec_pico), ...
        'fs_reductor', fs_red, ...
        'fs_motor', fs_mot, ...
        'coherencia_cad', struct( ...
            'masa_conjunto_kg', masa_conj, ...
            'masa_cad_kg', masa_cad, ...
            'dif_masa_kg', dif_masa), ...
        'inercias', struct( ...
            'M_carga_max_kgm2', M_carga_max, ...
            'I_carga_reflejada_kgm2', I_carga_reflejada, ...
            'I_act_kgm2', J_act, ...
            'relacion_carga_sobre_act', relacion_inercias, ...
            'N_optimo_rotor', N_optimo_rotor, ...
            'N_optimo_act', N_optimo_act));

    para_simscape{i} = struct( ...
        'articulacion', a.nombre, ...
        'motor_ref', m.ref, ...
        'reductor_modelo', r.modelo, ...
        'n', r.n, ...
        'eta', r.eta, ...
        'I_rotor_kgm2', m.I_rotor, ...
        'I_red_kgm2', r.I_red, ...
        'I_act_kgm2', J_act, ...
        'Mm_art_kgm2', J_act_reflejada_art, ...
        'k_T_Nm_A', m.k_T, ...
        'k_E_V_s_rad', k_E, ...
        'R_Ohm', m.R, ...
        'L_H', m.L, ...
        'V_nom_V', m.V_nom, ...
        'I_0_A', m.I_0, ...
        'I_nom_A', m.I_nom, ...
        'I_pico_driver_A', I_pico_driver, ...
        'tau_sat_driver_art_Nm', tau_sat_driver_art, ...
        'tau_sat_art_Nm', tau_sat_art, ...
        'w_max_motor_rpm', m.w_nom_rpm);
end

resumen = struct( ...
    'criterios', cfg, ...
    'casos', eval_caso, ...
    'articulaciones', {art_res}, ...
    'para_simscape_control', {para_simscape});

% Guardar resumen JSON
fid = fopen(fullfile(salida, 'resumen.json'), 'wt', 'n', 'UTF-8');
assert(fid ~= -1, 'No se pudo crear tarea4/resultados/resumen.json.');
proteccion = onCleanup(@() fclose(fid));
fprintf(fid, '%s\n', jsonencode(resumen, 'PrettyPrint', true));
clear proteccion

% Carpetas de memoria
memoria = fullfile(raiz, '..', 'memoria');
for subcarpeta = {'figuras', 'generado'}
    ruta = fullfile(memoria, subcarpeta{1});
    if ~isfolder(ruta)
        mkdir(ruta);
    end
end

graficar_par_velocidad(series, resumen, cat, fullfile(memoria, 'figuras', 't4_par_velocidad.pdf'));
graficar_margenes(resumen, cat, fullfile(memoria, 'figuras', 't4_margenes.pdf'));
escribir_cifras(fullfile(memoria, 'generado', 'tarea4.tex'), resumen, cat);

% Resumen por consola
fprintf('\n=== Tarea 4: Dimensionado de actuadores (FS = %.1f, F_esp = %.0f N, bus 48 V) ===\n', ...
    cfg.FS_objetivo, cfg.F_espasticidad_N);
for i = 1:3
    a = resumen.articulaciones{i};
    rd = a.requisitos_diseno;
    rq = a.requisitos_reductor;
    rm = a.requisitos_motor;
    cc = a.coherencia_cad;
    fprintf('\n[%s] %s (ref. %s, %.0f V, %s) + %s (n=%.0f, eta=%.2f)\n', ...
        a.articulacion, a.motor.modelo, a.motor.ref, a.motor.V_nom, ...
        a.motor.estado_comercial, a.reductor.modelo, a.reductor.n, a.reductor.eta);
    fprintf('  Diseno Paso1: tau_nom_dis=%.2f N m | tau_pico_dis=%.2f N m (delta_esp=%.2f N m)\n', ...
        rd.tau_nom_diseno_Nm, rd.tau_pico_diseno_Nm, rd.delta_tau_esp_Nm);
    fprintf('  Reductor sal: tau_ef=%.3f | tau_pico_nom=%.3f | tau_pico_esp=%.3f N m (sin J_act en salida)\n', ...
        rq.tau_red_ef_Nm, rq.tau_red_pico_nom_Nm, rq.tau_red_pico_esp_Nm);
    fprintf('  Reductor FS:  T_N=%.1f (FS=%.2f) | T_R=%.1f (FS_esp=%.2f, sobre dis=%.2f) | T_M=%.1f (FS=%.2f) | w_in=%.1f/%.0f rpm\n', ...
        a.reductor.T_N, a.fs_reductor.TN_sobre_ef, ...
        a.reductor.T_R, a.fs_reductor.TR_sobre_pico_esp, a.fs_reductor.TR_sobre_pico_diseno, ...
        a.reductor.T_M, a.fs_reductor.TM_sobre_pico_esp, rm.w_max_rpm, a.reductor.w_in_max_rpm);
    fprintf('  Motor ent:    T_nom_sal=%.1f N m | J_ref=%.4f kg m^2 | tau_rms=%.4f (nom %.3f, FS=%.2f) | tau_pico_esp=%.4f (drv %.3f, FS=%.2f)\n', ...
        a.T_nom_motor_salida_Nm, a.I_act_reflejada_art_kgm2, ...
        rm.tau_rms_Nm, a.motor.T_nom, a.fs_motor.Tnom_sobre_rms, ...
        rm.tau_pico_esp_Nm, a.T_pico_driver_Nm, a.fs_motor.Tpico_driver_sobre_pico_esp);
    fprintf('  Electrico:    I_0=%.4f A | I_rms=%.3f/%.2f A (FS=%.2f) | I_pico_esp=%.3f A | V_pico_esp=%.2f/48 V (FS=%.2f)\n', ...
        a.motor.I_0, rm.I_rms_A, a.motor.I_nom, a.fs_motor.Inom_sobre_I_rms, ...
        rm.I_pico_esp_A, rm.V_pico_esp_V, a.fs_motor.Vnom_sobre_V_pico_esp);
    fprintf('  Masa CAD:     masa=%.3f kg (dif %+.4f kg) | J_L_ref/J_act=%.3f | N_opt=%.1f (%.1f c/red)\n', ...
        cc.masa_conjunto_kg, cc.dif_masa_kg, ...
        a.inercias.relacion_carga_sobre_act, a.inercias.N_optimo_rotor, a.inercias.N_optimo_act);
end
fprintf('\nTodas las comprobaciones han pasado correctamente.\n');
end

function [tabla, info] = evaluar_caso(T3, cat, t3)
cfg = cat.cfg;
t = T3.tiempo_s;
dur = t(end) - t(1);
eficaz = @(X) sqrt(trapz(t, X.^2) / dur);

n_muestras = numel(t);
cols = zeros(n_muestras, 12);  % w_rpm, tau_m, I_m, V_m para cada articulacion
art_info = cell(1, 3);

for i = 1:3
    a = cat.art(i);
    m = a.motor;
    r = a.reductor;
    J_act = m.I_rotor + r.I_red;
    k_E = 1.0 / (m.k_V_rpm_V * 2*pi / 60.0);

    dq = T3.(sprintf('dq%d_rad_s', i));
    ddq = T3.(sprintf('ddq%d_rad_s2', i));
    tau_ideal = T3.(sprintf('tau%d_Nm', i));

    % Par inercial del rotor + generador de ondas (SOLO en el eje de entrada / motor)
    tau_act_art_eq = J_act * (r.n^2) * ddq;
    w_m_rad = r.n * dq;
    w_m_rpm = w_m_rad * 30.0 / pi;
    tau_m_nom = tau_ideal / (r.n * r.eta) + J_act * r.n * ddq;

    if i < 3
        % Salida del reductor: SOLO carga (eslabones + paciente), SIN J_act
        tau_red_ef = eficaz(tau_ideal);
        tau_red_pico_nom = max(abs(tau_ideal));
        tau_esp = t3.paciente.peor_direccion_Nm(i) * (cfg.F_espasticidad_N / t3.paciente.fuerza_N);
        tau_red_pico_esp = tau_red_pico_nom + tau_esp;

        % Entrada del motor: carga/(n*eta) + J_act*n*ddq
        tau_m_dis = tau_m_nom;
        tau_m_rms = eficaz(tau_m_dis);
        tau_m_pico_nom = max(abs(tau_m_dis));
        tau_m_pico_esp = tau_m_pico_nom + tau_esp / (r.n * r.eta);
        P_art_pico = max(abs(tau_ideal .* dq));
    else
        % Muneca (q3): criterio biomecanico directo (1.7 N m continuo, 3.5 N m pico)
        tau_red_ef = cfg.tau_muneca_nom_diseno_Nm;
        tau_red_pico_nom = cfg.tau_muneca_nom_diseno_Nm;
        tau_esp = cfg.tau_muneca_pico_diseno_Nm;
        tau_red_pico_esp = cfg.tau_muneca_pico_diseno_Nm;

        off_mot = cfg.tau_muneca_nom_diseno_Nm / (r.n * r.eta);
        tau_m_dis = abs(tau_m_nom) + off_mot;
        tau_m_rms = eficaz(tau_m_dis);
        tau_m_pico_nom = max(abs(tau_m_dis));
        tau_m_pico_esp = cfg.tau_muneca_pico_diseno_Nm / (r.n * r.eta) + max(abs(J_act * r.n * ddq));
        P_art_pico = max(abs((abs(tau_ideal) + cfg.tau_muneca_nom_diseno_Nm) .* dq));
    end

    % Corriente y tension incluyendo corriente en vacio I_0
    I_m = tau_m_nom / m.k_T + m.I_0 * sign(w_m_rad);
    I_m_dis = abs(tau_m_dis) / m.k_T + m.I_0;
    I_m_rms = eficaz(I_m_dis);
    I_m_pico_nom = max(I_m_dis);
    I_m_pico_esp = tau_m_pico_esp / m.k_T + m.I_0;

    V_m = abs(m.R * I_m + k_E * w_m_rad);
    V_m_dis = m.R * I_m_dis + k_E * abs(w_m_rad);
    V_pico_nom = max(V_m_dis);
    V_pico_esp = m.R * I_m_pico_esp + k_E * max(abs(w_m_rad));
    P_elec_pico = max(abs(V_m_dis .* I_m_dis));

    c0 = 4*(i-1);
    cols(:, c0+1) = w_m_rpm;
    cols(:, c0+2) = tau_m_nom;
    cols(:, c0+3) = I_m;
    cols(:, c0+4) = V_m;

    art_info{i} = struct( ...
        'w_q_max_rad_s', max(abs(dq)), ...
        'ddq_max_rad_s2', max(abs(ddq)), ...
        'tau_ideal_pico_Nm', max(abs(tau_ideal)), ...
        'tau_ideal_ef_Nm', eficaz(tau_ideal), ...
        'tau_act_pico_Nm', max(abs(tau_act_art_eq)), ...
        'tau_red_ef_Nm', tau_red_ef, ...
        'tau_red_pico_nom_Nm', tau_red_pico_nom, ...
        'tau_esp_Nm', tau_esp, ...
        'tau_red_pico_esp_Nm', tau_red_pico_esp, ...
        'w_m_max_rad_s', max(abs(w_m_rad)), ...
        'w_m_max_rpm', max(abs(w_m_rpm)), ...
        'tau_m_rms_Nm', tau_m_rms, ...
        'tau_m_pico_nom_Nm', tau_m_pico_nom, ...
        'tau_m_pico_esp_Nm', tau_m_pico_esp, ...
        'I_m_rms_A', I_m_rms, ...
        'I_m_pico_nom_A', I_m_pico_nom, ...
        'I_m_pico_esp_A', I_m_pico_esp, ...
        'V_pico_nom_V', V_pico_nom, ...
        'V_pico_esp_V', V_pico_esp, ...
        'P_art_pico_W', P_art_pico, ...
        'P_elec_pico_W', P_elec_pico);
end

tabla = array2table([t, cols], 'VariableNames', { ...
    'tiempo_s', ...
    'w_m1_rpm', 'tau_m1_Nm', 'I_m1_A', 'V_m1_V', ...
    'w_m2_rpm', 'tau_m2_Nm', 'I_m2_A', 'V_m2_V', ...
    'w_m3_rpm', 'tau_m3_Nm', 'I_m3_A', 'V_m3_V'});
info = struct('muestras', n_muestras, 'duracion_s', dur, 'art', [art_info{:}]);
end

function graficar_par_velocidad(S, res, cat, destino)
% Curvas caracteristicas par-velocidad de los 3 motores (convencion maxon:
% eje X = par [N m], eje Y = velocidad [rpm]) con los puntos de trabajo.
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [1 1 16.3 7.6], ...
    'Color', 'white', 'Theme', 'light', 'DefaultAxesFontName', 'Helvetica', ...
    'DefaultAxesFontSize', 8.5, 'DefaultAxesColor', 'white', ...
    'DefaultAxesXColor', [0.15 0.15 0.15], 'DefaultAxesYColor', [0.15 0.15 0.15], ...
    'DefaultTextColor', [0.15 0.15 0.15]);
fin = onCleanup(@() close(f));
L = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');

c_hom = [37 125 224]/255;
c_muj = [244 114 48]/255;
c_cont = [224 238 250]/255;
c_int = [250 236 226]/255;
c_line = [40 40 40]/255;
c_esp = [190 30 45]/255;

for i = 1:3
    ax = nexttile(L);
    ax.Color = 'white';
    ax.XColor = [0.15 0.15 0.15];
    ax.YColor = [0.15 0.15 0.15];
    hold(ax, 'on');
    a = res.articulaciones{i};
    m = a.motor;
    rm = a.requisitos_motor;

    xmax = max([1.35 * m.T_nom, 1.35 * rm.tau_pico_esp_Nm, 1.15 * a.T_pico_driver_Nm]);
    xmax = min(xmax, m.T_stall * 1.05);
    T_vec = linspace(0, xmax, 200);
    w_lim = max(m.w_vacio_rpm * (1 - T_vec / m.T_stall), 0);

    % Zona continua (T <= T_nom, w <= w_nom)
    T_c = T_vec(T_vec <= m.T_nom);
    w_c = min(m.w_vacio_rpm * (1 - T_c / m.T_stall), m.w_nom_rpm);
    h_zc = fill(ax, [T_c, fliplr(T_c)], [zeros(size(T_c)), fliplr(w_c)], ...
        c_cont, 'EdgeColor', 'none');

    % Zona intermitente hasta limite de driver
    T_hi_lim = min(a.T_pico_driver_Nm, xmax);
    mask_i = T_vec >= m.T_nom & T_vec <= T_hi_lim;
    if any(mask_i)
        T_i = T_vec(mask_i);
        w_i = m.w_vacio_rpm * (1 - T_i / m.T_stall);
        h_zi = fill(ax, [T_i, fliplr(T_i)], [zeros(size(T_i)), fliplr(w_i)], ...
            c_int, 'EdgeColor', 'none');
    else
        h_zi = gobjects(1);
    end

    % Recta caracteristica a V_nom, limite nominal y limite driver
    h_lin = plot(ax, T_vec, w_lim, '-', 'Color', c_line, 'LineWidth', 1.3);
    xline(ax, m.T_nom, '--', 'Color', [40 90 150]/255, 'LineWidth', 0.9);
    xline(ax, a.T_pico_driver_Nm, ':', 'Color', [170 70 30]/255, 'LineWidth', 1.0);

    % Trayectorias hombre y mujer (muestreadas para claridad)
    idx = 1:6:height(S.hombre);
    w_h = abs(S.hombre.(sprintf('w_m%d_rpm', i))(idx));
    w_m = abs(S.mujer.(sprintf('w_m%d_rpm', i))(idx));
    if i < 3
        t_h = abs(S.hombre.(sprintf('tau_m%d_Nm', i))(idx));
        t_m = abs(S.mujer.(sprintf('tau_m%d_Nm', i))(idx));
    else
        off = res.criterios.tau_muneca_nom_diseno_Nm / (a.reductor.n * a.reductor.eta);
        t_h = abs(S.hombre.(sprintf('tau_m%d_Nm', i))(idx)) + off;
        t_m = abs(S.mujer.(sprintf('tau_m%d_Nm', i))(idx)) + off;
    end
    h_th = plot(ax, t_h, w_h, '-', 'Color', c_hom, 'LineWidth', 1.2);
    h_tm = plot(ax, t_m, w_m, '--', 'Color', c_muj, 'LineWidth', 1.1);

    % Punto RMS y punto pico con espasticidad
    h_rms = plot(ax, rm.tau_rms_Nm, 0.5 * rm.w_max_rpm, 'o', ...
        'MarkerSize', 5.5, 'MarkerFaceColor', c_hom, 'MarkerEdgeColor', 'white', 'LineWidth', 0.6);
    h_esp = plot(ax, rm.tau_pico_esp_Nm, rm.w_max_rpm, '^', ...
        'MarkerSize', 6, 'MarkerFaceColor', c_esp, 'MarkerEdgeColor', 'white', 'LineWidth', 0.6);

    title(ax, sprintf('%s (%s, %.0f V)', a.motor.modelo, cat.art(i).nombre_tex, m.V_nom), ...
        'FontSize', 8.5, 'FontWeight', 'bold', 'Color', [0.1 0.1 0.1]);
    xlabel(ax, 'Par motor [N m]', 'Color', [0.15 0.15 0.15]);
    if i == 1
        ylabel(ax, 'Velocidad motor [rpm]', 'Color', [0.15 0.15 0.15]);
    end
    xlim(ax, [0, xmax]);
    ylim(ax, [0, m.w_vacio_rpm * 1.10]);
    grid(ax, 'on');
    ax.GridColor = [0.6 0.6 0.6];
    ax.GridAlpha = 0.22;
    ax.Box = 'off';

    % Anotaciones legibles sobre fondo blanco
    text(ax, m.T_nom - 0.015 * xmax, m.w_vacio_rpm * 0.58, sprintf('T_{nom}=%.3f', m.T_nom), ...
        'FontSize', 6.8, 'Color', [35 80 135]/255, 'HorizontalAlignment', 'center', ...
        'VerticalAlignment', 'bottom', 'Rotation', 90, 'BackgroundColor', [1 1 1 0.72], 'Margin', 0.8);
    if xmax < m.T_stall
        if i == 3
            text(ax, a.T_pico_driver_Nm - 0.022 * xmax, m.w_vacio_rpm * 0.58, ...
                sprintf('T_{driver}=%.2f (T_{stall}=%.2f)', a.T_pico_driver_Nm, m.T_stall), ...
                'FontSize', 6.5, 'Color', [90 55 35]/255, 'HorizontalAlignment', 'center', ...
                'VerticalAlignment', 'bottom', 'Rotation', 90, ...
                'BackgroundColor', [1 1 1 0.80], 'Margin', 0.8);
        else
            text(ax, a.T_pico_driver_Nm - 0.018 * xmax, m.w_vacio_rpm * 0.07, ...
                sprintf('T_{driver}=%.2f\n(T_{stall}=%.2f)', a.T_pico_driver_Nm, m.T_stall), ...
                'FontSize', 6.5, 'Color', [90 55 35]/255, 'HorizontalAlignment', 'right', ...
                'VerticalAlignment', 'bottom');
        end
    end

    if i == 1
        handles = [h_zc, h_zi, h_lin, h_th, h_tm, h_rms, h_esp];
        labels = {'Zona continua', 'Zona intermitente', 'Curva a V_{nom}', ...
                  'Hombre', 'Mujer', 'RMS diseño', 'Pico + espasticidad'};
        valid = isgraphics(handles);
        leg = legend(ax, handles(valid), labels(valid), ...
            'Orientation', 'horizontal', 'NumColumns', 4, 'Box', 'off', ...
            'FontSize', 7.5, 'TextColor', [0.15 0.15 0.15]);
        leg.Layout.Tile = 'south';
    end
end
exportgraphics(f, destino, 'ContentType', 'vector', 'BackgroundColor', 'white');
end

function graficar_margenes(res, cat, destino)
% Factores de seguridad reales (reductor evaluado con carga en salida,
% motor evaluado con J_act y eta) frente al objetivo minimo.
f = figure('Visible', 'off', 'Units', 'centimeters', 'Position', [1 1 16.3 7.2], ...
    'Color', 'white', 'Theme', 'light', 'DefaultAxesFontName', 'Helvetica', ...
    'DefaultAxesFontSize', 8.5, 'DefaultAxesColor', 'white', ...
    'DefaultAxesXColor', [0.15 0.15 0.15], 'DefaultAxesYColor', [0.15 0.15 0.15], ...
    'DefaultTextColor', [0.15 0.15 0.15]);
fin = onCleanup(@() close(f));
ax = axes(f);
ax.Color = 'white';
ax.XColor = [0.15 0.15 0.15];
ax.YColor = [0.15 0.15 0.15];

datos = zeros(3, 4);
etiquetas = cell(1, 3);
for i = 1:3
    a = res.articulaciones{i};
    mod_corto = regexprep(a.motor.modelo, ' (flat|FLAT)| \d+ W', '');
    red_corto = strrep(a.reductor.modelo, '-2UH', '');
    etiquetas{i} = sprintf('%s\\newline\\fontsize{7.5}%s + %s', ...
        cat.art(i).nombre_tex, mod_corto, red_corto);
    datos(i, :) = [ ...
        a.fs_reductor.TN_sobre_ef, ...
        a.fs_reductor.TR_sobre_pico_esp, ...
        a.fs_motor.Tnom_sobre_rms, ...
        a.fs_motor.Tpico_driver_sobre_pico_esp];
end

colores = [37 125 224; 24 78 135; 244 114 48; 190 50 45]/255;
b = bar(ax, datos, 'grouped', 'BarWidth', 0.80);
for j = 1:4
    b(j).FaceColor = colores(j, :);
    b(j).EdgeColor = 'none';
end
hold(ax, 'on');
h_obj = yline(ax, res.criterios.FS_objetivo, '--', 'Color', [0.2 0.2 0.2], 'LineWidth', 1.15);

for j = 1:4
    for i = 1:3
        val = datos(i, j);
        text(ax, b(j).XEndPoints(i), val + 0.08, sprintf('%.2f', val), ...
            'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
            'FontSize', 7.3, 'Color', [0.12 0.12 0.12]);
    end
end

set(ax, 'XTick', 1:3, 'XTickLabel', etiquetas, 'TickLabelInterpreter', 'tex', 'XTickLabelRotation', 0);
ylabel(ax, 'Factor de seguridad', 'Color', [0.15 0.15 0.15]);
xlim(ax, [0.45, 3.55]);
ylim(ax, [0, max(datos, [], 'all') * 1.18]);
grid(ax, 'on');
ax.GridColor = [0.6 0.6 0.6];
ax.GridAlpha = 0.20;
ax.Box = 'off';
legend(ax, [b, h_obj], {'Reductor: T_N / \tau_{ef}', 'Reductor: T_R / \tau_{pico,esp}', ...
            'Motor: T_{nom} / \tau_{m,RMS}', 'Motor: T_{driver} / \tau_{m,pico,esp}', ...
            sprintf('FS objetivo = %.1f', res.criterios.FS_objetivo)}, ...
    'Location', 'northoutside', 'Orientation', 'horizontal', 'NumColumns', 3, ...
    'Box', 'off', 'FontSize', 7.8, 'TextColor', [0.15 0.15 0.15]);
exportgraphics(f, destino, 'ContentType', 'vector', 'BackgroundColor', 'white');
end

function escribir_cifras(destino, res, cat)
% Macros LaTeX con prefijo \Tc para memoria/section/tarea4.tex
fid = fopen(destino, 'wt', 'n', 'UTF-8');
assert(fid ~= -1, 'No se pudo crear memoria/generado/tarea4.tex.');
fin = onCleanup(@() fclose(fid));
fprintf(fid, '%% Generado por tarea4/ejecutar_tarea4.m. No editar a mano.\n');
macro = @(nombre, valor) fprintf(fid, '\\newcommand{\\Tc%s}{%s}\n', nombre, valor);

cfg = res.criterios;
macro('FSObj', sprintf('%.1f', cfg.FS_objetivo));
macro('FuerzaEsp', sprintf('%.0f', cfg.F_espasticidad_N));
macro('MunecaNomDis', sprintf('%.1f', cfg.tau_muneca_nom_diseno_Nm));
macro('MunecaPicoDis', sprintf('%.1f', cfg.tau_muneca_pico_diseno_Nm));
macro('FactorIDriver', sprintf('%.1f', cfg.factor_I_pico_driver));

f_req = cell(1, 3);
f_red = cell(1, 3);
f_mot = cell(1, 3);
f_fin = cell(1, 3);
for i = 1:3
    a = res.articulaciones{i};
    rd = a.requisitos_diseno;
    rq = a.requisitos_reductor;
    rm = a.requisitos_motor;
    cc = a.coherencia_cad;
    nom = cat.art(i).nombre_tex;

    if i < 3
        f_req{i} = sprintf('%s & %.1f & %.1f & %.1f & %.1f & +%.1f & %.1f', ...
            nom, rd.tau_ef_nominal_Nm, rd.tau_nom_diseno_Nm, rd.tau_max_nominal_Nm, ...
            rd.tau_pico_base_Nm, rd.delta_tau_esp_Nm, rd.tau_pico_diseno_Nm);
    else
        f_req{i} = sprintf('%s & --- & %.1f & %.3f & --- & --- & %.1f', ...
            nom, rd.tau_nom_diseno_Nm, rd.tau_max_nominal_Nm, rd.tau_pico_diseno_Nm);
    end

    f_red{i} = sprintf('%s & %s & %.0f & %.1f & %.1f & %.2f & %.1f & %.2f & %.0f & %.0f', ...
        nom, a.reductor.modelo, a.reductor.n, a.reductor.T_N, rq.tau_red_ef_Nm, ...
        a.fs_reductor.TN_sobre_ef, a.reductor.T_R, a.fs_reductor.TR_sobre_pico_esp, ...
        rm.w_max_rpm, a.reductor.w_in_max_rpm);

    f_mot{i} = sprintf('%s & %s & %.0f & %.3f & %.3f & %.2f & %.3f & %.2f & %.1f & %.0f', ...
        nom, a.motor.modelo, a.motor.V_nom, a.motor.T_nom, rm.tau_rms_Nm, ...
        a.fs_motor.Tnom_sobre_rms, rm.tau_pico_esp_Nm, ...
        a.fs_motor.Tpico_driver_sobre_pico_esp, rm.V_pico_esp_V, a.motor.w_nom_rpm);

    if isnan(a.motor.precio_eur)
        precio_str = 'Bajo pedido';
    else
        precio_str = sprintf('%.2f', a.motor.precio_eur);
    end
    if strlength(a.motor.ref) > 10
        motor_str = sprintf('\\begin{tabular}[t]{@{}l@{}}%s \\\\ (\\texttt{%s})\\end{tabular}', ...
            a.motor.modelo, a.motor.ref);
    else
        motor_str = sprintf('%s (%s)', a.motor.modelo, a.motor.ref);
    end
    f_fin{i} = sprintf('%s & %s & %s & %.3f & %s & %s', ...
        nom, motor_str, a.reductor.modelo, ...
        cc.masa_conjunto_kg, a.motor.estado_comercial, precio_str);
end
macro('Requisitos', filas(f_req));
macro('Reductores', filas(f_red));
macro('Motores', filas(f_mot));
macro('ResumenFinal', filas(f_fin));

% Macros puntuales
a1 = res.articulaciones{1};
a2 = res.articulaciones{2};
a3 = res.articulaciones{3};
macro('PicoDisH', sprintf('%.1f', a1.requisitos_diseno.tau_pico_diseno_Nm));
macro('PicoDisC', sprintf('%.1f', a2.requisitos_diseno.tau_pico_diseno_Nm));
macro('PicoDisM', sprintf('%.1f', a3.requisitos_diseno.tau_pico_diseno_Nm));
macro('NomDisH', sprintf('%.1f', a1.requisitos_diseno.tau_nom_diseno_Nm));
macro('NomDisC', sprintf('%.1f', a2.requisitos_diseno.tau_nom_diseno_Nm));
macro('NomDisM', sprintf('%.1f', a3.requisitos_diseno.tau_nom_diseno_Nm));
macro('TauRedEspH', sprintf('%.1f', a1.requisitos_reductor.tau_red_pico_esp_Nm));
macro('TauRedEspC', sprintf('%.1f', a2.requisitos_reductor.tau_red_pico_esp_Nm));
macro('FSTNH', sprintf('%.2f', a1.fs_reductor.TN_sobre_ef));
macro('FSTNC', sprintf('%.2f', a2.fs_reductor.TN_sobre_ef));
macro('FSTNM', sprintf('%.2f', a3.fs_reductor.TN_sobre_ef));
macro('FSTRH', sprintf('%.2f', a1.fs_reductor.TR_sobre_pico_esp));
macro('FSTRC', sprintf('%.2f', a2.fs_reductor.TR_sobre_pico_esp));
macro('MargenTRDisH', sprintf('%.2f', a1.fs_reductor.TR_sobre_pico_diseno));
macro('MargenTRDisC', sprintf('%.2f', a2.fs_reductor.TR_sobre_pico_diseno));
macro('TnomSalH', sprintf('%.1f', a1.T_nom_motor_salida_Nm));
macro('TnomSalC', sprintf('%.1f', a2.T_nom_motor_salida_Nm));
macro('TnomSalM', sprintf('%.1f', a3.T_nom_motor_salida_Nm));
macro('VPicoH', sprintf('%.1f', a1.requisitos_motor.V_pico_esp_V));
macro('VPicoC', sprintf('%.1f', a2.requisitos_motor.V_pico_esp_V));
macro('VPicoM', sprintf('%.1f', a3.requisitos_motor.V_pico_esp_V));
macro('FSVMin', sprintf('%.2f', min([a1.fs_motor.Vnom_sobre_V_pico_esp, a2.fs_motor.Vnom_sobre_V_pico_esp, a3.fs_motor.Vnom_sobre_V_pico_esp])));
macro('IRefH', sprintf('%.3f', a1.I_act_reflejada_art_kgm2));
macro('IRefC', sprintf('%.3f', a2.I_act_reflejada_art_kgm2));
macro('IRefM', sprintf('%.4f', a3.I_act_reflejada_art_kgm2));
macro('NOptH', sprintf('%.1f', a1.inercias.N_optimo_rotor));
macro('NOptC', sprintf('%.1f', a2.inercias.N_optimo_rotor));
macro('NOptM', sprintf('%.1f', a3.inercias.N_optimo_rotor));
macro('NOptActH', sprintf('%.1f', a1.inercias.N_optimo_act));
macro('NOptActC', sprintf('%.1f', a2.inercias.N_optimo_act));
macro('NOptActM', sprintf('%.1f', a3.inercias.N_optimo_act));
macro('FSMinH', sprintf('%.2f', min([a1.fs_reductor.TN_sobre_ef, a1.fs_reductor.TR_sobre_pico_esp, a1.fs_motor.Tnom_sobre_rms, a1.fs_motor.Tpico_driver_sobre_pico_esp])));
macro('FSMinC', sprintf('%.2f', min([a2.fs_reductor.TN_sobre_ef, a2.fs_reductor.TR_sobre_pico_esp, a2.fs_motor.Tnom_sobre_rms, a2.fs_motor.Tpico_driver_sobre_pico_esp])));
macro('FSMinM', sprintf('%.2f', min([a3.fs_reductor.TN_sobre_ef, a3.fs_reductor.TR_sobre_pico_esp, a3.fs_motor.Tnom_sobre_rms, a3.fs_motor.Tpico_driver_sobre_pico_esp])));
macro('FSDrvM', sprintf('%.2f', a3.fs_motor.Tpico_driver_sobre_pico_esp));
macro('RelInerciaH', sprintf('%.2f', a1.inercias.relacion_carga_sobre_act));
macro('RelInerciaC', sprintf('%.2f', a2.inercias.relacion_carga_sobre_act));
macro('RelInerciaM', sprintf('%.2f', a3.inercias.relacion_carga_sobre_act));
macro('MasaM', sprintf('%.3f', a3.coherencia_cad.masa_conjunto_kg));
macro('DifMasaMg', sprintf('%d', round(abs(a3.coherencia_cad.dif_masa_kg) * 1000)));
end

function cadena = filas(x)
% strjoin interpreta las barras de LaTeX, por eso se concatena a mano
cadena = x{1};
for i = 2:numel(x)
    cadena = [cadena ' \\' newline '    ' x{i}]; %#ok<AGROW>
end
end

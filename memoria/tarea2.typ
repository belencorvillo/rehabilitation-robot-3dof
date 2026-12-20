// Memoria · Tarea 2 (diseño cinemático)
// Mismo formato que memoria.tex: A4, 12 pt, márgenes de 2.5 cm, interlineado 1.5,
// sangría de 1.25 cm y secciones numeradas. La Tarea 2 es la sección 2.
// Compilar desde la carpeta memoria/:  typst compile tarea2.typ
// Las figuras t2_*.png las generan los scripts de tarea2/ (MATLAB).

#set document(title: "Tarea 2: diseño cinemático")
#set page(paper: "a4", margin: 2.5cm, numbering: "1")
#set text(font: "New Computer Modern", size: 12pt, lang: "es")
#set par(justify: true, leading: 0.9em, spacing: 1.4em, first-line-indent: (amount: 1.25cm, all: true))
#set heading(numbering: "1.1.")
#show heading: set block(above: 1.4em, below: 0.9em)
#show heading.where(level: 1): set text(size: 14.4pt)
#show heading.where(level: 2): set text(size: 12pt)
#set math.equation(numbering: "(1)")
#set figure(gap: 0.8em)
#show figure.where(kind: table): set figure.caption(position: top)
#show figure.caption: set text(size: 11pt)
#set list(indent: 0.6cm, spacing: 0.9em)
#set table(stroke: none)

// La Tarea 1 es la sección 1: esta empieza en la 2
#counter(heading).update(1)

// Tabla con el estilo booktabs de la memoria
#let tabla(columns, align: center, ..celdas) = table(
  columns: columns, align: align, inset: (x: 8pt, y: 5pt),
  table.hline(stroke: 1pt), ..celdas, table.hline(stroke: 1pt),
)
#let encabezado(..c) = (..c.pos().map(x => strong(x)), table.hline(stroke: 0.5pt))
#let parrafo(t) = [*#t*]

= Diseño cinemático (Tarea 2) <sec:tarea2>


== Arquitectura del robot

El ejercicio pendular consiste en un balanceo del brazo hacia delante y hacia atrás en un plano vertical, mientras la mano gira. Por lo tanto, la tarea tiene tres variables: la posición de la empuñadura en ese plano, $x$ y $z$, y su giro. El brazo robótico necesario para esta aplicación se elige con tres articulaciones de rotación (RRR), una por cada variable de la tarea:

- *$"q1"$ ('hombro') y $"q2"$ ('codo):* con ejes horizontales y paralelos entre sí, perpendiculares al plano de balanceo. Se encargan de mover la empuñadura dentro del plano $X_0 Z_0$.

- *$"q3"$ ('muñeca'):* su eje va a lo largo del segundo eslabón y hace que la empuñadura gire sobre sí misma. Al girar $q_3$ cambia la orientación de la mano pero no su posición.

La @fig:t2_esquema muestra el robot en la postura inicial del ejercicio.

#figure(
  image("figuras/t2_arquitectura.png", width: 100%),
  caption: [Arquitectura del robot en la postura inicial del ejercicio, con los ejes de las tres articulaciones, la trayectoria de la empuñadura y el hombro del paciente.],
) <fig:t2_esquema>

=== Colocación del robot y del paciente

El robot se apoya en el suelo sobre un pedestal de altura $H = 0.10$ m. El paciente se encuentra de pie frente a él, en la postura de Codman (@fig:t2_escena). El sistema de la base {0} tiene el origen en el suelo, con $Z_0$ vertical hacia arriba y $X_0$ horizontal hacia el paciente. Como este mira el robot, su 'delante' es el sentido -$X_0$.

#figure(
  image("figuras/t2_escena_simple.pdf", width: 50%),
  caption: [Paciente y robot durante el ejercicio.],
) <fig:t2_escena>

La Tarea 1 da la trayectoria respecto al hombro, por lo que se decide la posición del mismo respecto al robot. En la postura de Codman el tronco está casi horizontal, así que el hombro queda aproximadamente a la altura de la cadera. Con las mismas proporciones antropométricas de la Tarea 1 @winter2009, la cadera está a $0.530 h$ del suelo. Se toma el hombre, que es el sujeto que dimensiona en la Tarea 1 por ser el más alto ($h = 1.74$ m), y resulta *$z_h = 0.92$ m*.

La distancia horizontal $x_h$ es una decisión de diseño. El robot debe trabajar lo más lejos posible de sus singularidades, que ocurren cuando el codo está completamente estirado o plegado. Si el hombro está demasiado cerca, los puntos más próximos obligan a plegar el codo y si está demasiado lejos, el extremo trasero del péndulo obliga a estirar el brazo. La @tab-t2_xh muestra el margen mínimo a las singularidades para cada distancia horizontal $x_h$, con $z_h = 0.92$ m y las longitudes $L_1 = L_2 = 0.42$ m elegidas en el apartado 2.1.2.. El margen crece hasta $x_h = 0.45$ m y después cae rápido. Se elige *$x_h = 0.44$* m, un centímetro antes del máximo, para no quedar en el borde de esa caída.

#figure(
  tabla((auto, auto), align: (center, center),
    ..encabezado[$x_h$ [m]][Margen [°]],
    [0.38], [36.0],
    [0.42], [38.7],
    [*0.44*], [*40.2*],
    [0.45], [40.9],
    [0.48], [27.8],
  ),
  caption: [Margen mínimo de $q_2$ a las singularidades en función de la distancia horizontal entre el robot y el hombro. En negrita, el valor elegido.],
) <tab-t2_xh>

Con el hombro en $(0.44, 0, 0.92)$ m, hay que expresar la trayectoria de la Tarea 1 en los ejes del robot. La Tarea 1 mide la posición $(x, z)$ de la empuñadura desde el hombro, con $x$ hacia delante del paciente y $z$ hacia arriba, mientras que el robot la mide desde ${0}$, en el suelo. En vertical basta con sumar la altura del hombro. En horizontal, como el paciente mira al robot, su sentido hacia delante es $-X_0$: cuando la mano avanza, se acerca al robot y $x_E$ disminuye. Por eso
$ x_E = 0.44 - x, quad y_E = 0, quad z_E = 0.92 + z. $ <eq:t2_cambio>
Por ejemplo, en el extremo delantero ($x = 0.298$ m) la empuñadura queda a $x_E = 0.142$ m del robot y en el trasero ($x = -0.302$ m), a $x_E = 0.742$ m. La coordenada $y_E$ es nula porque el balanceo y el robot están en el mismo plano.

=== Dimensiones de los eslabones

Las longitudes de los eslabones, $L_1$ y $L_2$ tienen que cumplir dos condiciones:

+ *Alcanzar toda la trayectoria.* La distancia $r$ de la empuñadura al eje de $q_1$ va de 0.288 m a 0.777 m con las medidas del hombre y de 0.329 m a 0.771 m con las de la mujer. El brazo plano solo llega a un punto si $|L_1 - L_2| < r < L_1 + L_2$, así que hace falta $L_1 + L_2 > 0.777$ m y $|L_1 - L_2| < 0.288$ m.
+ *Mantenerse lejos de las singularidades.* Con el codo totalmente estirado ($q_2 = 0°$) o plegado ($q_2 = -180°$), el robot pierde un grado de libertad (@sec:t2_singularidades). Conviene que $q_2$ quede lo más lejos posible de esos valores durante todo el ejercicio.

Para elegirlas se prueban todas las parejas $(L_1, L_2)$ entre 0.30 m y 0.60 m, de centímetro en centímetro. Para cada pareja se comprueba que alcanza las trayectorias de las dos personas y se calcula, con el teorema del coseno, el valor de $q_2$ en cada punto:
$ cos q_2 = (r^2 - L_1^2 - L_2^2) / (2 L_1 L_2). $
El margen de la pareja es lo más cerca que pasa $q_2$ de cualquiera de las dos singularidades. La @fig:t2_dimensionado muestra el margen de todas las parejas. El mejor, $40.6°$, se obtiene con un eslabón de 0.41 m y otro de 0.42 m; como el margen es simétrico en $L_1$ y $L_2$, da igual cuál vaya primero. Se redondea a $L_1 = L_2 = 0.42$ m, que pierde menos de medio grado (margen de $40.2°$), simplifica la fabricación y da un alcance máximo de 0.84 m.

#figure(
  image("figuras/t2_dimensionado.png", width: 70%),
  caption: [Margen mínimo de $q_2$ a las singularidades en función de $L_1$ y $L_2$. La zona en blanco no alcanza toda la trayectoria. La estrella es el diseño elegido.],
) <fig:t2_dimensionado>

=== Tabla DH

Los sistemas de referencia se colocan con el convenio estándar (@fig-t2_dh). El pedestal es una transformación fija, sin variable articular. Solo sube $H$ a lo largo de $Z_0$ y gira $90°$ alrededor de $X_0$ para dejar preparados los ejes del siguiente sistema. En la fila 1 se gira $q_1$ y se avanza $L_1$ a lo largo del primer eslabón. En la fila 2, como el siguiente eje de giro ($q_3$) va a lo largo del segundo eslabón y corta al de $q_2$, no hay desplazamiento porque el corte es en el mismo codo. El desfase de $-90°$ y $alpha_2=-90°$ giran el sistema para que $z_2$ apunte a lo largo del segundo eslabón. En la fila 3 se gira $q_3$ y se avanza $L_2$ a lo largo de $z_2$ hasta el centro de la empuñadura; por eso $L_2$ aparece como $d_3$ y no como $a_3$.

#figure(
  kind: image,
  grid(
    columns: (auto, 1fr),
    column-gutter: 1.5em,
    align: horizon,
    tabla((auto,) * 5, align: (left, center, center, center, center),
        ..encabezado[Eslabón][$theta_i$][$d_i$][$a_i$][$alpha_i$],
        [Pedestal], [$0$], [$H$], [$0$], [$90°$],
        [1], [$q_1$], [$0$], [$L_1$], [$0°$],
        [2], [$q_2 - 90°$], [$0$], [$0$], [$-90°$],
        [3], [$q_3$], [$L_2$], [$0$], [$0°$],
      ),
    image("figuras/t2_ejes_dh.png", width: 100%),
  ),
  caption: [Parámetros de Denavit–Hartenberg estándar (izquierda) y sistemas de referencia en la postura inicial, $q = [79.9°, -115.6°, 0°]$ (derecha). En rojo el eje $x$, en verde el $y$ y en azul el $z$, que es el eje de giro; ${2}$ (discontinuo) tiene el mismo origen que ${1}$.],
) <fig-t2_dh>

=== Límites articulares

Los límites de $q_1$ y $q_2$ son una decisión de diseño. Dejan unos 20° de holgura alrededor del recorrido del ejercicio. Además, el de $q_2$ es siempre negativo para mantener la configuración de codo arriba. El límite de $q_3$ es el giro de la empuñadura fijado en la Tarea 1: la trayectoria llega justo a $plus.minus 50°$, así que esta articulación no tiene holgura. La @tab:t2_limites los compara con lo que pide la trayectoria.


#figure(
  tabla((auto,) * 4, align: (left, center, center, center),
    ..encabezado[Articulación][Límite inferior [°]][Límite superior [°]][Trayectoria [°]],
    [$q_1$], [20], [150], [$[39.7, 130.5]$],
    [$q_2$], [$-160$], [$-20$], [$[-139.8, -44.6]$],
    [$q_3$], [$-50$], [50], [$[-50.0, 50.0]$],
  ),
  caption: [Límites articulares y recorrido de cada articulación durante el ejercicio.],
) <tab:t2_limites>








== Modelo cinemático directo

El modelo cinemático directo permite conocer la posición y la orientación de la empuñadura a partir de los valores de las articulaciones. Con él, se comprueba que la tabla DH es correcta y se obtiene el espacio de trabajo del robot. Se multiplican las matrices DH para obtener la cinemática directa simbólica, $T_0^3$: la posición de la empuñadura en función de $q_1, q_2$ y $q_3$. Con $s_1 = sin q_1$, $c_1 = cos q_1$, $s_(12) = sin(q_1 + q_2)$, $c_(12) = cos(q_1 + q_2)$, $s_3 = sin q_3$ y $c_3 = cos q_3$, se obtiene
$ T_0^3 = mat(
  s_(12) c_3, -s_(12) s_3, c_(12), L_1 c_1 + L_2 c_(12);
  s_3, c_3, 0, 0;
  -c_(12) c_3, c_(12) s_3, s_(12), H + L_1 s_1 + L_2 s_(12);
  0, 0, 0, 1
). $ <eq:t2_mcd>
La última columna da la posición de la empuñadura:
$ x_E = L_1 cos q_1 + L_2 cos(q_1 + q_2), quad
  y_E = 0, quad
  z_E = H + L_1 sin q_1 + L_2 sin(q_1 + q_2). $ <eq:t2_posicion>
La posición solo depende de $q_1$ y $q_2$. El ángulo $q_3$ aparece únicamente en la orientación, y la tercera columna, $z_2 = (c_(12), 0, s_(12))$, es el eje de giro de la empuñadura. Para comprobar el modelo se evalúa la cinemática directa en la postura inicial que se obtuvo en el apartado anterior. El resultado coincide con ese primer punto de la referencia $(x_E, y_E, z_E)=(0.415, 0, 0.268)$, confirmando que la cadena de transformaciones es correcta. 

=== Espacio de trabajo

Se recorren todas las combinaciones de $q_1$ y $q_2$ dentro de sus límites y se calcula dónde se queda la empuñadura. La nube de puntos son todos los sitios a los que puede llegar el robot. La @fig:t2_espacio muestra que la trayectoria y el volumen exigido por la Tarea 1 caen dentro del espacio de trabajo. 


#figure(
  grid(
    columns: (1fr, 1fr),
    column-gutter: 1em,
    align: horizon,
    image("figuras/t2_espacio_3d.png", width: 100%),
    image("figuras/t2_espacio_xz.png", width: 100%),
  ),
  caption: [Espacio de trabajo de la empuñadura en vista 3D (izquierda) y en el plano $X_0 Z_0$ (derecha), con el volumen necesario de la Tarea 1 y la trayectoria de referencia.],
) <fig:t2_espacio>

== Modelo cinemático inverso

El modelo cinemático inverso resuelve el problema contrario: dado el punto al que debe llegar la empuñadura, calcula los valores articulares necesarios. Aplicado a cada instante de la Tarea 1, da la referencia articular que deberán seguir los motores. 

=== Solución geométrica

Como la posición solo depende de $q_1$ y $q_2$, es como un robot 2R (@fig:t2_mci_geometrica). $q_2$ sale del triángulo $L_1, L_2$ y $r$ con el teorema del coseno. Llamando $x_p = x_E$ y $z_p = z_E - H$: 
$ cos q_2 = (x_p^2 + z_p^2 - L_1^2 - L_2^2) / (2 L_1 L_2), quad
  q_2 = op("atan2")(-sqrt(1 - cos^2 q_2), cos q_2), $ <eq:t2_q2>

Tiene dos soluciones: codo arriba ($q_2 < 0$) y codo abajo ($q_2 > 0$). Por otro lado, $q_1$ es la suma del ángulo de la recta de su eje a la empuñadura y del ángulo de esa recta y el eslabón 1. Finalmente, $q_3$ se obtiene directamente de la referencia, porque solo gira la empuñadura.

$ q_1 = op("atan2")(z_p, x_p) - op("atan2")(L_2 sin q_2, L_1 + L_2 cos q_2), quad
  q_3 = q_(3,"ref"). $ <eq:t2_q1q3>


#figure(
  grid(columns: (1fr, 1fr), gutter: 1em, align: horizon,
    figure(image("figuras/t2_mci_geometrica.png"), caption: [], kind: "sub", supplement: none, numbering: "(a)"),
    figure(image("figuras/t2_mci_soluciones.png"), caption: [], kind: "sub", supplement: none, numbering: "(a)"),
  ),
  caption: [Cinemática inversa. (a) Las variables articulares se obtienen geométricamente: $q_2$ con el teorema del coseno en el triángulo formado por $L_1$, $L_2$ y $r$; $q_1 = alpha + beta$, y $q_3$ directamente de la referencia. (b) Soluciones de codo arriba y codo abajo en la postura inicial.],
) <fig:t2_mci_geometrica>

Una vez validada la postura inicial, la solución de codo arriba se aplica punto a punto a todos los instantes de la trayectoria de referencia. En cada uno se toman los valores de referencia y se calculan $q_2$ y $q_1$ con las mismas expresiones geométricas. Así se obtiene la referencia articular $q_"ref" (t)$ que describe cómo debe moverse cada articulación durante todo el ejercicio (@fig:t2_mci). 

#figure(
  image("figuras/t2_articulares.png", width: 70%),
  caption: [Variables articulares a lo largo del ejercicio (codo arriba), con las dimensiones del hombre.],
) <fig:t2_mci>

=== Comprobación

Es necesario comprobar que cada articulación se quede dentro de sus límites y que el codo del robot no choque con el suelo. 

*Postura inicial.* Se ha validado de dos maneras:
- Se sustituyen las soluciones en el modelo directo (@eq:t2_posicion). 
- Se emplea el método numérico de mínimos cuadrados amortiguados (DLS), $Delta q = J^T (J J^T + lambda^2I)^(-1)K e$, partiendo de una postura alejada. Converge en 16 iteraciones, dando la misma solución que el método geométrico  $q = (79.86, -115.59, 0)°$.

*Trayectoria completa.* Se repite la comprobación sustituyendo las soluciones del modelo directo en todos los instantes de la trayectoria. 


La @fig:t2_mci_geometrica (b) muestra las dos soluciones en la postura inicial y la @fig:t2_mci, las variables articulares a lo largo del ejercicio. Todas quedan dentro de sus límites (@tab:t2_limites) y el codo del robot no baja de 0.37 m sobre el suelo.


== Jacobiano

El Jacobiano relaciona las velocidades articulares con las velocidades de la tarea: $dot(X)=J(q)dot(q)$, donde $X=[x_E, z_E, q_3]^T$. Su finalidad en este trabajo es pasar las velocidades y aceleraciones de la empuñadura de la Tarea 1 al espacio articular. Con ellas se obtiene cómo debe moverse cada motor, esencial para la Tarea 4. Además, mediante su determinante se localizan las configuraciones singulares del robot y sirve como base para el estudio de manipulabilidad. Se calcula de dos formas y se comprueba que ambas coinciden.

=== Jacobiano analítico

Se obtiene derivando la cinemática directa ($X = [x_E, z_E, q_3]$) respecto a $q_1, q_2$ y $q_3$. Tiene una estructura de bloques: una parte $2 times 2$ ($J_p$) que es el Jacobiano del brazo plano 2R y un 1 para $q_3$, que no influye en la posición.

$ J(q) = (partial X) / (partial q) = mat(
  -L_1 s_1 - L_2 s_(12), -L_2 s_(12), 0;
  L_1 c_1 + L_2 c_(12), L_2 c_(12), 0;
  0, 0, 1
) = mat(J_p, 0; 0, 1). $ <eq:t2_jacobiano>


=== Jacobiano geométrico
Para articulaciones de rotación con $z_b = z_1 = (0, -1, 0)$ y $z_2 = (c_(12), 0, s_(12))$: 

- *Velocidad lineal:* $J_(p,i) = z_(i-1) times (p_E - p_(i-1))$.
- *Velocidad angular:* $J_(o,i) = z_(i-1)$.

Las filas $x$ y $z$ de $J_p$ y la componente de la velocidad angular a lo largo del eje de la empuñadura, $z_2^T J_o$, coinciden exactamente con la @eq:t2_jacobiano. La tercera columna de $J_p$ es nula porque la empuñadura está sobre el eje de $q_3$.

=== Determinante
$ det J = L_1 L_2 sin q_2. $ <eq:t2_det>

Se utilizará en el siguiente apartado para el análisis de las singularidades.

=== Velocidades y aceleraciones articulares

A partir de la velocidad y aceleración de la empuñadura que da la Tarea 1, se calcula cómo deben moverse los motores:


$ dot(q) = J^(-1) dot(X), quad dot.double(q) = J^(-1) (dot.double(X) - dot(J) dot(q)). $ <eq:t2_diferencial>
Coinciden con las derivadas numéricas de $q(t)$ (@fig:t2_velocidades), con diferencias de $6 times 10^(-4)$ rad/s y $9 times 10^(-4)$ rad/s² debidas solo a las diferencias finitas. La @tab:t2_velocidades recoge los máximos, que usará la Tarea 4 para dimensionar los motores. La trayectoria articular completa se guarda en `tarea2/resultados/trayectoria_articular_hombre.csv`.

#figure(
  tabla((auto,) * 4,
    ..encabezado[][$q_1$][$q_2$][$q_3$],
    [$|dot(q)|_max$ [rad/s]], [0.773], [0.876], [0.776],
    [$|dot.double(q)|_max$ [rad/s²]], [1.045], [1.656], [0.944],
  ),
  caption: [Velocidades y aceleraciones articulares máximas durante el ejercicio.],
) <tab:t2_velocidades>

#figure(
  grid(columns: 2, gutter: 1em,
    figure(image("figuras/t2_velocidades.png"), caption: [Velocidades], kind: "sub", supplement: none, numbering: "(a)"),
    figure(image("figuras/t2_aceleraciones.png"), caption: [Aceleraciones], kind: "sub", supplement: none, numbering: "(a)"),
  ),
  caption: [Velocidades (a) y aceleraciones (b) articulares a lo largo del ejercicio, obtenidas con el Jacobiano: $dot(q) = J^(-1) dot(bold(X))$ y $dot.double(q) = J^(-1) (dot.double(bold(X)) - dot(J) dot(q))$. Las tres articulaciones repiten un patrón periódico en cada ciclo del balanceo. En (a), la línea discontinua es la derivada numérica de $q(t)$ obtenida en la cinemática inversa; coincide con la continua, lo que valida el Jacobiano.],
) <fig:t2_velocidades>

== Singularidades <sec:t2_singularidades>

Las singularidades son posturas en las que el robot pierde movilidad: hay direcciones en las que la empuñadura no se puede mover y para moverse cerca de ahí las articulaciones necesitarían velocidades enormes. Ocurren cuando $det J = 0$. 

=== Determinante simbólico

Según la @eq:t2_det, el Jacobiano solo pierde rango cuando $sin q_2 = 0$:

- $q_2 = 0°$: brazo estirado, en el borde exterior del espacio de trabajo.
- $q_2 = plus.minus 180°$: brazo plegado, en el borde interior.

Las dos son singularidades de frontera. El determinante no depende de $q_1$ ni de $q_3$, de modo que el giro de la empuñadura nunca provoca singularidades.

=== Determinante en la trayectoria

A lo largo de la trayectoria, $q_2$ varía entre $-139.8°$ y $-44.6°$ (@fig:t2_singularidades). Quedan $44.6°$ de margen hasta el brazo estirado, en el extremo trasero del balanceo, y $40.2°$ hasta el brazo plegado, en el delantero. Esto se debe a que el robot está delante del paciente: cuando la mano avanza, la empuñadura se acerca a la base y el brazo se pliega. El valor absoluto del determinante va de 0.114 m² a 0.176 m², es decir, no baja del 64.5 % de su máximo posible, $L_1 L_2$. La trayectoria no pasa por ninguna singularidad.

#figure(
  grid(columns: 2, gutter: 0.5em,
    figure(image("figuras/t2_det.png"), caption: [Determinante del Jacobiano], kind: "sub", supplement: none, numbering: "(a)"),
    figure(image("figuras/t2_q2_singularidades.png"), caption: [Ángulo del codo $q_2$], kind: "sub", supplement: none, numbering: "(a)"),
  ),
  caption: [Determinante del Jacobiano y ángulo del codo a lo largo del ejercicio, con las configuraciones singulares.],
) <fig:t2_singularidades>

== Manipulabilidad

La manipulabilidad mide la facilidad con la que el robot mueve la empuñadura en cada postura. Cuanto más alta, mejor será la manipulabilidad. Sin embargo, si vale cero, el robot está en una singularidad.

=== Índices en la trayectoria

*Velocidad.* Se usan los índices de Yoshikawa @yoshikawa1985 para velocidad ($mu_v$) y fuerza ($mu_f$):

$ mu_v = sqrt(det(J J^T)) = L_1 L_2 |sin q_2|, quad mu_f = 1 / mu_v. $ <eq:t2_manipulabilidad>
Durante el ejercicio, $mu_v$ va de 0.114 a 0.176 m²,  y $mu_f$ va de 5.7 a 8.8 m⁻². La @fig:t2_indices muestra su evolución y se puede ver que son opuestos. Donde el robot mueve la empuñadura con más velocidad, puede hacer menos fuerza y viceversa.

#figure(
  image("figuras/t2_indices_manip.png", width: 75%),
  caption: [Índices de manipulabilidad de velocidad y de fuerza a lo largo del ejercicio.],
) <fig:t2_indices>

=== Mapa de manipulabilidad

Se recorre todo el espacio de trabajo (de codo arriba) y se colorea cada punto según su $mu_v$. Encima, se dibuja en blanco la trayectoria (@fig:t2_manipulabilidad). Se puede comprobar que el ejercicio pasa por la zona de manipulabilidad alta, lejos de los bordes, que es donde se encuentran las singularidades. 

#figure(
  image("figuras/t2_mapa_yoshikawa.png", width: 75%),
  caption: [Manipulabilidad $mu_v$ en el espacio de trabajo (rama de codo arriba) y trayectoria de la empuñadura, en blanco.],
) <fig:t2_manipulabilidad>

=== Elipses de manipulabilidad

Las elipses de manipulabilidad muestran cómo responde el robot en cada dirección. Se dibujan siete instantes repartidos a lo largo de la trayectoria. Solo se usa la parte de posición del Jacobiano, $J_p (2 times 2)$, porque $q_3$ no desplaza. 

- *Elipse de velocidad:* indica hacia dónde puede mover el robot la empuñadura con más facilidad. Sus ejes son los autovectores de $J_p J_p^T$ y sus semiejes la raíz de los autovalores. Si los motores giran a una velocidad dada, la empuñadura se mueve más rápido en la dirección del eje largo (@fig:t2_elipses). Las elipses salen casi verticales, por lo que el robot mueve la empuñadura con más facilidad en vertical que a lo largo del balanceo.

- *Elipse de fuerza:* tiene los mismos ejes pero longitudes invertidas. Donde el robot se mueve con dificultad, resiste bien a los empujes. Por eso salen las elipses giradas $90°$ respecto a las de velocidad. 

- *Isotropía:* es el cociente entre el semieje menor y mayor. Vale 1 si es un círculo, es decir, si el robot se comporta igual en todas direcciones, y tiende a cero cuando se acerca a una singularidad. A lo largo del ejercicio va de 0.16 a 0.62. Es más baja en el extremo trasero del balanceo, donde el brazo está más estirado, pero nunca llega a anularse.


#figure(
  grid(columns: 2, gutter: 0.02fr,
    figure(image("figuras/t2_elipses_velocidad.png"), caption: [Velocidad], kind: "sub", supplement: none, numbering: "(a)"),
    figure(image("figuras/t2_elipses_fuerza.png"), caption: [Fuerza], kind: "sub", supplement: none, numbering: "(a)"),
  ),
  caption: [Elipses de manipulabilidad de la empuñadura en siete instantes del ejercicio (escaladas para dibujarlas).],
) <fig:t2_elipses>

== Limitaciones

- La altura del hombro se ha estimado con proporciones antropométricas, suponiendo el tronco horizontal, y se ha fijado con las medidas del hombre. Con la altura real del hombro de la mujer (0.86 m), el margen a las singularidades sigue siendo de $39.2°$, así que el mismo robot sirve para los dos sin moverlo. Si el paciente se coloca en otro sitio, hay que comprobar de nuevo el alcance y el margen; con unos $40°$, el robot tolera desplazamientos moderados.
- El eje de $q_3$ sigue el segundo eslabón del robot, no el antebrazo del paciente. Durante el ejercicio, el ángulo entre ambos varía entre $62°$ y $125°$. Por tanto, el giro de la empuñadura no es una pronosupinación pura. Con tres grados de libertad no se puede colocar la mano en el plano y, a la vez, alinear el eje de giro con el antebrazo.
- El sentido positivo de $q_3$ en el robot debe coincidir con el de la Tarea 1. Se fija al montar el actuador.
- La trayectoria de $q_3$ llega justo a su límite de $plus.minus 50°$, así que esa articulación no tiene holgura. Si se quiere margen, el actuador debería permitir algo más, por ejemplo $plus.minus 60°$, manteniendo $plus.minus 50°$ como recorrido del ejercicio.
- El robot solo mueve la empuñadura en el plano del balanceo ($y_E = 0$). No puede seguir desviaciones laterales del paciente, como las de $plus.minus 5$ cm que la Tarea 1 incluye en el volumen de trabajo; esas desviaciones tendrían que absorberse con el agarre o la colocación del paciente.
- Las elipses de velocidad son casi verticales en todo el recorrido, mientras que la trayectoria es casi horizontal. El robot mueve la empuñadura con más facilidad en vertical que a lo largo del balanceo, y la isotropía baja hasta 0.16 en el extremo trasero. A cambio, resiste mejor las fuerzas en la dirección del balanceo. Las velocidades articulares necesarias son moderadas (@tab:t2_velocidades), así que no limita el ejercicio, pero conviene tenerlo en cuenta en el control.

Además, el diseño mecánico de la Tarea 3 tiene que partir de las longitudes obtenidas aquí, $L_1 = L_2 = 0.42$ m, y del centro de la empuñadura sobre el eje de $q_3$.

// Referencias de esta sección (en la memoria completa irán con las de la Tarea 1)
#bibliography(bytes("@book{winter2009,
  author    = {David A. Winter},
  title     = {Biomechanics and Motor Control of Human Movement},
  edition   = {4},
  publisher = {John Wiley \& Sons},
  address   = {Hoboken, NJ},
  year      = {2009}
}
@article{yoshikawa1985,
  author  = {Tsuneo Yoshikawa},
  title   = {Manipulability of robotic mechanisms},
  journal = {The International Journal of Robotics Research},
  volume  = {4},
  number  = {2},
  pages   = {3--9},
  year    = {1985}
}"), title: "Referencias", style: "ieee")

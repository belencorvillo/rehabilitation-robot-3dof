# Tarea 2 · Diseño cinemático

Robot RRR de efector final para el ejercicio pendular de Codman (Pendulum Swing), con pedestal en el suelo y el paciente de pie, mirando al robot. La trayectoria es la referencia de la Tarea 1 (`../tarea1/resultados/referencia_hombre.csv`).

## Cómo ejecutar
Abre MATLAB **en esta carpeta** (`tarea2/`) para que encuentre el CSV de la Tarea 1. Después ejecuta `T2_0_ejecutar_todo.m` o cada script por separado. Todos cargan `T2_parametros` al empezar y, si les falta lo que generan los anteriores, ejecutan ellos mismos esos scripts.

| Script | Punto |
|---|---|
| `T2_parametros.m` | Datos: dimensiones, límites articulares, colocación del paciente y trayectoria de la Tarea 1 |
| `T2_1_arquitectura.m` | 1. Arquitectura, tabla DH y dimensionado de L1 y L2 |
| `T2_2_cinematica_directa.m` | 2. Cinemática directa simbólica (`getT01`, `getT02`, `getFkine`) y espacio de trabajo |
| `T2_3_cinematica_inversa.m` | 3. Cinemática inversa geométrica (2 soluciones), aplicada a toda la trayectoria y comprobada con el método iterativo DLS de clase |
| `T2_4_jacobiano.m` | 4. Jacobiano analítico y geométrico, determinante, velocidades y aceleraciones articulares. Exporta `resultados/trayectoria_articular_hombre.csv` |
| `T2_5_singularidades.m` | 5. Singularidades a lo largo de la trayectoria |
| `T2_6_manipulabilidad.m` | 6. Manipulabilidad: μv y μf, mapa de calor de Yoshikawa y elipses de velocidad y fuerza |

## 1. Arquitectura
- Base en el suelo con el eje Z0 vertical, el eje X0 hacia el paciente y un pedestal fijo de altura **H = 0,10 m**.
- **q1 (hombro)** y **q2 (codo)**: ejes horizontales paralelos a Y0, así que los eslabones 1 y 2 giran en el plano XZ. Forman un brazo plano como el 2 DOF de clase y llevan la empuñadura adelante y atrás.
- **q3 (muñeca)**: eje a lo largo del eslabón 2. Gira la empuñadura (pronosupinación).
- El **centro de la empuñadura está sobre el eje de q3**. Así, girar q3 cambia la orientación de la mano pero no la desplaza, y la trayectoria plana de la Tarea 1 (y = 0) se sigue exactamente. Por eso desaparece el L3 de la versión anterior.
- Colocación del paciente: hombro en **(0,44; 0; 0,92) m** respecto a la base, mirando al robot. Su "delante" es −X0.
  - z = 0,92 m: en la postura de Codman el hombro queda a la altura de la cadera, 0,530·h (Winter, 2009, mismas proporciones que la Tarea 1), con h = 1,74 m del hombre.
  - x = 0,44 m: maximiza el margen a las singularidades con L1 = L2 = 0,42 m (máximo 40,9º en 0,45 m; a partir de 0,46 m cae rápido).

### Tabla DH estándar [θ, d, a, α]
| Fila | θ | d | a | α |
|---|---|---|---|---|
| Pedestal (fija) | 0 | H | 0 | 90º |
| 1 | q1 | 0 | L1 | 0 |
| 2 | q2 − 90º | 0 | 0 | −90º |
| 3 | q3 | L2 | 0 | 0 |

### Dimensionado: L1 = L2 = 0,42 m
La distancia de la empuñadura al eje de q1 va de 0,288 a 0,777 m (hombre) y de 0,329 a 0,771 m (mujer). Una búsqueda en rejilla de L1 y L2 entre 0,30 y 0,60 m maximiza el margen mínimo de q2 a las dos singularidades. El óptimo está en L1 = 0,42 y L2 = 0,41 m, con un margen de 40,6º. Se redondea a L1 = L2 = 0,42 m, con un margen de 40,2º y un alcance de 0,84 m.

### Límites articulares
| | Mín. | Máx. | Trayectoria |
|---|---|---|---|
| q1 | 20º | 150º | [39,7º; 130,5º] |
| q2 | −160º | −20º | [−139,8º; −44,6º] |
| q3 | −50º | 50º | [−50º; 50º] (límite de la Tarea 1) |

## 2. Cinemática directa
```
x_E = L1·cos(q1) + L2·cos(q1+q2)
y_E = 0
z_E = H + L1·sin(q1) + L2·sin(q1+q2)
```
q3 solo aparece en la orientación (columnas 1 y 2 de R03).

## 3. Cinemática inversa (método geométrico)
Variables de la tarea: **X = [x_E; z_E; q3]**, la misma estructura que el ejemplo 3 DOF de clase (posición + ángulo).
- cos q2 = (xp² + zp² − L1² − L2²) / (2·L1·L2), con xp = x_E y zp = z_E − H. Codo arriba si sin q2 < 0.
- q1 = atan2(zp, xp) − atan2(L2·sin q2, L1 + L2·cos q2)
- q3 = q3 de la referencia

Se usa **codo arriba**. Con codo abajo, el codo quedaría bajo el suelo: en el primer punto, q1 = −35,7º. Error de la cinemática inversa en toda la trayectoria: 2,8e-16 m. El método iterativo DLS llega a la misma solución en 16 iteraciones. La altura mínima del codo del robot es de 0,37 m.

## 4. Jacobiano
- Analítico: `jacobian([x_E; z_E; q3], [q1 q2 q3])`, con la forma J = [Jp 0; 0 0 1]. La pronosupinación está desacoplada.
- Geométrico (6x3, en la empuñadura): las filas x y z de Jp y la componente z2ᵀ·Jo coinciden exactamente con el analítico (la diferencia simbólica es 0).
- **det(J) = L1·L2·sin(q2)**
- qd = J⁻¹·Xd y qdd = J⁻¹·(Xdd − J̇·qd). Coinciden con las derivadas numéricas (diferencias de 6e-4 rad/s y 9e-4 rad/s²).

| | q1 | q2 | q3 |
|---|---|---|---|
| \|qd\| máx. [rad/s] | 0,773 | 0,876 | 0,776 |
| \|qdd\| máx. [rad/s²] | 1,045 | 1,656 | 0,944 |

Son datos para la Tarea 4. `resultados/trayectoria_articular_hombre.csv` guarda q, qd y qdd cada 5 ms para las Tareas 3 a 6.

## 5. Singularidades
det(J) = L1·L2·sin(q2) solo se anula con q2 = 0º (brazo estirado, límite exterior) o q2 = ±180º (brazo plegado, límite interior). **q3 nunca provoca singularidades.**

A lo largo de la trayectoria, |det(J)| va de 0,114 a 0,176 m² (como mínimo, el 64,5 % del máximo posible, L1·L2). El margen es de 44,6º a la singularidad de brazo estirado y de 40,2º a la de brazo plegado. No hay ninguna singularidad.

## 6. Manipulabilidad
- **Índices:** μv = L1·L2·|sin q2|, con mínimo 0,114, media 0,148 y máximo 0,176 (el máximo posible). μf = 1/μv, entre 5,7 y 8,8.
- **Mapa de Yoshikawa** en el plano XZ (rama de codo arriba): la trayectoria cae en la zona de manipulabilidad alta.
- **Elipses de velocidad y fuerza** en 7 puntos. En toda la trayectoria, la isotropía va de 0,16 a 0,62. Es más baja en el extremo trasero del balanceo, donde el brazo está más estirado.

## Decisiones de diseño que hay que validar con el grupo
1. **L1 = L2 = 0,42 m**. La Tarea 3 (CAD e inercias) tiene que partir de estas medidas.
2. **Centro de la empuñadura sobre el eje de q3** (sin desplazamiento lateral).
3. **Hombro del paciente en (0,44; 0; 0,92) m**: altura a partir de la Tarea 1 y distancia horizontal por margen a singularidades.
4. **Codo arriba** y límites de q1 y q2 de la tabla.
5. **Signo de q3**: se toma igual que el de la Tarea 1 (positivo en sentido horario mirando del hombro a la mano). Hay que fijar el sentido de montaje del motor para que coincida.
6. **Eje de q3 frente al antebrazo del paciente:** el eje de q3 (a lo largo del eslabón 2) forma entre 62º y 125º con el antebrazo del paciente a lo largo de la trayectoria. Por eso el giro de q3 no es una pronosupinación pura del antebrazo. Es una limitación de esta arquitectura de 3 GDL que conviene comentar en la memoria.

## Nota de compatibilidad
Los scripts están en el estilo MATLAB de clase (`T_DH` como función anónima, `matlabFunction`, `jacobian`, `simplify`, `readmatrix`) y se han probado en GNU Octave 8.4 con el paquete symbolic. En Octave hizo falta cambiar algunas llamadas por un fallo con matrices simbólicas, sin tocar los scripts de esta carpeta. En MATLAB funcionan tal cual.

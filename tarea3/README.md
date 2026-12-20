# Tarea 3 · Diseño mecánico y modelo dinámico

Diseño en Autodesk Fusion del robot definido en la Tarea 2 y cálculo de los pares que necesita cada articulación durante el ejercicio. La explicación completa está en la [memoria](../memoria/section/tarea3.tex).

![Robot en las tres posturas principales del ejercicio](../memoria/figuras/t3_cad.png)

## Qué hay en cada sitio

| Archivo | Contenido |
|---|---|
| [`parametros.json`](parametros.json) | Cotas, límites, masas, centros de masas, inercias y comprobaciones, extraídos del CAD |
| [`parametros_tarea3.m`](parametros_tarea3.m) | Lee el JSON y pasa los datos a los ejes DH de la Tarea 2 |
| [`dinamica_inversa.m`](dinamica_inversa.m) | Pares, `M`, `C` y `G` para un estado `q`, `dq`, `ddq` |
| [`modelo_dinamico_EL.m`](modelo_dinamico_EL.m) | Derivación simbólica con Euler–Lagrange y contraste con las otras dos funciones |
| [`newton_euler.m`](newton_euler.m) | Dinámica inversa con el algoritmo recursivo de Newton–Euler. Admite una fuerza del paciente en la empuñadura |
| [`ejecutar_tarea3.m`](ejecutar_tarea3.m) | Calcula toda la trayectoria, hace las comprobaciones y genera las cifras de la memoria |
| [`resultados/`](resultados) | Series de [hombre](resultados/dinamica_hombre.csv) y [mujer](resultados/dinamica_mujer.csv), y [resumen](resultados/resumen.json) |
| [`cad/`](cad) | Modelo [`Robot_3GDL.f3d`](cad/Robot_3GDL.f3d), archivos STEP y scripts |

## Calcular los pares

En MATLAB, desde la raíz del repositorio:

```matlab
addpath('tarea3')
[resumen, series] = ejecutar_tarea3();
```

Usa las trayectorias de la Tarea 1 y comprueba que los ángulos, velocidades y aceleraciones coinciden con los de la Tarea 2. Escribe `resultados/`, `memoria/generado/tarea3.tex` y la gráfica de pares. La derivación simbólica se comprueba aparte (necesita Symbolic Math Toolbox):

```matlab
modelo_dinamico_EL();
```

Para usar el modelo en el control (vectores columna, en rad, rad/s y rad/s²; pares de salida en N·m):

```matlab
p = parametros_tarea3();        % parametros_tarea3(0) para el robot sin paciente
[tau, M, C, G] = dinamica_inversa(q, dq, ddq, p);
```

## Cambiar el CAD

1. En Fusion: **Utilidades > Complementos > Scripts y complementos**, botón **+**, elegir la carpeta `tarea3/cad/actualizar_robot` y ejecutarlo. Trabaja sobre una copia del modelo: aplica las cotas y los topes, coloca el robot en las posturas del ejercicio y del borde del volumen de trabajo, y busca interferencias. Solo si todo es correcto actualiza `parametros.json`, el `.f3d`, los STEP y las imágenes. El resultado queda en `tarea3/cad/actualizar_robot.log`.
2. `python tarea3/cad/componer_figuras.py` (necesita Pillow) para renovar las figuras de la memoria.
3. Repetir `ejecutar_tarea3` en MATLAB y compilar la memoria.

## Datos para las siguientes tareas

- **Ángulos.** Son los de la Tarea 2. En las articulaciones de Fusion, `q1` y `q2` tienen el signo contrario, y `q3`, el mismo.
- **Simscape.** Usar las masas e inercias de `componentes` en `parametros.json`. Cada componente ya incluye el motor que lleva montado: no hay que sumarlo otra vez.
- **Motores.** Sus masas (2.185, 1.015 y 0.491 kg) son aproximadas y no hay que actualizarlas al elegir los motores en la Tarea 4.
- **Inercia de los rotores.** `dinamica_inversa` supone actuadores ideales. Para incluirla, sumar `p.Mm*ddq`. Con los motores de referencia y reducciones de 100, 100 y 50, el par máximo del hombro pasa de 45.7 a 49.6 N·m. Al elegir otro motor, cambiar `p.I_rotor` y `p.n_reductor` en `parametros_tarea3.m`.
- **Perturbaciones del paciente.** `newton_euler(q,dq,ddq,p,p.g,F)` da el par con una fuerza `F` en la empuñadura, en los ejes `{0}` (x hacia el paciente, y hacia arriba). Una fuerza de 10 N exige hasta 7.8 N·m en el hombro y 4.2 N·m en el codo.
- **Brazo del paciente.** Masa puntual de 3.7 kg en el centro de la empuñadura: miembro superior completo de un adulto de 75 kg.
- **Muñeca.** Su par no incluye la resistencia del paciente al giro. No conviene elegir ese motor solo con el valor de la tabla.

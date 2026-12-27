# Tarea 5 · Entorno de simulación

Gemelo digital del robot en Simscape Multibody, con la geometría y las inercias del CAD, los actuadores elegidos y la carga del brazo del paciente. La explicación completa está en la [memoria](../memoria/section/tarea5.tex).

![El robot simulado en las tres posturas principales del ejercicio](../memoria/figuras/t5_simulacion.png)

## Qué hay en cada sitio

| Archivo | Contenido |
|---|---|
| [`parametros_tarea5.m`](parametros_tarea5.m) | Reúne en `T5` los datos del diseño mecánico, la trayectoria y los actuadores |
| [`construir_robot.m`](construir_robot.m) | Crea la parte mecánica, común a los tres modelos |
| [`construir_inversa.m`](construir_inversa.m) | Crea `robot_inversa.slx`: movimiento impuesto, se miden los pares |
| [`construir_directa.m`](construir_directa.m) | Crea `robot_directa.slx`: los motores mueven el robot |
| [`ejecutar_inversa.m`](ejecutar_inversa.m) | Simula al hombre y a la mujer, y compara con el modelo dinámico y el dimensionado de actuadores |
| [`ejecutar_directa.m`](ejecutar_directa.m) | Prueba la respuesta a una fuerza externa y a los pares calculados, sin controlador |
| [`resultados_tarea5.m`](resultados_tarea5.m) | Ejecuta todo, comprueba el paso del solver y genera las series y las gráficas |
| [`robot_mecanico.slx`](robot_mecanico.slx) | Robot sin motores: al simularlo, cae por su peso |
| [`resultados/`](resultados) | Series de [hombre](resultados/simscape_hombre.csv) y [mujer](resultados/simscape_mujer.csv), y [resumen](resultados/resumen.json) |
| [`robot_inversa.mp4`](robot_inversa.mp4) | Vídeo del ejercicio completo |

## Cómo ejecutar

Necesita Simulink, Simscape y Simscape Multibody. En MATLAB, desde la raíz del repositorio:

```matlab
addpath('tarea5')
resumen = resultados_tarea5();
```

Tarda unos 2 minutos. Las gráficas se guardan en `memoria/figuras/` (`t5_pares.pdf`, `t5_motores.pdf` y `t5_directa.pdf`). Si no coinciden los pares, la posición de la mano o la respuesta a la fuerza, se detiene con un error.

Los datos se leen al simular, así que un cambio de masas o de motores no obliga a tocar los modelos. Si cambia algún `construir_*.m`, hay que volver a ejecutarlo para regenerar su `.slx`.

## Resultados

| | Par máximo [N·m] | Diferencia con Euler–Lagrange [N·m] | Corriente máxima [A] | Tensión máxima [V] |
|---|---:|---:|---:|---:|
| Hombro | 45.71 | 1.6e-4 | 3.09 | 17.7 |
| Codo | 19.74 | 4.9e-5 | 2.55 | 10.6 |
| Muñeca | 0.043 | 2.2e-7 | 0.13 | 1.5 |

Se toma el mayor valor de las dos trayectorias. Sin controlador, el robot se desvía 1° de la referencia a los 3.8 s: el ejercicio exige un control en bucle cerrado.

## Usar el modelo en el control

El punto de partida es `robot_directa.slx`. Al abrirlo se cargan los datos en `T5`.

| Señal | Bloque | Contenido |
|---|---|---|
| Entrada | `PARES` | Pares pedidos en hombro, codo y muñeca [N·m]. **Sustituir este bloque por el controlador** |
| Entrada | `FUERZA_PACIENTE` | Fuerza en la mano `[Fx Fy Fz]` [N], en los ejes de la base: x hacia el paciente, z hacia arriba. Por defecto es cero; se define en `T5.F` |
| Salida | `SENSORES` | Ángulos `q` [rad], velocidades `dq` [rad/s] y posición de la mano [m] |

- **Referencia.** `T5.t`, `T5.q`, `T5.dq` y `T5.ddq`. Para la mujer, `T5 = parametros_tarea5('mujer')`.
- **Límite de par.** Cada motor ya satura el suyo: 110, 57 y 8.1 N·m.
- **Inercia de los rotores.** Está en el modelo. Un control que use la dinámica debe sumarla a `M`: 5.342, 0.900 y 0.0113 kg·m².
- **Rendimiento del reductor.** No afecta al movimiento, solo al cálculo de la corriente y la tensión.
- **Topes.** No están modelados. Conviene vigilar los límites articulares al probar el control.

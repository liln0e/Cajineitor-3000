# Documentación técnica

Explicación del diseño del Cajineitor 3000 y de cada análisis cinemático. La versión entregada está en la [memoria en PDF](docs/Memoria_Cajineitor3000.pdf), y la [propuesta inicial](docs/Propuesta_Cajineitor3000.pdf) y la [presentación](docs/Presentacion_Cajineitor3000.pptx) también están en [`docs/`](docs).

> Algunos resultados de esta página tienen errores de modelado que encontramos al revisar el código más tarde. Están explicados en [análisis de errores y mejoras](analisis_y_mejoras.md).

## Índice

- [Idea y justificación](#idea-y-justificación)
- [Diseño y dimensiones](#diseño-y-dimensiones)
- [Grados de libertad](#grados-de-libertad)
- [Ejes helicoidales del modelo](#ejes-helicoidales-del-modelo)
- [Modelo YAML → URDF](#modelo-yaml--urdf)
- [Matriz jacobiana](#matriz-jacobiana)
- [Configuraciones singulares](#configuraciones-singulares)
- [Elipsoides de manipulabilidad y fuerza](#elipsoides-de-manipulabilidad-y-fuerza)
- [Cinemática directa](#cinemática-directa)
- [Cinemática inversa](#cinemática-inversa)
- [Conclusión](#conclusión)

---

## Idea y justificación

En los grandes almacenes, colocar y retirar cajas de estanterías altas es lento y repetitivo. El **Cajineitor 3000** automatiza esa tarea con una base que recorre el pasillo sobre un carril y un brazo que llega a distintas alturas, para aprovechar mejor el espacio en vertical y reducir los errores humanos en la gestión del inventario.

## Diseño y dimensiones

| Diseño conceptual | Render acotado |
|---|---|
| ![Diseño conceptual](assets/diseno_conceptual.jpg) | ![Render acotado](assets/render_acotado.png) |

- **Base fija:** carril de acero de **3 m** de largo, por el que desliza la base móvil.
- **Base móvil:** bloque de 0,7 × 0,7 × 0,7 m.
- **Base giratoria:** cilindro de 0,1 m de alto sobre el que gira todo el brazo.
- **Brazo:** cuatro tramos de **0,5 m**, uno de ellos telescópico, unos 2 m en total.
- **Pinza:** de dos dedos, pensada para cajas de distintos tamaños. En una versión real llevaría sensores de presión para no dañar el producto.

El modelo 3D y el render se hicieron en **Blender** ([vídeo](assets/videos/render_blender.mp4)).

## Grados de libertad

El robot es un **PRPRRR**:

| # | Articulación | Tipo | Eje | Límites |
|---|---|---|---|---|
| 1 | Carril | Prismática | x | 0 – 2,3 m |
| 2 | Giro de la base | Revolución | z | ±3,14 rad |
| 3 | Columna telescópica | Prismática | z | 0 – 0,5 m |
| 4 | Hombro | Revolución | y | ±1,57 rad |
| 5 | Codo | Revolución | y | ±1,57 rad |
| 6 | Muñeca | Revolución | y | ±1,57 rad |

<p align="center"><img src="assets/calculo_gdl.jpg" alt="Cálculo de los grados de libertad con la fórmula de Grübler" width="300"></p>

Con la fórmula de Grübler, con *m* = 6 (espacio 3D), *N* = 7 eslabones y *J* = 6 articulaciones de 1 GDL:

**GDL = m·(N − 1 − J) + Σ fᵢ = 6·(7 − 1 − 6) + 6 = 6**

Estos 6 GDL son de **movilidad** del mecanismo (6 articulaciones independientes), no del espacio de la tarea. Como la columna y los tres giros paralelos solo mueven la pinza dentro del plano del brazo, el extremo tiene como mucho **5** direcciones de movimiento independientes: le falta el giro alrededor del eje horizontal contenido en ese plano. Se explica en el [punto 9 del análisis](analisis_y_mejoras.md#9-el-extremo-tiene-como-mucho-5-direcciones-independientes).

## Ejes helicoidales del modelo

Esta tabla no estaba en la memoria: la hemos calculado al revisar el proyecto, a partir de los `origin` y `axis` de [`robot.yaml`](codigo/robot.yaml) (todos con `rpy` = 0), y es la que deberían usar los scripts. Los scripts entregados usan otros ejes, como se explica en el [análisis](analisis_y_mejoras.md).

- **Marco de referencia:** el marco fijo {s} es el del eslabón `base_fija`, la raíz del URDF, con origen en el centro del carril en *x* e *y*, *z* hacia arriba y *x* a lo largo del carril. Los ejes están expresados en ese marco, con todas las articulaciones a 0.
- **Convención:** S = (ω, *v*), con la parte angular primero, como en *Modern Robotics*. Para las de revolución, *v* = −ω × *q*, donde *q* es un punto del eje; para las prismáticas, S = (0, *v*).
- **Unidades:** metros y radianes.

| # | Articulación | Tipo | Punto *q* del eje (m) | ω | *v* | S<sub>i</sub> = (ω, *v*) |
|---|---|---|---|---|---|---|
| 1 | Carril | P | (−1,15; 0; 0) | (0, 0, 0) | (1, 0, 0) | (0, 0, 0, 1, 0, 0) |
| 2 | Giro de la base | R | (−1,15; 0; 0,7) | (0, 0, 1) | (0; 1,15; 0) | (0, 0, 1, 0, 1,15, 0) |
| 3 | Columna telescópica | P | (−1,15; 0; 0,8) | (0, 0, 0) | (0, 0, 1) | (0, 0, 0, 0, 0, 1) |
| 4 | Hombro | R | (−1,15; 0; 1,3) | (0, 1, 0) | (−1,3; 0; −1,15) | (0, 1, 0, −1,3, 0, −1,15) |
| 5 | Codo | R | (−1,15; 0; 1,8) | (0, 1, 0) | (−1,8; 0; −1,15) | (0, 1, 0, −1,8, 0, −1,15) |
| 6 | Muñeca | R | (−1,15; 0; 2,3) | (0, 1, 0) | (−2,3; 0; −1,15) | (0, 1, 0, −2,3, 0, −1,15) |

Tomando como extremo el origen del eslabón `pinza` (la base de la pinza; los ganchos llegan hasta 0,25 m por encima en *z*), la configuración de reposo es:

```txt
    | 1  0  0  −1,15 |
M = | 0  1  0   0    |
    | 0  0  1   2,3  |
    | 0  0  0   1    |
```

y la cinemática directa es *T*(θ) = e^[S₁]θ₁ ··· e^[S₆]θ₆ · *M*, con θ₁ y θ₃ en metros y el resto en radianes.

## Modelo YAML → URDF

- [`robot.yaml`](codigo/robot.yaml) describe los **10 eslabones**: base fija, base móvil, base giratoria, cuatro tramos del brazo, pinza y dos ganchos. De cada uno da la geometría (caja o cilindro), la posición y el color. También describe las **9 uniones**, con su tipo, padre, hijo, origen, eje y límites.
- [`yaml2urdf.py`](codigo/yaml2urdf.py), basado en el script de la asignatura, convierte el YAML en [`robot.urdf`](codigo/robot.urdf), que se puede abrir en cualquier visor URDF para mover las articulaciones.

<p align="center"><img src="assets/simulacion_urdf.gif" alt="Modelo URDF moviendo sus articulaciones en el visor" width="520"></p>

## Matriz jacobiana

La matriz jacobiana relaciona las velocidades de las articulaciones con la velocidad del extremo del robot (el *twist* espacial). Sirve para controlar el movimiento y para detectar las configuraciones singulares, en las que el robot pierde movilidad.

[`jacobiana.py`](codigo/jacobiana.py) lee los ejes y posiciones de `robot.yaml` y calcula las matrices de rotación con la fórmula de Rodrigues. Para cada articulación construye la columna (ω, q × ω), y muestra la jacobiana simbólica y evaluada con todas las articulaciones en 0, en π/2 y en π.

| | |
|---|---|
| ![Jacobiana 1](resultados/jacobiana/jacobiana_1.jpg) | ![Jacobiana 2](resultados/jacobiana/jacobiana_2.jpg) |

## Configuraciones singulares

Una configuración singular es una postura en la que el robot pierde grados de libertad, es decir, en la que no puede moverse ni hacer fuerza en alguna dirección. Se detecta cuando el **determinante de la jacobiana es 0**.

[`configuraciones_singulares.py`](codigo/configuraciones_singulares.py) calcula la jacobiana simbólica y su determinante. Las capturas muestran tres posturas en las que se mueve una sola articulación del brazo (t3, t4 o t5) y las demás están a 0:

| Articulación | Terminal | Visor URDF |
|---|---|---|
| t3 | ![Terminal T3](resultados/singularidades/terminal_T3.png) | ![Visor T3](resultados/singularidades/visor_T3.png) |
| t4 | ![Terminal T4](resultados/singularidades/terminal_T4.png) | ![Visor T4](resultados/singularidades/visor_T4.png) |
| t5 | ![Terminal T5](resultados/singularidades/terminal_T5.png) | ![Visor T5](resultados/singularidades/visor_T5.png) |

> Con el modelo del script, det(*J*) sale 0 en **cualquier** configuración, no solo en estas. Se explica en el [punto 4 del análisis](analisis_y_mejoras.md#4-el-análisis-de-singularidades-da-detj--0-en-cualquier-configuración). Además, con el modelo correcto el determinante también sería 0 siempre, porque *J* tiene como mucho rango 5 ([punto 9](analisis_y_mejoras.md#9-el-extremo-tiene-como-mucho-5-direcciones-independientes)). Las singularidades hay que buscarlas donde el rango baja de 5, como con el giro de la base a 0 o ±π.

## Elipsoides de manipulabilidad y fuerza

Los elipsoides muestran en qué direcciones el extremo del robot se mueve con más facilidad (**manipulabilidad**) y en cuáles hace fuerza con más eficacia (**fuerza**). Son dos elipsoides inversos: el robot hace más fuerza justo en las direcciones en las que se mueve con más dificultad.

[`manipulabilidad_fuerza.py`](codigo/manipulabilidad_fuerza.py) transforma una circunferencia de velocidades articulares con *J*, para obtener velocidades lineales y angulares, y con (*J*ᵀ)⁻¹ (en la práctica, la pseudoinversa, porque la *J* del script es singular), para obtener fuerzas y momentos. Después dibuja sus proyecciones en los planos XY, YZ y XZ, en tres configuraciones:

| Configuración | Vel. lineal | Vel. angular | Fuerza | Momento |
|---|---|---|---|---|
| **1** · t = (0; 0,6; 1,3; −0,8; 0,3; 0) | ![Proyecciones de velocidad lineal en XY, YZ y XZ, configuración 1](resultados/manipulabilidad/Grafica_Vel_Li_1.png) | ![Proyecciones de velocidad angular en XY, YZ y XZ, configuración 1](resultados/manipulabilidad/Grafica_Vel_An_1.png) | ![Proyecciones de fuerza en XY, YZ y XZ, configuración 1](resultados/manipulabilidad/Grafica_Fuerza_1.png) | ![Proyecciones de momento en XY, YZ y XZ, configuración 1](resultados/manipulabilidad/Grafica_Momento_1.png) |
| **2** · t = (0; −0,1; 0; −0,3; 0,9; 0) | ![Proyecciones de velocidad lineal en XY, YZ y XZ, configuración 2](resultados/manipulabilidad/Grafica_Vel_Li_2.png) | ![Proyecciones de velocidad angular en XY, YZ y XZ, configuración 2](resultados/manipulabilidad/Grafica_Vel_An_2.png) | ![Proyecciones de fuerza en XY, YZ y XZ, configuración 2](resultados/manipulabilidad/Grafica_Fuerza_2.png) | ![Proyecciones de momento en XY, YZ y XZ, configuración 2](resultados/manipulabilidad/Grafica_Momento_2.png) |
| **3** · t = (0; −0,8; 0,2; −0,3; 0,9; 0,4) | ![Proyecciones de velocidad lineal en XY, YZ y XZ, configuración 3](resultados/manipulabilidad/Grafica_Vel_Li_3.png) | ![Proyecciones de velocidad angular en XY, YZ y XZ, configuración 3](resultados/manipulabilidad/Grafica_Vel_An_3.png) | ![Proyecciones de fuerza en XY, YZ y XZ, configuración 3](resultados/manipulabilidad/Grafica_Fuerza_3.png) | ![Proyecciones de momento en XY, YZ y XZ, configuración 3](resultados/manipulabilidad/Grafica_Momento_3.png) |

Interpretación de la memoria, para la configuración 1:

- **Velocidad lineal:** en XY e YZ las velocidades siguen la dirección de una recta y tienen una amplitud parecida. En XZ son despreciables, porque la proyección es un punto.
- **Velocidad angular:** en XY e YZ es mayor sobre el eje de cada recta. En XZ ocupa toda el área de la elipse.
- **Momento:** en XY sigue la dirección de la recta. En YZ el robot genera momentos en toda el área de la elipse, y en XZ los genera mejor en la dirección del eje mayor.
- **Fuerza:** no hay fuerza en YZ. En XY y XZ la fuerza se aplica mejor en la dirección de la recta, con la misma amplitud en los dos planos.

> Nota de la revisión: la proyección en YZ no es nula, sino un segmento corto de ±0,3 sobre *Y* que queda tapado por la recta de XZ.

> Muchas proyecciones salen como rectas porque el script solo mueve dos articulaciones. Se explica en el [punto 7 del análisis](analisis_y_mejoras.md#7-elipsoides-calculados-con-solo-dos-articulaciones). Además, en las 12 gráficas el **eje horizontal está invertido** (va de positivo a negativo), porque el script usa `plt.xlim(left=lim, right=-lim)` ([punto 10](analisis_y_mejoras.md#10-detalles-menores)).

## Cinemática directa

La cinemática directa calcula la **posición y la orientación del extremo** (TCP) a partir de los valores de las articulaciones.

[`problema_cinematico_directo.py`](codigo/problema_cinematico_directo.py) usa el **producto de exponenciales**, *T* = e^[S₁]θ₁ ··· e^[S₆]θ₆ · *M*, y muestra:

- la matriz de transformación homogénea,
- las coordenadas (x, y, z) del TCP,
- los ángulos de Euler, en radianes y en grados.

Las coordenadas articulares se dan en **grados** y separadas por **espacios** (`-j "0 1 0 0 1 0"`), y el script las pasa todas a radianes, también las de las prismáticas ([punto 1 del análisis](analisis_y_mejoras.md#1-articulaciones-prismáticas-tratadas-como-de-revolución)).

Los ángulos de Euler siguen la convención **ZYX** sobre ejes móviles, que equivale a **XYZ** sobre ejes fijos (*roll*, *pitch*, *yaw*, o RPY): *R* = R<sub>z</sub>(ψ)·R<sub>y</sub>(θ)·R<sub>x</sub>(φ), y el script los muestra en el orden (φ, θ, ψ), es decir, el giro alrededor de *x*, de *y* y de *z*. Es la misma convención que usa `getT()` en la cinemática inversa.

| `-j "0 1 0 0 1 0"` | `-j "0.4 0.4 0.4 -0.4 -0.4 -0.4"` |
|---|---|
| ![Cinemática directa 1](resultados/cinematica_directa/directa_1.jpg) | ![Cinemática directa 2](resultados/cinematica_directa/directa_2.jpg) |

## Cinemática inversa

La cinemática inversa hace el camino contrario: busca los **valores de las articulaciones** que llevan el extremo a una posición y orientación dadas.

[`cinematica_inversa.py`](codigo/cinematica_inversa.py) plantea el método iterativo de **Newton-Raphson** con la pseudoinversa de la jacobiana. Recibe por línea de comandos la semilla (`-j`), la posición objetivo (`-r`), los ángulos de Euler objetivo (`-a`) y las tolerancias (`-o`, `-e`).

A diferencia de la cinemática directa, aquí los valores van separados por **comas** y en **radianes**, también los ángulos de Euler, aunque la ayuda de `-a` diga que van en grados (`-j 0.4,0.4,0.4,-0.4,-0.4,-0.4`). Las tolerancias `-o` y `-e` no se llegan a usar. El objetivo por defecto, (5,746; 0,088; 5,637), es el TCP que da la cinemática directa para `-j "0 1 0 0 1 0"`. Todo esto está en el [punto 3 del análisis](analisis_y_mejoras.md#3-la-cinemática-inversa-no-itera).

| Semilla 1 | Semilla 2 |
|---|---|
| ![Cinemática inversa 1](resultados/cinematica_inversa/inversa_1.jpg) | ![Cinemática inversa 2](resultados/cinematica_inversa/inversa_2.jpg) |

> En las capturas el algoritmo termina en 0 iteraciones y devuelve la semilla. Se explica en el [punto 3 del análisis](analisis_y_mejoras.md#3-la-cinemática-inversa-no-itera).

## Conclusión

El Cajineitor 3000 muestra cómo un robot con una base móvil y un brazo versátil puede automatizar la manipulación de cajas en un almacén y aprovechar mejor el espacio en altura.

El proyecto recorre todo el proceso de un manipulador:

- diseño y cálculo de grados de libertad,
- modelo URDF,
- jacobiana y singularidades,
- manipulabilidad,
- cinemática directa e inversa.

Además, la revisión posterior del código deja claro qué partes del modelado hay que corregir para que los resultados describan bien al robot.

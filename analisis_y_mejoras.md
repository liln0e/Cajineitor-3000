# Análisis de errores y posibles mejoras

Revisión del código del Cajineitor 3000 hecha después de entregar el proyecto. Los scripts de [`codigo/`](codigo) **se han dejado tal y como se entregaron**, y aquí se explica qué falla, cómo se ha comprobado y cómo se podría corregir.

Todas las comprobaciones se han hecho ejecutando los scripts originales con Python 3, NumPy, SymPy, SciPy, Matplotlib y PyYAML. Los seis scripts se ejecutan sin errores y reproducen los resultados de la memoria. Los fallos están en el **modelo**, no en que el código deje de funcionar. Para algunos puntos (3, 4, 7 y 9) también hemos llamado por separado a funciones de los scripts y hemos construido aparte el modelo correcto a partir de `robot.yaml`, cuya parte lineal hemos comprobado con diferencias finitas.

---

## Resumen

| # | Script | Problema | Gravedad |
|---|---|---|---|
| 1 | Todos los de cinemática | Las articulaciones prismáticas no se modelan como prismáticas | Alta |
| 2 | `problema_cinematico_directo.py` | La geometría no coincide con `robot.yaml` (el TCP en reposo sale en (5,7; 0; 5,7) m) | Alta |
| 3 | `cinematica_inversa.py` | El bucle de Newton-Raphson compara el objetivo consigo mismo y no itera nunca. Además, `adjoint()` y `MatrixLog6()` están mal, se mezclan marcos y las opciones de la línea de comandos no hacen lo que dice la ayuda | Alta |
| 4 | `configuraciones_singulares.py` | *J* tiene rango 3 en cualquier configuración, así que det(*J*) = 0 siempre | Alta |
| 5 | `configuraciones_singulares.py` | Las longitudes se dividen entre 1000 aunque `robot.yaml` ya está en metros | Media |
| 6 | `jacobiana.py` | La jacobiana tiene 9 columnas porque incluye las 3 uniones fijas | Media |
| 7 | `manipulabilidad_fuerza.py` | Los elipsoides solo mueven 2 de las 6 articulaciones | Media |
| 8 | Varios | Medidas copiadas a mano en cada script en vez de leerlas de `robot.yaml` | Baja |
| 9 | Diseño (no es un fallo del código) | Con el modelo correcto, el extremo tiene como mucho **5** direcciones de movimiento independientes, así que det(*J*) = 0 siempre | Alta |
| 10 | `manipulabilidad_fuerza.py`, `jacobiana.py` | Eje X invertido en las gráficas, radios distintos de `robot.yaml` en los comentarios y una lista que no se usa | Baja |

---

## 1. Articulaciones prismáticas tratadas como de revolución

En la teoría de ejes helicoidales, el eje de una articulación es:

- **de revolución:** S = (ω, −ω × q)
- **prismática:** S = (0, v), donde *v* es la dirección del desplazamiento

El robot tiene dos prismáticas: el **carril** (eje *x*) y la **columna telescópica** (eje *z*). Sin embargo:

- En `jacobiana.py`, `configuraciones_singulares.py` y `manipulabilidad_fuerza.py`, todas las articulaciones se construyen con la fórmula de revolución (rotación de Rodrigues + `q × w`). El carril acaba siendo un **giro alrededor del eje *x***.
- En `problema_cinematico_directo.py`, el carril usa `w = [1, 0, 0]` como si fuera de revolución, y la columna usa `w = [0, 0, 0]`. Con ese eje nulo, la columna **no hace nada**. Comprobado: `-j "0 0 0 0 0 0"` y `-j "0 0 90 0 0 0"` dan el mismo TCP.
- `problema_cinematico_directo.py` pasa **todas** las coordenadas de grados a radianes, también las de las articulaciones prismáticas, que van en metros.

**Corrección propuesta (no aplicada al código):** para las articulaciones con `type: prismatic` en `robot.yaml`, usar `S = (0, 0, 0, vx, vy, vz)` y una exponencial de traslación pura, y no convertir esa coordenada a radianes.

## 2. La geometría de la cinemática directa no coincide con el robot

En `problema_cinematico_directo.py`, los vectores `q` se construyen todos sobre el eje *x* (`[L[i], 0, 0]`) con una lista de anchos y altos mezclados, y la posición de reposo es `M = [sum(L), 0, sum(L)]`. El resultado es que, con todo a cero, **el TCP sale en (5,7; 0; 5,7) m**.

Según `robot.yaml`, el brazo está vertical sobre la base móvil, y en reposo la pinza debería estar en *x* ≈ −1,15 m (inicio del carril) y *z* ≈ 2,3 m. Además, el robot mide 3 m de carril y unos 2 m de brazo, así que un TCP a 5,7 m de altura no es alcanzable.

**Corrección propuesta (no aplicada al código):** calcular `M` y los puntos `q` de cada eje a partir de los `origin` de las articulaciones de `robot.yaml`, encadenándolos desde la base hasta la pinza.

## 3. La cinemática inversa no itera

En `cinematica_inversa.py`, dentro del bucle:

```python
current_transform = getT(orientation, position)   # ← es el objetivo, no depende de thetas
delta_transform = np.dot(np.linalg.inv(current_transform), M)   # = identidad
```

`M` y `current_transform` son la misma matriz, así que el error es 0 desde el principio. El bucle termina con **0 iteraciones** y devuelve las coordenadas iniciales (la semilla) sin cambiar. Pasa con cualquier semilla: con `-j "0,0,0,0,0,0"` devuelve `[0, 0, 0, 0, 0, 0]`.

Además, si llegara a iterar, fallaría o daría resultados incorrectos. Lo hemos comprobado llamando a las funciones del script por separado:

- **`adjoint()` lanza un `ValueError`.** Hace `np.cross(np.eye(3), p[:, None])`, y `np.cross` necesita vectores de 3 componentes, pero `p[:, None]` tiene un único elemento en el último eje. Es lo primero que falla al llamar a `Jacobiana()` (comprobado con `Jacobiana([0.1]*6)`). Para construir la matriz antisimétrica [*p*] habría que usar una función como `VecToso3(p)`.
- Justo después, `Jacobiana()` hace `np.dot(np.eye(4), S[:, i] * theta[i])`, que multiplica una matriz 4×4 por un vector de 6 elementos y también lanza un `ValueError`. Hace falta pasar primero el vector a matriz se(3) (`VecTose3`).
- **`MatrixLog6()` está mal en sus dos ramas:**
  - Si el giro es casi nulo (θ < 10⁻⁶), devuelve `np.hstack((R - I, p)).flatten()`, un vector de **12** elementos en vez de 6. Con una traslación pura de (0,1; 0,2; 0,3) devuelve 12 valores. Debería devolver (0, 0, 0, *p*).
  - En el caso general, el coeficiente del término [ω]² de *G*⁻¹ es (1 − sen θ/θ)/θ², y el correcto es (1 − (θ/2)·cot(θ/2))/θ². Para el giro *V* = (0,3; −0,5; 0,4; 1; 2; −0,7), `MatrixLog6(expm([V]))` devuelve la parte lineal (0,951; 1,952; −0,724) en vez de (1; 2; −0,7). Con el coeficiente correcto sale exacta.
- **Se mezclan dos marcos de referencia.** El error log(*T*<sub>actual</sub>⁻¹·*T*<sub>objetivo</sub>) es un giro expresado en el marco del extremo (marco del cuerpo), pero `Jacobiana()` calcula la jacobiana **espacial** (cada eje transformado con la adjunta de las exponenciales anteriores). Hay que usar las dos en el mismo marco: la jacobiana del cuerpo con ese error, o la espacial con el error pasado al marco fijo con Ad(*T*<sub>actual</sub>).
- **Los ejes de `getS()` están mal.** Los valores como 4,2, 6,35 o 9 no se corresponden con las medidas de `robot.yaml`, y la segunda y la tercera columna son idénticas, (0, 0, 1, 0, 1,15, 0): la columna telescópica tiene el mismo eje que el giro de la base, como si fuera de revolución, en vez de (0, 0, 0, 0, 0, 1). Los ejes correctos están en la [documentación técnica](documentacion.md#ejes-helicoidales-del-modelo).
- `normalize_angles()` se aplica a **todas** las coordenadas, también a las dos prismáticas, que van en metros. Con los límites actuales (0–2,3 m y 0–0,5 m) no cambia nada, porque solo modifica los valores fuera de [−π, π), pero no tiene sentido para una distancia: con un carril de más de π m recortaría el desplazamiento.

Y hay fallos en la línea de comandos que afectan ya ahora, aunque el bucle no itere:

- La ayuda de `-a` dice que los ángulos de Euler van en **grados**, pero `getT()` los usa directamente con `np.cos` y `np.sin`, es decir, en **radianes**.
- `-o` y `-e` se leen pero **no se usan**: el criterio de parada es un umbral fijo, `threshold = 1e-6`, sobre la norma del vector de error completo.
- La ayuda dice que los valores por defecto de `-o` y `-e` son 0,01 y 0,001, pero `set_defaults` pone 0,00001 en los dos.
- El objetivo por defecto, posición (5,746; 0,088; 5,637) y ángulos (0; 0,9737; 0,9738), es la salida de `problema_cinematico_directo.py -j "0 1 0 0 1 0"` (el ejemplo de la documentación), que da exactamente ese TCP y unos ángulos de Euler de (0; 0,9738; 0,9739) **grados**. O sea, que los ángulos se copiaron en grados y `getT()` los interpreta como radianes (unos 56°). Además, ese TCP sale del modelo erróneo del punto 2, así que no es alcanzable por el robot real.
- Los formatos de entrada no son los mismos que en la cinemática directa: aquí los valores van separados por **comas** y las articulaciones en **radianes** (`-j 0.4,0.4,0.4,-0.4,-0.4,-0.4`), mientras que `problema_cinematico_directo.py` los quiere separados por **espacios** y en **grados**.

**Corrección propuesta (no aplicada al código):** en cada iteración, calcular `current_transform` con la cinemática directa de las `thetas` actuales (por ejemplo, `FKinSpace(M, S, thetas)`). El error es `MatrixLog6(inv(current_transform) @ T_objetivo)`, y las `thetas` se actualizan con la pseudoinversa de la jacobiana **del cuerpo**, que es el algoritmo de Newton-Raphson de *Modern Robotics*, cap. 6. Hay que corregir antes `adjoint()`, `MatrixLog6()` y `getS()`, usar `-o` y `-e` como tolerancias de orientación y posición por separado, y no normalizar las coordenadas prismáticas. Como el robot tiene como mucho 5 direcciones independientes (punto 9), un objetivo con una orientación arbitraria en general no tiene solución exacta, y la pseudoinversa dará la de mínimos cuadrados.

## 4. El análisis de singularidades da det(*J*) = 0 en cualquier configuración

`configuraciones_singulares.py` calcula el determinante de la jacobiana simbólica y obtiene **0** de forma idéntica, sin depender de los ángulos. Evaluando la *J* del script en 50 configuraciones aleatorias, su **rango es 3** en todas.

La causa está en cómo se construyen los ejes: la columna se modela como un giro sobre el mismo eje *z* que la base (punto 1), y las «longitudes» se calculan restando el `origin` de uniones consecutivas, que son relativos a su padre; dos de ellas salen 0, así que el hombro, el codo y la muñeca pasan por el mismo punto y sus columnas son idénticas. El factor de escala (punto 5) no cambia el rango: con `scalefactor = 1` sigue siendo 3. Por eso el mensaje «es una configuración singular» se imprime siempre, sin comprobar nada.

Pero, aunque se corrigiera el script, det(*J*) **seguiría saliendo 0 en cualquier configuración**, y esta vez no por un fallo del código, sino por el propio diseño del robot (punto 9). Con el modelo correcto, el rango de *J* es como mucho 5, así que el determinante no sirve para detectar singularidades.

**Corrección propuesta (no aplicada al código):** con la jacobiana bien construida (con los ejes de la documentación técnica), estudiar dónde baja el rango **de 5**, con el rango numérico (`np.linalg.matrix_rank`) o con el menor valor singular no nulo, en vez de usar el determinante e imprimir la conclusión fija. Con el modelo correcto lo hemos comprobado numéricamente:

- Con el **giro de la base a 0 (o ±π)**, el rango baja a **4**, porque el carril se mueve entonces en el mismo plano que el brazo.
- Con la base a 0,7 rad, recorriendo una malla de 9 × 9 × 9 posturas del hombro, el codo y la muñeca (con la columna recogida y extendida), el rango es 5 en todas, incluido el brazo totalmente estirado. La columna telescópica compensa la dirección que se pierde al alinear los tres giros.

## 5. Factor de escala de 0,001

`configuraciones_singulares.py` multiplica las longitudes por `scalefactor = 0.001`, pero `robot.yaml` ya está en **metros**. Las distancias quedan 1000 veces más pequeñas (0,5 m pasa a 0,0005 m), que es por lo que salen valores de `0.001` en la jacobiana de la memoria.

**Corrección propuesta (no aplicada al código):** quitar el factor de escala, o ponerlo a 1.

## 6. Jacobiana con 9 columnas

`jacobiana.py` recorre **todas** las uniones de `robot.yaml`, incluidas las 3 fijas (`base_circular_to_articulacion_1` y los dos ganchos de la pinza), y les pone un eje nulo. La matriz que sale es de **6×9**, con columnas de ceros, en vez de 6×6.

Además, el primer punto *q* lo toma del `origin` **visual** de `base_fija` (0, 0, 0,35) en vez del `origin` de la unión `base_fija_to_base_movil` (−1,15, 0, 0). Con todas las articulaciones a 0, la columna del hombro sale (0, 1, 0, −1,65, 0, 0) en vez de (0, 1, 0, −1,3, 0, −1,15).

**Corrección propuesta (no aplicada al código):** filtrar las uniones con `type in ('revolute', 'prismatic')`, como ya hace `configuraciones_singulares.py`.

## 7. Elipsoides calculados con solo dos articulaciones

En `manipulabilidad_fuerza.py`, las velocidades articulares que se usan son:

```python
vjoints = np.array([xx[i], 0, yy[i], 0, 0, 0])
```

Solo se mueven la articulación 1 y la 3, así que lo que se dibuja es la imagen de una circunferencia en un plano de dos articulaciones, y no el elipsoide completo. Por eso muchas gráficas salen como **rectas o puntos**, en vez de elipses.

Además:

- Las longitudes están escritas a mano. Una de ellas, la base fija de 3 m, se usa como una **altura** (`q = [0, 0, 3]`), cuando en realidad es el largo del carril.
- No se separa la parte lineal de la angular antes de dibujar.

**Corrección propuesta (no aplicada al código):** usar la descomposición de la jacobiana:

- El elipsoide de manipulabilidad lineal sale de los autovalores y autovectores de *J*<sub>v</sub>·*J*<sub>v</sub>ᵀ: los semiejes miden √λᵢ.
- El elipsoide de fuerza sale de (*J*<sub>v</sub>·*J*<sub>v</sub>ᵀ)⁻¹: los semiejes miden 1/√λᵢ.

Para comparar configuraciones con un número se suele usar el índice de manipulabilidad de Yoshikawa, *w* = √det(*J*·*J*ᵀ), pero en este robot **sale 0 siempre**, porque *J* tiene como mucho rango 5 (punto 9): con el modelo correcto da del orden de 10⁻⁹, que es error numérico. Hay dos alternativas que sí sirven:

- el producto de los valores singulares **no nulos** de *J* (en la postura θ = (1 m; 0,7; 0,2 m; 0,4; −0,5; 0,3), por ejemplo, sale 0,76),
- o *w* calculado solo con la parte lineal, √det(*J*<sub>v</sub>·*J*<sub>v</sub>ᵀ), donde *J*<sub>v</sub> es la jacobiana de la velocidad del TCP, que sí tiene rango 3. En 300 configuraciones aleatorias, el menor valor que hemos obtenido es 0,09.

## 8. Medidas duplicadas

Cada script tiene su propia copia de las medidas del robot, y las copias no coinciden:

- `problema_cinematico_directo.py` usa un diccionario de anchos y altos.
- `manipulabilidad_fuerza.py` usa otro diccionario distinto.
- `cinematica_inversa.py` lleva los ejes escritos a mano.

Si se cambia el diseño en `robot.yaml`, los resultados dejan de corresponder al robot.

**Corrección propuesta (no aplicada al código):** crear un módulo común, por ejemplo `modelo.py`, que lea `robot.yaml` y devuelva `M` y la lista de ejes `S`. Todos los scripts lo importarían.

## 9. El extremo tiene como mucho 5 direcciones independientes

Este punto no es un fallo del código, sino una limitación del **diseño**. Lo hemos visto al construir el modelo correcto a partir de `robot.yaml` (los ejes están en la [documentación técnica](documentacion.md#ejes-helicoidales-del-modelo)).

Las cuatro últimas articulaciones (la columna telescópica, en *z*, y los tres giros del hombro, el codo y la muñeca, con ejes paralelos) solo mueven la pinza **dentro del plano vertical del brazo**: dos traslaciones y un giro, es decir, 3 direcciones con 4 articulaciones. Si se suman el giro de la base y el carril, el extremo tiene como mucho **5 direcciones de movimiento independientes**. La que falta siempre es el giro alrededor del eje horizontal contenido en el plano del brazo: la pinza **no puede inclinarse hacia los lados** de ese plano. Por ejemplo, si apunta en horizontal, no puede girar sobre su propio eje.

Comprobado numéricamente: en 2000 configuraciones aleatorias dentro de los límites, *J* (6 × 6) tiene **rango 5 en todas**, y su menor valor singular no pasa de 3·10⁻¹⁶. Con la base a 0 o ±π, el rango baja a 4 (punto 4).

Consecuencias:

- det(*J*) = 0 en cualquier configuración, y también √det(*J*·*J*ᵀ) (puntos 4 y 7).
- Los **6 GDL** que da la fórmula de Grübler son grados de libertad de **movilidad** del mecanismo, no del espacio de la tarea: el robot tiene 6 articulaciones, pero hay una dirección redundante (la columna y los tres giros dentro del plano) y otra que no se puede conseguir.
- La cinemática inversa no tiene solución exacta para una orientación cualquiera del extremo (punto 3).

**Corrección propuesta (no aplicada al código):** añadir una **articulación de giro en la muñeca** (*roll*), alrededor del eje de la pinza. Lo hemos comprobado añadiendo al modelo un séptimo eje de revolución en *z* en el origen de la pinza: *J* (6 × 7) pasa a tener rango 6 en 500 configuraciones aleatorias.

## 10. Detalles menores

- **Eje X invertido en las gráficas.** `manipulabilidad_fuerza.py` llama a `plt.xlim(left=limitplot, right=-limitplot)` en las cuatro gráficas, así que el eje horizontal va de positivo a negativo en las **12** gráficas de la memoria (cuatro por configuración). Hay que tenerlo en cuenta al leerlas, o usar `plt.xlim(-limitplot, limitplot)`.
- **Radios de los comentarios.** En `manipulabilidad_fuerza.py`, los comentarios dan radios de 0,4, 0,3 y 0,2 m para la base giratoria y los tramos del brazo, pero en `robot.yaml` son 0,2, 0,15 y 0,1 m. No afecta a los cálculos, porque los radios no se usan.
- **Lista sin usar.** `jacobiana.py` rellena una lista `L` de longitudes (el límite superior de cada prismática y 0 en el resto) que luego no se usa en ningún cálculo.

---

## Posibles mejoras

### Código

- **Un único modelo:** un módulo que lea `robot.yaml` y calcule `M` y `S`, con funciones `fk()`, `jacobiana()` e `ik()` que usen todos los scripts.
- **Validación cruzada:** comprobar la cinemática directa propia contra la de una librería como [`modern_robotics`](https://github.com/NxRLab/ModernRobotics) o [`roboticstoolbox-python`](https://github.com/petercorke/robotics-toolbox-python), y comprobar que `ik(fk(q)) ≈ q`.
- **Jacobiana numérica de control:** compararla con una jacobiana por diferencias finitas de la cinemática directa para detectar errores en las columnas.
- **Tests automáticos** con `pytest`, y una GitHub Action que los ejecute en cada *push*.
- **Rutas relativas al script** (`Path(__file__).parent / "robot.yaml"`), para que se puedan ejecutar desde cualquier carpeta.
- **Pasar de `optparse` a `argparse`**, porque `optparse` está obsoleto, y usar el **mismo formato de entrada** en la cinemática directa y en la inversa (las mismas unidades y el mismo separador).
- **Fijar las versiones** de las dependencias en `requirements.txt` (por ejemplo, `numpy==2.5.5`), que ahora solo da los nombres de los paquetes, para que los resultados se puedan reproducir.

### Modelo y simulación

- Añadir **inercias y colisiones** al URDF, que ahora solo tiene la parte visual, y una **pinza con grados de libertad** en vez de ganchos fijos.
- Montar un paquete de **ROS 2** con `robot_state_publisher` y `joint_state_publisher_gui` para verlo en RViz.
- **Planificación de trayectorias** (polinomios cúbicos o quínticos) para mover una caja de un estante a otro, y animarlo.
- Dibujar el **espacio de trabajo** alcanzable muestreando la cinemática directa.

### Diseño

- Estudiar los **pares** necesarios en cada articulación con la jacobiana transpuesta (τ = *J*ᵀ·*F*) para una caja de masa conocida, y con ellos dimensionar los motores.
- Añadir una **articulación de giro en la muñeca** (*roll*) para poder orientar la caja respecto a la estantería. Es la corrección de fondo del punto 9: sin ella, el extremo tiene como mucho 5 direcciones independientes.

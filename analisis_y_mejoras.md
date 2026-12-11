# Análisis de errores y posibles mejoras

Revisión del código del Cajineitor 3000 hecha después de entregar el proyecto. Los scripts de [`codigo/`](codigo) **se han dejado tal y como se entregaron**, y aquí se explica qué falla, cómo se ha comprobado y cómo se podría corregir.

Todas las comprobaciones se han hecho ejecutando los scripts originales con Python 3, NumPy, SymPy, SciPy, Matplotlib y PyYAML. Los seis scripts se ejecutan sin errores y reproducen los resultados de la memoria. Los fallos están en el **modelo**, no en que el código deje de funcionar.

---

## Resumen

| # | Script | Problema | Gravedad |
|---|---|---|---|
| 1 | Todos los de cinemática | Las articulaciones prismáticas no se modelan como prismáticas | Alta |
| 2 | `problema_cinematico_directo.py` | La geometría no coincide con `robot.yaml` (el TCP en reposo sale en (5,7; 0; 5,7) m) | Alta |
| 3 | `cinematica_inversa.py` | El bucle de Newton-Raphson compara el objetivo consigo mismo y no itera nunca | Alta |
| 4 | `configuraciones_singulares.py` | *J* tiene rango 3 en cualquier configuración, así que det(*J*) = 0 siempre | Alta |
| 5 | `configuraciones_singulares.py` | Las longitudes se dividen entre 1000 aunque `robot.yaml` ya está en metros | Media |
| 6 | `jacobiana.py` | La jacobiana tiene 9 columnas porque incluye las 3 uniones fijas | Media |
| 7 | `manipulabilidad_fuerza.py` | Los elipsoides solo mueven 2 de las 6 articulaciones | Media |
| 8 | Varios | Medidas copiadas a mano en cada script en vez de leerlas de `robot.yaml` | Baja |

---

## 1. Articulaciones prismáticas tratadas como de revolución

En la teoría de ejes helicoidales, el eje de una articulación es:

- **de revolución:** S = (ω, −ω × q)
- **prismática:** S = (0, v), donde *v* es la dirección del desplazamiento

El robot tiene dos prismáticas: el **carril** (eje *x*) y la **columna telescópica** (eje *z*). Sin embargo:

- En `jacobiana.py`, `configuraciones_singulares.py` y `manipulabilidad_fuerza.py`, todas las articulaciones se construyen con la fórmula de revolución (rotación de Rodrigues + `q × w`). El carril acaba siendo un **giro alrededor del eje *x***.
- En `problema_cinematico_directo.py`, el carril usa `w = [1, 0, 0]` como si fuera de revolución, y la columna usa `w = [0, 0, 0]`. Con ese eje nulo, la columna **no hace nada**. Comprobado: `-j "0 0 0 0 0 0"` y `-j "0 0 90 0 0 0"` dan el mismo TCP.
- `problema_cinematico_directo.py` pasa **todas** las coordenadas de grados a radianes, también las de las articulaciones prismáticas, que van en metros.

**Corrección:** para las articulaciones con `type: prismatic` en `robot.yaml`, usar `S = (0, 0, 0, vx, vy, vz)` y una exponencial de traslación pura, y no convertir esa coordenada a radianes.

## 2. La geometría de la cinemática directa no coincide con el robot

En `problema_cinematico_directo.py`, los vectores `q` se construyen todos sobre el eje *x* (`[L[i], 0, 0]`) con una lista de anchos y altos mezclados, y la posición de reposo es `M = [sum(L), 0, sum(L)]`. El resultado es que, con todo a cero, **el TCP sale en (5,7; 0; 5,7) m**.

Según `robot.yaml`, el brazo está vertical sobre la base móvil, y en reposo la pinza debería estar en *x* ≈ −1,15 m (inicio del carril) y *z* ≈ 2,3 m. Además, el robot mide 3 m de carril y unos 2 m de brazo, así que un TCP a 5,7 m de altura no es alcanzable.

**Corrección:** calcular `M` y los puntos `q` de cada eje a partir de los `origin` de las articulaciones de `robot.yaml`, encadenándolos desde la base hasta la pinza.

## 3. La cinemática inversa no itera

En `cinematica_inversa.py`, dentro del bucle:

```python
current_transform = getT(orientation, position)   # ← es el objetivo, no depende de thetas
delta_transform = np.dot(np.linalg.inv(current_transform), M)   # = identidad
```

`M` y `current_transform` son la misma matriz, así que el error es 0 desde el principio. El bucle termina con **0 iteraciones** y devuelve las coordenadas iniciales (la semilla) sin cambiar. Pasa con cualquier semilla: con `-j "0,0,0,0,0,0"` devuelve `[0, 0, 0, 0, 0, 0]`.

Además, si llegara a iterar, fallaría:

- `Jacobiana()` hace `np.dot(np.eye(4), S[:, i] * theta[i])`, que multiplica una matriz 4×4 por un vector de 6 elementos y lanza un `ValueError`. Hace falta pasar primero el vector a matriz se(3) (`VecTose3`).
- Los ejes de `getS()` (con valores como 4,2, 6,35 o 9) no se corresponden con las medidas de `robot.yaml`.

**Corrección:** en cada iteración, calcular `current_transform` con la cinemática directa de las `thetas` actuales (por ejemplo, `FKinSpace(M, S, thetas)`). El error es `MatrixLog6(inv(current_transform) @ T_objetivo)`, y las `thetas` se actualizan con la pseudoinversa de la jacobiana espacial o la del cuerpo, que es el algoritmo de Newton-Raphson de *Modern Robotics*, cap. 6.

## 4. El análisis de singularidades da det(*J*) = 0 en cualquier configuración

`configuraciones_singulares.py` calcula el determinante de la jacobiana simbólica y obtiene **0** de forma idéntica, sin depender de los ángulos. Evaluando *J* en configuraciones aleatorias, su **rango es 3** en todas, cuando debería ser 6 fuera de las singularidades.

La causa está en los puntos 1 y 5: las dos prismáticas modeladas como giros y las longitudes casi nulas hacen que varias columnas sean dependientes. Por eso el mensaje «es una configuración singular» se imprime siempre, sin comprobar nada.

**Corrección:** con la jacobiana bien construida (puntos 1 y 5), estudiar dónde det(*J*) = 0 (o dónde baja el rango si no es cuadrada), por ejemplo:

- Brazo totalmente estirado: codo a 0, con el hombro, el codo y la muñeca alineados.
- Muñeca alineada con el eje de giro de la base.

Después, calcular el rango numérico (`np.linalg.matrix_rank`) en cada postura candidata en vez de imprimir la conclusión fija.

## 5. Factor de escala de 0,001

`configuraciones_singulares.py` multiplica las longitudes por `scalefactor = 0.001`, pero `robot.yaml` ya está en **metros**. Las distancias pasan a ser de milímetros, que es por lo que salen valores de `0.001` en la jacobiana de la memoria.

**Corrección:** quitar el factor de escala, o ponerlo a 1.

## 6. Jacobiana con 9 columnas

`jacobiana.py` recorre **todas** las uniones de `robot.yaml`, incluidas las 3 fijas (`base_circular_to_articulacion_1` y los dos ganchos de la pinza), y les pone un eje nulo. La matriz que sale es de **6×9**, con columnas de ceros, en vez de 6×6.

**Corrección:** filtrar las uniones con `type in ('revolute', 'prismatic')`, como ya hace `configuraciones_singulares.py`.

## 7. Elipsoides calculados con solo dos articulaciones

En `manipulabilidad_fuerza.py`, las velocidades articulares que se usan son:

```python
vjoints = np.array([xx[i], 0, yy[i], 0, 0, 0])
```

Solo se mueven la articulación 1 y la 3, así que lo que se dibuja es la imagen de una circunferencia en un plano de dos articulaciones, y no el elipsoide completo. Por eso muchas gráficas salen como **rectas o puntos**, en vez de elipses.

Además:

- Las longitudes están escritas a mano. Una de ellas, la base fija de 3 m, se usa como una **altura** (`q = [0, 0, 3]`), cuando en realidad es el largo del carril.
- No se separa la parte lineal de la angular antes de dibujar.

**Corrección:** usar la descomposición de la jacobiana:

- El elipsoide de manipulabilidad lineal sale de los autovalores y autovectores de *J*<sub>v</sub>·*J*<sub>v</sub>ᵀ: los semiejes miden √λᵢ.
- El elipsoide de fuerza sale de (*J*<sub>v</sub>·*J*<sub>v</sub>ᵀ)⁻¹: los semiejes miden 1/√λᵢ.

También se puede calcular el índice de manipulabilidad de Yoshikawa, *w* = √det(*J*·*J*ᵀ), para comparar configuraciones con un número.

## 8. Medidas duplicadas

Cada script tiene su propia copia de las medidas del robot, y las copias no coinciden:

- `problema_cinematico_directo.py` usa un diccionario de anchos y altos.
- `manipulabilidad_fuerza.py` usa otro diccionario distinto.
- `cinematica_inversa.py` lleva los ejes escritos a mano.

Si se cambia el diseño en `robot.yaml`, los resultados dejan de corresponder al robot.

**Corrección:** crear un módulo común, por ejemplo `modelo.py`, que lea `robot.yaml` y devuelva `M` y la lista de ejes `S`. Todos los scripts lo importarían.

---

## Posibles mejoras

### Código

- **Un único modelo:** un módulo que lea `robot.yaml` y calcule `M` y `S`, con funciones `fk()`, `jacobiana()` e `ik()` que usen todos los scripts.
- **Validación cruzada:** comprobar la cinemática directa propia contra la de una librería como [`modern_robotics`](https://github.com/NxRLab/ModernRobotics) o [`roboticstoolbox-python`](https://github.com/petercorke/robotics-toolbox-python), y comprobar que `ik(fk(q)) ≈ q`.
- **Jacobiana numérica de control:** compararla con una jacobiana por diferencias finitas de la cinemática directa para detectar errores en las columnas.
- **Tests automáticos** con `pytest`, y una GitHub Action que los ejecute en cada *push*.
- **Rutas relativas al script** (`Path(__file__).parent / "robot.yaml"`), para que se puedan ejecutar desde cualquier carpeta.
- **Pasar de `optparse` a `argparse`**, porque `optparse` está obsoleto.

### Modelo y simulación

- Añadir **inercias y colisiones** al URDF, que ahora solo tiene la parte visual, y una **pinza con grados de libertad** en vez de ganchos fijos.
- Montar un paquete de **ROS 2** con `robot_state_publisher` y `joint_state_publisher_gui` para verlo en RViz.
- **Planificación de trayectorias** (polinomios cúbicos o quínticos) para mover una caja de un estante a otro, y animarlo.
- Dibujar el **espacio de trabajo** alcanzable muestreando la cinemática directa.

### Diseño

- Estudiar los **pares** necesarios en cada articulación con la jacobiana transpuesta (τ = *J*ᵀ·*F*) para una caja de masa conocida, y con ellos dimensionar los motores.
- Añadir una **articulación de giro en la muñeca** (*roll*) para poder orientar la caja respecto a la estantería.

<p align="center">
  <img src="assets/banner.svg" alt="Cajineitor 3000: robot manipulador de 6 GDL para almacenes" width="100%">
</p>

<p align="center">
  <img src="https://img.shields.io/badge/F%C3%ADsica_II-2023%2F24-9d4edd" alt="Física II, curso 2023/24">
  <img src="https://img.shields.io/badge/equipo-2_personas-c77dff" alt="Equipo de 2 personas">
  <img src="https://img.shields.io/badge/Python-URDF-ff7ab6" alt="Python y URDF">
  <img src="https://img.shields.io/badge/licencia-MIT-5a2d82" alt="Licencia MIT">
</p>

<p align="center">
  <img src="assets/render_caja.png" alt="Render del Cajineitor 3000 junto a una caja" width="560">
</p>

<p align="center">
  <b>Robot manipulador PRPRRR de 6 grados de libertad para mover cajas en almacenes</b><br>
  Grado en Robótica · Escola Politécnica Superior de Enxeñaría (EPSE) · USC<br>
  Asignatura: <a href="https://www.usc.gal/es/estudios/grados/ingenieria-arquitectura/grado-robotica-2a-edicion/20232024/fisica-ii-19943-19039-11-105693">Física II</a> (curso 2023/2024)
</p>

<div align="center">

[Documentación técnica](documentacion.md) · [Análisis de errores y mejoras](analisis_y_mejoras.md) · [Fotos y vídeos](fotos.md) · [Código](codigo/README.md) · [Memoria (PDF)](docs/Memoria_Cajineitor3000.pdf)

</div>

---

## 🤖 Descripción

Proyecto de la asignatura **Física II** del Grado en Robótica.

El **Cajineitor 3000** es un robot pensado para **colocar y retirar cajas de las estanterías de un almacén**. Una base se desliza sobre un carril de 3 m, y sobre ella va un brazo que gira, se estira en altura y orienta la pinza para llegar a estantes altos.

- **Diseño:** modelo 3D y render en **Blender**, con cotas reales: un carril de 3 m y un brazo de unos 2 m.
- **Modelo del robot:** descrito en **YAML** y convertido a **URDF** con un script propio, para verlo y moverlo en un visor URDF.
- **Cinemática:** jacobiana, configuraciones singulares, elipsoides de manipulabilidad y fuerza, y cinemática directa e inversa en **Python**, con NumPy y SymPy y el formalismo de **ejes helicoidales** (*screw theory*).

<p align="center">
  <img src="assets/render_blender.gif" alt="Animación del render en Blender" width="420">
  <img src="assets/simulacion_urdf.gif" alt="El modelo URDF moviendo sus articulaciones" width="400">
</p>

## 🧮 Cinemática del robot

El robot tiene **6 grados de libertad**: dos articulaciones prismáticas y cuatro de revolución, en la secuencia **P-R-P-R-R-R**.

```txt
carril (P, eje x) → giro de la base (R, eje z) → columna telescópica (P, eje z)
                  → hombro (R, eje y) → codo (R, eje y) → muñeca (R, eje y) → pinza
```

| # | Articulación | Tipo | Eje | Rango |
|---|---|---|---|---|
| 1 | `base_fija_to_base_movil` | Prismática | x | 0 – 2,3 m |
| 2 | `base_movil_to_base_circular` | Revolución | z | ±180° |
| 3 | `articulacion_1_to_articulacion_2` | Prismática | z | 0 – 0,5 m |
| 4 | `articulacion_2_to_articulacion_3` | Revolución | y | ±90° |
| 5 | `articulacion_3_to_articulacion_4` | Revolución | y | ±90° |
| 6 | `articulacion_4_to_pinza` | Revolución | y | ±90° |

Con la fórmula de Grübler (*m* = 6, *N* = 7 eslabones, *J* = 6 articulaciones de 1 GDL): **GDL = 6·(7 − 1 − 6) + 6 = 6**.

Son 6 GDL de **movilidad**, no del espacio de la tarea: como la columna y los tres giros paralelos solo mueven la pinza dentro del plano del brazo, el extremo tiene como mucho **5** direcciones de movimiento independientes ([punto 9 del análisis](analisis_y_mejoras.md#9-el-extremo-tiene-como-mucho-5-direcciones-independientes)). Los ejes helicoidales calculados a partir de `robot.yaml` están en la [documentación técnica](documentacion.md#ejes-helicoidales-del-modelo).

| Análisis | Script | Resultado |
|---|---|---|
| Modelo URDF | [`yaml2urdf.py`](codigo/yaml2urdf.py) | [`robot.urdf`](codigo/robot.urdf), generado a partir de [`robot.yaml`](codigo/robot.yaml) |
| Matriz jacobiana | [`jacobiana.py`](codigo/jacobiana.py) | Jacobiana simbólica, y evaluada en 0, π/2 y π |
| Configuraciones singulares | [`configuraciones_singulares.py`](codigo/configuraciones_singulares.py) | Determinante de *J* y [capturas en el visor](resultados/singularidades) |
| Manipulabilidad y fuerza | [`manipulabilidad_fuerza.py`](codigo/manipulabilidad_fuerza.py) | [12 gráficas](resultados/manipulabilidad) en tres configuraciones |
| Cinemática directa | [`problema_cinematico_directo.py`](codigo/problema_cinematico_directo.py) | Matriz homogénea, posición del TCP y ángulos de Euler |
| Cinemática inversa | [`cinematica_inversa.py`](codigo/cinematica_inversa.py) | Newton-Raphson con la pseudoinversa de la jacobiana |

Cada análisis se explica en la [documentación técnica](documentacion.md).

## 🔍 Análisis de errores y posibles mejoras

Al revisar el código ahora, con más perspectiva, hemos encontrado varios fallos en el modelado. Los más importantes:

- **Las articulaciones prismáticas no se modelan como prismáticas:** en la jacobiana se tratan como de revolución, y en la cinemática directa el carril gira en vez de deslizar y la columna telescópica no tiene ningún efecto.
- **La cinemática inversa no llega a iterar:** compara el objetivo consigo mismo, así que termina en 0 iteraciones y devuelve la semilla tal cual. Si iterara, fallaría igualmente: `adjoint()` lanza un error, `MatrixLog6()` está mal y se mezclan la jacobiana espacial y el error en el marco del cuerpo.
- **La jacobiana del análisis de singularidades tiene rango 3 en cualquier postura**, así que el determinante sale 0 siempre y no distingue las posturas singulares de las que no lo son.
- **Por diseño, el extremo tiene como mucho 5 direcciones independientes:** incluso con el modelo correcto, la jacobiana tiene rango 5 como máximo (4 con el giro de la base a 0 o ±π), así que det(*J*) = 0 siempre. La pinza no puede inclinarse hacia los lados del plano del brazo; la solución es añadir un giro en la muñeca (*roll*).

Cada fallo está explicado, junto con cómo corregirlo y otras mejoras, en [análisis de errores y mejoras](analisis_y_mejoras.md). El código se ha dejado tal y como se entregó.

## 🧱 Del boceto al robot

| Diseño conceptual | Boceto con cotas | Render acotado | Modelo URDF |
|---|---|---|---|
| ![Diseño conceptual](assets/diseno_conceptual.jpg) | ![Boceto en el cuaderno](assets/boceto_cuaderno.jpg) | ![Render con cotas](assets/render_acotado.png) | ![Modelo URDF en el visor](resultados/singularidades/visor_T4.png) |

## 📁 Estructura del repositorio

```txt
Cajineitor-3000/
├── README.md
├── LICENSE
├── documentacion.md        → Explicación técnica de cada análisis
├── analisis_y_mejoras.md   → Errores encontrados al revisar el código y posibles mejoras
├── fotos.md                → Bocetos, renders y vídeos
├── assets/                 → Imágenes, GIF y vídeos (assets/videos/)
├── codigo/                 → Scripts de Python, robot.yaml y robot.urdf
├── resultados/             → Capturas y gráficas de cada análisis
└── docs/                   → Memoria, propuesta inicial y presentación
```

## 🚀 Cómo usarlo

1. Instala **Python 3** y las dependencias:

   ```bash
   pip install -r codigo/requirements.txt
   ```

2. Entra en la carpeta `codigo/`, porque los scripts leen `robot.yaml` desde la carpeta actual:

   ```bash
   cd codigo
   python yaml2urdf.py                                   # regenera robot.urdf
   python jacobiana.py                                   # matriz jacobiana
   python configuraciones_singulares.py                  # determinante de J
   python manipulabilidad_fuerza.py                      # guarda las gráficas Grafica_*_3.png
   python problema_cinematico_directo.py -j "0 1 0 0 1 0"   # en grados, separadas por espacios
   python cinematica_inversa.py -j 0.4,0.4,0.4,-0.4,-0.4,-0.4   # en radianes, separadas por comas
   ```

   Ojo, porque los dos scripts de cinemática **no usan el mismo formato**: la directa quiere las articulaciones en grados y separadas por espacios, y la inversa, en radianes y separadas por comas, también los ángulos de Euler de `-a`, aunque su ayuda diga que van en grados. Las opciones de la inversa se ven con `--help`.

3. Para ver el robot, abre `robot.urdf` en cualquier visor URDF, por ejemplo RViz o un visor web.

Hay más detalles en [`codigo/README.md`](codigo/README.md).

## 👥 Equipo

| Integrante |
|---|
| **Carmen Sestelo Arias** · [@carmensesteloarias](https://github.com/carmensesteloarias) |
| **Noelia Castro Rodríguez** · [@liln0e](https://github.com/liln0e) |

## 📜 Licencia

Proyecto académico publicado bajo la [licencia MIT](./LICENSE).

<p align="center">
  <img src="assets/footer.svg" alt="" width="100%">
</p>

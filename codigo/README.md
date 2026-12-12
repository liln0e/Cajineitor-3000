# Código

Scripts de Python del Cajineitor 3000, tal y como se entregaron. Los fallos encontrados al revisarlos después están en [análisis de errores y mejoras](../analisis_y_mejoras.md).

## Instalación

```bash
pip install -r requirements.txt
```

Usan **NumPy**, **SymPy**, **SciPy**, **Matplotlib** y **PyYAML**. Se han probado con Python 3.15.

> Ejecuta los scripts **desde esta carpeta** (`cd codigo`), porque `robot.yaml` se abre con una ruta relativa.

## Archivos

| Archivo | Qué hace | Cómo se ejecuta |
|---|---|---|
| [`robot.yaml`](robot.yaml) | Descripción del robot: 10 eslabones y 9 uniones | — |
| [`yaml2urdf.py`](yaml2urdf.py) | Convierte `robot.yaml` en `robot.urdf` | `python yaml2urdf.py` |
| [`robot.urdf`](robot.urdf) | Modelo URDF generado, para abrir en un visor | — |
| [`jacobiana.py`](jacobiana.py) | Jacobiana simbólica, y evaluada en 0, π/2 y π | `python jacobiana.py` |
| [`configuraciones_singulares.py`](configuraciones_singulares.py) | Jacobiana con varias articulaciones a 0 y su determinante | `python configuraciones_singulares.py` |
| [`manipulabilidad_fuerza.py`](manipulabilidad_fuerza.py) | Gráficas de velocidad lineal y angular, fuerza y momento | `python manipulabilidad_fuerza.py` |
| [`problema_cinematico_directo.py`](problema_cinematico_directo.py) | Cinemática directa: matriz homogénea, TCP y ángulos de Euler | `python problema_cinematico_directo.py -j "0 1 0 0 1 0"` |
| [`cinematica_inversa.py`](cinematica_inversa.py) | Cinemática inversa por Newton-Raphson | `python cinematica_inversa.py -j 0.4,0.4,0.4,-0.4,-0.4,-0.4` |

## Notas

- `manipulabilidad_fuerza.py` guarda las cuatro gráficas `Grafica_*_3.png` en la carpeta actual. Para otra configuración, cambia `t0`…`t5` al principio del script.
- `problema_cinematico_directo.py` pide las coordenadas por teclado si no se le pasa `-j`. Los valores van en **grados**, separados por **espacios**, y el script los pasa todos a radianes, también los de las dos prismáticas.
- `cinematica_inversa.py --help` muestra todas las opciones: semilla (`-j`), posición (`-r`), ángulos de Euler (`-a`) y tolerancias (`-o`, `-e`). Aquí los valores van separados por **comas** y en **radianes**:
  - la semilla `-j`, como dice la ayuda;
  - los ángulos de Euler `-a` también, aunque la ayuda diga que van en grados, porque `getT()` los usa directamente con `np.cos` y `np.sin`;
  - `-o` y `-e` se leen pero no se usan: el umbral de parada es fijo (10⁻⁶), y los valores por defecto que da la ayuda (0,01 y 0,001) tampoco coinciden con los del código (0,00001).
- El objetivo por defecto de `cinematica_inversa.py`, posición (5,746; 0,088; 5,637) y ángulos (0; 0,9737; 0,9738), es la salida de `problema_cinematico_directo.py -j "0 1 0 0 1 0"`, con los ángulos de Euler copiados en grados.
- Los dos scripts de cinemática usan la convención de Euler **ZYX** (RPY): *R* = R<sub>z</sub>(ψ)·R<sub>y</sub>(θ)·R<sub>x</sub>(φ), con los ángulos en el orden (φ, θ, ψ).
- `requirements.txt` no fija versiones. Las últimas comprobaciones del [análisis](../analisis_y_mejoras.md) se han hecho con NumPy 2.5.5, SymPy 1.14.0, SciPy 1.18.1 y Matplotlib 3.11.2.
- Las gráficas y capturas de la memoria están en [`../resultados/`](../resultados).

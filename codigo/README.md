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
- `problema_cinematico_directo.py` pide las coordenadas por teclado si no se le pasa `-j`. Los valores van en **grados**, separados por espacios.
- `cinematica_inversa.py --help` muestra todas las opciones: semilla (`-j`), posición (`-r`), ángulos de Euler (`-a`) y tolerancias (`-o`, `-e`).
- Las gráficas y capturas de la memoria están en [`../resultados/`](../resultados).

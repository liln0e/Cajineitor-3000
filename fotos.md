# Fotos y vídeos

Proceso de diseño del Cajineitor 3000, desde el primer boceto hasta el render en Blender y el modelo URDF.

---

## Vídeos

| Vídeo | Qué se ve | Duración |
|---|---|---|
| ▶ [Render en Blender](assets/videos/render_blender.mp4) | El robot cogiendo una caja y moviéndola con el carril y el brazo | 17 s |
| ▶ [Modelo URDF](assets/videos/simulacion_urdf.mp4) | El modelo generado desde `robot.yaml`, moviendo cada articulación desde el panel del visor | 28 s |

<p align="center">
  <img src="assets/render_blender.gif" alt="Render en Blender" width="420">
  <img src="assets/simulacion_urdf.gif" alt="Modelo URDF" width="400">
</p>

---

## Diseño conceptual

![Diseño conceptual](assets/diseno_conceptual.jpg)

Primer dibujo del robot, el de la propuesta: carril con rodillos, base móvil, columna y brazo articulado con pinza.

---

## Boceto con cotas

<p align="center"><img src="assets/boceto_cuaderno.jpg" alt="Boceto a mano en el cuaderno" width="420"></p>

Boceto a mano en el cuaderno, con las medidas de cada pieza antes de modelarlo.

---

## Cálculo de los grados de libertad

<p align="center"><img src="assets/calculo_gdl.jpg" alt="Cálculo de los grados de libertad" width="320"></p>

Fórmula de Grübler aplicada al robot: **6 GDL**.

---

## Render acotado

![Render acotado](assets/render_acotado.png)

Render frontal en Blender con las cotas: carril de 3 m, base móvil de 0,7 m y cuatro tramos de 0,5 m.

---

## Render final

| Frontal | Con caja |
|---|---|
| ![Render frontal](assets/render_frontal.jpg) | ![Render con caja](assets/render_caja.png) |

---

## Modelo URDF

| Articulación t3 | Articulación t4 | Articulación t5 |
|---|---|---|
| ![Visor T3](resultados/singularidades/visor_T3.png) | ![Visor T4](resultados/singularidades/visor_T4.png) | ![Visor T5](resultados/singularidades/visor_T5.png) |

El modelo en el visor URDF, con los colores de `robot.yaml`: base azul, base giratoria roja, tramos del brazo amarillo, verde, morado y naranja, pinza blanca y ganchos negros.

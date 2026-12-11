import numpy as np
import matplotlib.pyplot as plt
import sympy as sp

# Función que convierte un eje de rotación en matriz antisimétrica 3x3 (so3)
def VecToso3(w): 
    return sp.Matrix([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])

# Definimos las medidas de los eslabones
L = {
    'base_fija': 3,          # longitud: 3m
    'base_movil': 0.7,       # longitud: 0.7m
    'base_circular': 0.1,    # altura: 0.1m (cilindro de radio 0.4)
    'articulacion_1': 0.5,   # altura: 0.5m (cilindro de radio 0.3)
    'articulacion_2': 0.5,   # altura: 0.5m (cilindro de radio 0.2)
    'articulacion_3': 0.5,   # altura: 0.5m (cilindro de radio 0.2)
    'articulacion_4': 0.5    # altura: 0.5m (cilindro de radio 0.2)
}

# Definimos los ejes de rotación de las articulaciones en la posición cero del robot
w = [
    np.array([1, 0, 0]),
    np.array([0, 0, 1]),
    np.array([0, 0, 1]),
    np.array([0, 1, 0]),
    np.array([0, 1, 0]),
    np.array([0, 1, 0])
]

# Definimos los vectores que van del centro de cada eje al centro del siguiente
q = [
    np.array([0, 0, L['base_fija']]),
    np.array([0, 0, L['base_movil']]),
    np.array([0, 0, L['base_circular']]),
    np.array([L['articulacion_2'], 0, L['articulacion_1']]),
    np.array([L['articulacion_3'], 0, 0]),
    np.array([L['articulacion_4'], 0, 0])
]


t = sp.symbols('t0 t1 t2 t3 t4 t5')
# Definimos los valores de las articulaciones (t0 a t5)
t0 = 0
t1 = -0.8
t2 = 0.2
t3 = -0.3
t4 = 0.9
t5 = 0.4

# Calculamos las matrices de rotación a partir de los ejes w, utilizando la fórmula de Rodrigues
R = []
for i in range(6):
    wmat = VecToso3(w[i])
    R.append(sp.eye(3) + sp.sin(t[i]) * wmat + (1 - sp.cos(t[i])) * (wmat * wmat))

# Aplicamos rotaciones a los vectores q y w para llevarlos a la configuración deseada
qs = [sp.Matrix(q[0])]
ws = [sp.Matrix(w[0])]
Ri = R[0]
for i in range(1, 6):
    ws.append(Ri * sp.Matrix(w[i]))
    qs.append(Ri * sp.Matrix(q[i]) + qs[i - 1])
    Ri = Ri * R[i]

# Calculamos las velocidades lineales, los vectores giro correspondientes y la matriz Jacobiana
vs = [qs[0].cross(ws[0])]
Ji = [ws[0].row_insert(3, vs[0])]
J = Ji[0]
for i in range(1, 6):
    vs.append(qs[i].cross(ws[i]))
    Ji.append(ws[i].row_insert(3, vs[i]))
    J = J.col_insert(i, Ji[i])

# Cambiado de np.float a float
Jp0 = np.array(J.subs({t[0]: t0, t[1]: t1, t[2]: t2, t[3]: t3, t[4]: t4, t[5]: t5}), dtype=float)

# Verificamos si la matriz Jp0 es singular
if np.linalg.cond(Jp0) < 1 / np.finfo(Jp0.dtype).eps:
    Jp0_T = np.linalg.inv(np.transpose(Jp0))
else:
    Jp0_T = np.linalg.pinv(np.transpose(Jp0))

# Generamos las coordenadas de una circunferencia con más puntos
u = np.linspace(0, np.pi/2, 1000)
x = np.cos(u)
y = np.sin(u)
xx = np.r_[np.r_[x, -x], np.r_[-x, x]]
yy = np.r_[np.r_[y, y], np.r_[-y, -y]]

# Calculamos los vectores giro, multiplicando por la Matriz Jacobiana
giro = []
for i in range(4000):
    vjoints = np.array([xx[i], 0, yy[i], 0, 0, 0])
    giro.append(np.dot(Jp0, vjoints))
giro = np.array(giro)

# Calculamos los vectores llave, multiplicando por la inversa de la transpuesta de J
llave = []
for i in range(4000):
    taujoints = np.array([xx[i], 0, yy[i], 0, 0, 0])
    llave.append(np.dot(Jp0_T, taujoints))
llave = np.array(llave)

# Extraemos las componentes no nulas del vector giro para representarlas
vx, vy, vz = giro[:, 3], giro[:, 4], giro[:, 5]
wx, wy, wz = giro[:, 0], giro[:, 1], giro[:, 2]
tx, ty, tz = llave[:, 3], llave[:, 4], llave[:, 5]
mx, my, mz = llave[:, 0], llave[:, 1], llave[:, 2]

# Generamos gráficas con círculos y elipses con más puntos
plt.title(f"Gráfica Velocidad Lineal {{t0:{t0}, t1:{t1}, t2:{t2}, t3:{t3}, t4:{t4}, t5:{t5}}}")
plt.scatter(vx, vy, label="XY")
plt.scatter(vy, vz, label="YZ")
plt.scatter(vx, vz, label="XZ")
limitplot = 4
plt.ylim(top=limitplot, bottom=-limitplot)
plt.xlim(left=limitplot, right=-limitplot)
plt.xticks(fontsize=15)
plt.yticks(fontsize=15)
plt.tight_layout()
plt.legend(loc='upper right', shadow=True, fontsize='x-large')
plt.savefig("Grafica_Vel_Li_3.png")
plt.close()

plt.title(f"Gráfica Velocidad Angular {{t0:{t0}, t1:{t1}, t2:{t2}, t3:{t3}, t4:{t4}, t5:{t5}}}")
plt.scatter(wx, wy, label="XY")
plt.scatter(wy, wz, label="YZ")
plt.scatter(wx, wz, label="XZ")
limitplot = 1.5
plt.ylim(top=limitplot, bottom=-limitplot)
plt.xlim(left=limitplot, right=-limitplot)
plt.xticks(fontsize=15)
plt.yticks(fontsize=15)
plt.tight_layout()
plt.legend(loc='upper right', shadow=True, fontsize='x-large')
plt.savefig("Grafica_Vel_An_3.png")
plt.close()

plt.title(f"Gráfica Fuerza {{t0:{t0}, t1:{t1}, t2:{t2}, t3:{t3}, t4:{t4}, t5:{t5}}}")
plt.scatter(tx, ty, label="XY")
plt.scatter(ty, tz, label="YZ")
plt.scatter(tx, tz, label="XZ")
limitplot = 0.5
plt.ylim(top=limitplot, bottom=-limitplot)
plt.xlim(left=limitplot, right=-limitplot)
plt.xticks(fontsize=15)
plt.yticks(fontsize=15)
plt.tight_layout()
plt.legend(loc='upper right', shadow=True, fontsize='x-large')
plt.savefig("Grafica_Fuerza_3.png")
plt.close()

plt.title(f"Gráfica Momento {{t0:{t0}, t1:{t1}, t2:{t2}, t3:{t3}, t4:{t4}, t5:{t5}}}")
plt.scatter(mx, my, label="XY")
plt.scatter(my, mz, label="YZ")
plt.scatter(mx, mz, label="XZ")
limitplot = 0.6
plt.ylim(top=limitplot, bottom=-limitplot)
plt.xlim(left=limitplot, right=-limitplot)
plt.xticks(fontsize=15)
plt.yticks(fontsize=15)
plt.tight_layout()
plt.legend(loc='upper right', shadow=True, fontsize='x-large')
plt.savefig("Grafica_Momento_3.png")
plt.close()

print(f"Valores de articulaciones asignados: t0={t0}, t1={t1}, t2={t2}, t3={t3}, t4={t4}, t5={t5}")

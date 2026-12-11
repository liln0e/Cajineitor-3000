import numpy as np
import sympy as sp
import yaml

# Función que convierte un eje de rotación en una matriz antisimétrica 3x3 (so3)
def VecToso3(w): 
    return sp.Matrix([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])

# Cargar configuración del robot desde el archivo YAML
with open("robot.yaml", 'r') as file:
    robot_config = yaml.safe_load(file)

# Extraer datos relevantes del YAML
joint_configs = robot_config['robot']['joints']
link_configs = robot_config['robot']['links']

# Definir ejes de rotación de las articulaciones
w = []
q = []

# Definir longitud de los eslabones
L = []

# Parsear las configuraciones de las juntas
for joint in joint_configs:
    if 'axis' in joint:
        axis = joint['axis']['xyz']
        w.append(np.array(axis))
        if joint['type'] == 'prismatic':
            L.append(joint['limit']['upper'])
        else:
            L.append(0)  # Longitud no relevante para juntas de revolución
    else:
        w.append(np.array([0, 0, 0]))  # Eje nulo para juntas fijas
        L.append(0)

# Definir los vectores que van del centro de cada eje al centro del siguiente
q.append(np.array([0, 0, link_configs[0]['visual']['origin']['xyz'][2]]))  # Base fija a base móvil
for i in range(1, len(joint_configs)):
    origin = joint_configs[i]['origin']['xyz']
    q.append(np.array([origin[0], origin[1], origin[2]]))

# Coordenadas de las articulaciones
t = sp.symbols('t0:%d' % len(w))

# Calcular las matrices de rotación a partir de los ejes w, utilizando la fórmula de Rodrigues
R = []
for i in range(len(w)):
    if np.any(w[i]):  # Solo calcular rotación si el eje no es nulo
        wmat = VecToso3(w[i])
        R.append(sp.eye(3) + sp.sin(t[i]) * wmat + (1 - sp.cos(t[i])) * (wmat * wmat))
    else:
        R.append(sp.eye(3))  # Identidad para juntas fijas

# Aplicar rotaciones a los vectores q y w para llevarlos a la configuración deseada
qs = []
ws = []
Ri = R[0]
qs.append(sp.Matrix(q[0]))
ws.append(sp.Matrix(w[0]))
for i in range(1, len(w)):
    ws.append(Ri * sp.Matrix(w[i]))
    qs.append(Ri * sp.Matrix(q[i]) + qs[i - 1])
    Ri = Ri * R[i]

# Calcular las velocidades lineales, los vectores giro correspondientes y la matriz Jacobiana
vs = []
Ji = []
i = 0
vs.append(qs[i].cross(ws[i]))
Ji.append(ws[i].row_insert(3, vs[i]))
J = Ji[0]
for i in range(1, len(w)):
    vs.append(qs[i].cross(ws[i]))
    Ji.append(ws[i].row_insert(3, vs[i]))
    J = J.col_insert(i, Ji[i])

# Imprimir la matriz Jacobiana con diferentes configuraciones de las articulaciones
print("Matriz Jacobiana J:\n", J)

# Configuración inicial con todas las articulaciones en cero
print("\nMatriz Jacobiana J con t1, t2, t3, t4 en 0:")
print(J.subs({t[1]: 0, t[2]: 0, t[3]: 0, t[4]: 0}))

# Otras configuraciones
Ja = J.subs({t[0]: 0, t[1]: 0, t[2]: 0, t[3]: 0, t[4]: 0, t[5]: 0})
print("\nMatriz Jacobiana J con todas las articulaciones en 0:")
print(np.array(Ja).astype(np.float64).round(decimals=3))

Ja = J.subs({t[0]: np.pi, t[1]: np.pi, t[2]: np.pi, t[3]: np.pi, t[4]: np.pi, t[5]: np.pi})
print("\nMatriz Jacobiana J con todas las articulaciones en π:")
print(np.array(Ja).astype(np.float64).round(decimals=3))

Ja = J.subs({t[0]: np.pi / 2., t[1]: np.pi / 2., t[2]: np.pi / 2., t[3]: np.pi / 2., t[4]: np.pi / 2., t[5]: np.pi / 2.})
print("\nMatriz Jacobiana J con todas las articulaciones en π/2:")
print(np.array(Ja).astype(np.float64).round(decimals=3))

import numpy as np
import sympy as sp
import yaml

# Función que convierte un eje de rotación en matriz antisimétrica 3x3 (so3)
def VecToso3(w): 
    return sp.Matrix([[0,-w[2],w[1]], [w[2],0,-w[0]], [-w[1],w[0],0]])

# Cargar datos desde el archivo YAML
with open('robot.yaml', 'r') as file:
    config = yaml.safe_load(file)

# Extraer ejes de rotación de las articulaciones
ejes_rotacion = [
    joint['axis']['xyz'] 
    for joint in config['robot']['joints'] 
    if joint['type'] in ['revolute', 'prismatic']
]

# Convertir a matrices numpy
w = [np.array(eje) for eje in ejes_rotacion]

# Extraer longitudes de los eslabones
# Usamos las posiciones de las articulaciones para calcular longitudes
xyz_origins = [joint['origin']['xyz'] for joint in config['robot']['joints']]
L = []
for i in range(len(xyz_origins) - 1):
    L.append(np.linalg.norm(np.array(xyz_origins[i+1]) - np.array(xyz_origins[i])))
L = np.array(L)

# Definir factor de escala (si es necesario)
scalefactor = 0.001  # por ejemplo, para convertir a metros
L *= scalefactor

# Definir los vectores que van del centro de cada eje al centro del siguiente
q = []
for i in range(len(L)):
    q.append(np.array([0, 0, L[i]]))

# Coordenadas de las articulaciones
t = sp.symbols('t0, t1, t2, t3, t4, t5')

# Calculamos las matrices de rotación a partir de los ejes w, utilizando la fórmula de Rodrigues
R = []
for i in range(len(w)):
    wmat = VecToso3(w[i])
    R.append(sp.eye(3) + sp.sin(t[i]) * wmat + (1 - sp.cos(t[i])) * (wmat * wmat))

# Aplicamos rotaciones a los vectores q y w para llevarlos a la configuración deseada
qs = []; ws = []; Ri = R[0]
qs.append(sp.Matrix(q[0]))
ws.append(sp.Matrix(w[0]))
for i in range(1, len(w)):
    ws.append(Ri * sp.Matrix(w[i]))
    qs.append(Ri * sp.Matrix(q[i]) + qs[i-1])
    Ri = Ri * R[i]

# Calculamos las velocidades lineales, los vectores giro correspondientes y la matriz Jacobiana
vs = []; Ji = []
i = 0
vs.append(qs[i].cross(ws[i]))
Ji.append(ws[i].row_insert(3, vs[i]))
J = Ji[0]
for i in range(1, len(w)):
    vs.append(qs[i].cross(ws[i]))
    Ji.append(ws[i].row_insert(3, vs[i]))
    J = J.col_insert(i, Ji[i])             

# Resultado general parametrizado
print("\nMatriz Jacobiana J:")
print(J)

# Resultados con restricciones en algunos ángulos
print("\nMatriz Jacobiana J con t1, t2, t3, t4 igual a 0:")
print(J.subs({t[1]:0, t[2]:0, t[3]:0, t[4]:0}))

print("\nMatriz Jacobiana J con t0, t2, t3, t4 igual a 0:")
print(J.subs({t[0]:0, t[2]:0, t[3]:0, t[4]:0}))

# Resultados para varias configuraciones específicas
Ja = J.subs({t[0]:0, t[1]:0, t[2]:0, t[3]:0, t[4]:0})
print("\nMatriz Jacobiana J con t0, t1, t2, t3, t4 igual a 0:")
print(np.array(Ja).astype(np.float64).round(decimals=3))

# Configuraciones Singulares
# Determinante de la matriz Jacobiana
det_J = J.det()
print("\nDeterminante de la Matriz Jacobiana J:")
print(det_J)
print("\nConfiguraciones Singulares: El determinante es igual a 0, entonces es una configuracion singular")
print("\n")

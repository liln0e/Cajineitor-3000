
import numpy as np
import optparse

desc = "Resolución del problema cinemático directo para el robot cajineitor_3000."

def VecToso3(omg):
    return np.array([[0, -omg[2], omg[1]], [omg[2], 0, -omg[0]], [-omg[1], omg[0], 0]])

def VecTose3(V):
    return np.r_[np.c_[VecToso3([V[0], V[1], V[2]]), [V[3], V[4], V[5]]], np.zeros((1, 4))]

def so3ToVec(so3mat):
    return np.array([so3mat[2][1], so3mat[0][2], so3mat[1][0]])

def MatrixExp6(se3mat):
    se3mat = np.array(se3mat)
    v = se3mat[0: 3, 3]
    omgmattheta = se3mat[0: 3, 0: 3]
    omgtheta = so3ToVec(omgmattheta)

    if (np.linalg.norm(omgtheta)) < 1.e-6:
        return np.r_[np.c_[np.eye(3), v], [[0, 0, 0, 1]]]
    else:
        theta = np.linalg.norm(omgtheta)
        omgmat = omgmattheta / theta
        G_theta = np.eye(3) * theta + (1 - np.cos(theta)) * omgmat + (theta - np.sin(theta)) * np.dot(omgmat, omgmat)
        R = np.eye(3) + np.sin(theta) * omgmat + (1. - np.cos(theta)) * np.dot(omgmat, omgmat)
        return np.r_[np.c_[R, np.dot(G_theta, v) / theta], [[0, 0, 0, 1]]]

def R2Euler(R):
    sy = np.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1.e-6
    if not singular:
        x = np.arctan2(R[2, 1], R[2, 2])
        y = np.arctan2(-R[2, 0], sy)
        z = np.arctan2(R[1, 0], R[0, 0])
    else:
        x = np.arctan2(-R[1, 2], R[1, 1])
        y = np.arctan2(-R[2, 0], sy)
        z = 0.
    return np.array([x, y, z])

def main():
    parser = optparse.OptionParser(description=desc, version='%prog version 1.0')
    parser.add_option('-j', '--joints', help='Coordenadas de las articulaciones', action='store')
    options, arguments = parser.parse_args()

    if not options.joints:
        joints = input("Por favor, introduce las coordenadas de las articulaciones separadas por espacios (ejemplo: 0 0 0 0 0 0): ")
    else:
        joints = options.joints

    joints = str(joints).split()
    if len(joints) != 6:
        print("Se esperaban 6 valores para las articulaciones.")
        return
    t = []
    for i in range(0, 6, 1):
        t.append(np.deg2rad(float(joints[i])))
    print("Coordenadas en radianes", np.round(t, 5))

    w = [np.array([1, 0, 0]),  # Eje de la base móvil o primera prismática
         np.array([0, 0, 1]),  # Eje de la base circular o primera articulación de revolución
         np.array([0, 0, 0]),  # Eje de la segunda articulación prismática
         np.array([0, 1, 0]),  # Eje de la segunda articulación de revolución
         np.array([0, 1, 0]),  # Eje de la tercera articulación de revolución
         np.array([0, 1, 0])]  # Eje de la cuarta articulación de revolución

    # Dimensiones de los eslabones
    dimensions = {'width': [3.0, 0.7, 0.4, 0.3, 0.2, 0.2, 0.2], 'height': [0.7, 0.7, 0.1, 0.5, 0.5, 0.5, 0.5]}  
                                                                                                                                               
    L = [dimensions['width'][0], dimensions['height'][0]] + dimensions['width'][1:]

    q = [np.array([0, 0, L[0]])]
    for i in range(1, 6, 1):
        q.append(np.array([L[i], 0, 0]))

    qs = [np.array(q[0])]
    for i in range(1, 6, 1):
        qs.append(np.array(q[i]) + qs[i - 1])

    vs = []
    Si = []
    for i in range(0, 6, 1):
        vs.append(np.cross(qs[i], w[i]))
        Si.append(np.r_[w[i], vs[i]])

    M = np.array([[1, 0, 0, sum(L)], [0, 1, 0, 0], [0, 0, 1, sum(L)], [0, 0, 0, 1]])
    T = np.eye(4)
    for i in range(0, 6, 1):
        T = np.dot(T, MatrixExp6(VecTose3(Si[i] * t[i])))
    T = np.dot(T, M)
    print("\nMatriz de transformación homogénea: \n", np.round(T, 3))
    print("\nCoordenadas (x,y,z) del TCP: ", np.round(T[0: 3, 3], 3))
    R = (np.round(T[0: 3, 0: 3], 3))
    print("\n Angulos de Euler en radianes", R2Euler(R))
    print("\n Angulos de Euler en grados:")
    print(np.array([np.rad2deg(R2Euler(R)[0]), np.rad2deg(R2Euler(R)[1]), np.rad2deg(R2Euler(R)[2])]))

if __name__ == "__main__":
    main()

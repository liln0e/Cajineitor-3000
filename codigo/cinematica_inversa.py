import numpy as np
from scipy.linalg import expm, logm, pinv
from sympy import Matrix
import optparse
import sys

def getT(euler_angles, position):
   phi, theta, psi = euler_angles

   R = np.array([[np.cos(theta)*np.cos(psi), np.cos(psi)*np.sin(theta)*np.sin(phi)-np.cos(phi)*np.sin(psi), np.cos(phi)*np.cos(psi)*np.sin(theta)+np.sin(phi)*np.sin(psi)],
                 [np.cos(theta)*np.sin(psi), np.cos(phi)*np.cos(psi)+np.sin(theta)*np.sin(phi)*np.sin(psi), -np.cos(psi)*np.sin(phi)+np.cos(phi)*np.sin(theta)*np.sin(psi)],
                 [-np.sin(theta), np.cos(theta)*np.sin(phi), np.cos(theta)*np.cos(phi)]])

   T = np.vstack((np.hstack((R, position.reshape(3,1))), [0, 0, 0, 1]))

   return T




def getS():
   S = [
       np.array([1, 0, 0, 0, 0.35, 0]),
       np.array([0, 0, 1, 0, 1.15, 0]),
       np.array([0, 0, 1, 0, 1.15, 0]),
       np.array([0, 1, 0, -4.2, 0, -1.15]),
       np.array([0, 1, 0, -6.35, 0, -1.15]),
       np.array([0, 1, 0, -9, 0, -1.15])
   ]

   return np.array(S).T


def MatrixLog6(T):
   R, p = T[:3,:3], T[:3,3]
   acos_input = (np.trace(R) - 1) / 2.0
   acos_input = min(1, max(-1, acos_input))  # Ensure value is within the domain of acos
   theta = np.arccos(acos_input)
   if np.abs(theta) < 1e-6:
       return np.hstack((R - np.eye(3), p.reshape(3,1))).flatten()
   else:
       omega = theta / (2 * np.sin(theta)) * (R - R.T)
       w = np.array([omega[2, 1], omega[0, 2], omega[1, 0]])
       G_inv = np.eye(3) - 0.5 * omega + (1.0 / theta**2) * (1 - np.sin(theta) / theta) * np.dot(omega, omega)
       v = np.dot(G_inv, p)
       return np.hstack((w, v))


def se3ToVec(se3mat):
   return np.array(se3mat).flatten()


def adjoint(T):
   R, p = T[:3,:3], T[:3,3]
   return np.vstack((np.hstack((R, np.zeros((3,3)))), np.hstack((np.dot(np.cross(np.eye(3), p[:, None]), R), R))))


def Jacobiana(theta):
   S = getS()
   T = np.eye(4)
   Js = np.zeros((6, len(theta)))
   for i in range(len(theta)):
       Js[:,i] = np.dot(adjoint(T), S[:,i])
       T = np.dot(T, expm(np.dot(np.eye(4), S[:,i] * theta[i])))
   return Js


def normalize_angles(angles):
   return (angles + np.pi) % (2 * np.pi) - np.pi


def main():
   parser = optparse.OptionParser(description='Resolución del problema cinemático inverso para el robot cajineitor_3000.', version='%prog version 1.0')
   parser.add_option('-j', '--seed_joints', help='Initial joint coordinates in radians', action='store')
   parser.add_option('-r', '--xyz', help='Final XYZ coordinates for the end effector', action='store')
   parser.add_option('-a', '--ang', help='Final Euler angles for the end effector in degrees', action='store')
   parser.add_option('-o', '--eomg', help='Orientation error of the end effector (default: 0.01)', action='store')
   parser.add_option('-e', '--er', help='Position error of the end effector (default: 0.001)', action='store')
   parser.set_defaults(seed_joints='0.4,0.4,0.4,-0.4,-0.4,-0.4', xyz='5.746,0.088,5.637', ang='0,0.9737,0.9738', eomg='0.00001', er='0.00001')
   options, arguments = parser.parse_args()

   orientation = np.array([float(x) for x in options.ang.split(',')])
   position = np.array([float(x) for x in options.xyz.split(',')])
   M = getT(orientation, position)
   S = getS()

   thetas = [float(x) for x in options.seed_joints.split(',')]
   threshold = 1e-6
   max_iter = 100
   i = 0

   print("Initial joint angles:", thetas)
   print("Target transformation matrix M:\n", M)
   print("Initial guess S:\n", S)

   while True:
       current_transform = getT(orientation, position)
       delta_transform = np.dot(np.linalg.inv(current_transform), M)
       
       if np.linalg.cond(current_transform) > 1/sys.float_info.epsilon:
           print("Singular matrix detected. Taking alternative action.")
           break

       delta = se3ToVec(MatrixLog6(delta_transform))

       print(f"Iteration {i}:")
       print("Current transform:\n", current_transform)
       print("Delta transform:\n", delta_transform)
       print("Delta vector:", delta)

       if np.linalg.norm(delta) < threshold:
           break
       
       jacob = Jacobiana(thetas)

       print("Jacobian matrix:\n", jacob)
       thetas = thetas + np.dot(pinv(jacob), delta)
       thetas = normalize_angles(thetas)

       if i >= max_iter:
           print("Maximum iterations reached, solution may not be accurate.")
           break

       i += 1

   print("Resultados:")
   for row in delta_transform:
       print(row)
   print("\nCoordenadas de las articulaciones:\n", thetas)
   print("Error en w:", np.linalg.norm(delta[:3]))
   print("Error en v:", np.linalg.norm(delta[3:]))
   print("Número de iteraciones:", i)

if __name__ == "__main__":
   main()
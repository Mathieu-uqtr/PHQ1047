
import numpy as np 
import scipy 
import matplotlib.pyplot as plt
import matplotlib.animation as mpa 
rng = np.random.default_rng()

# A) Module camion.py

# Force totale F & Torque
class Camion:
    def __init__(self, m, v0, theta0, omega0, L=10.0, W=2.5, n=800.0, alpha=25.0, N=1000):

        # Paramètres du camion
        self.m = m
        self.v0 = v0
        self.theta0 = theta0
        self.theta0 = np.radians(theta0)
        self.omega0 = omega0

        self.L = L
        self.W = W
        self.area = L * W
        self.n = n
        self.alpha = np.radians(alpha)
        self.N = N

        # Conditions initiales
        self.initial = np.array([0.0, 0.0, self.theta0,
                                 -self.v0 * np.sin(self.alpha), self.v0 * np.cos(self.alpha), self.omega0]) # =r0 from cours 10
        
        # Inertie du camion
        self.I = (1 / 12) * m * (L ** 2 + W ** 2)

        # Méthode de la valeur moyenne (Cours 6)
        self.xi = rng.uniform(-W / 2, W / 2, size=(self.N))
        self.zêta = rng.uniform(-L / 2, L / 2, size=(self.N))

    def position(self, s):
        x, y, theta, vx, vy, omega = s # NA, NB, NC = r

    # Vecteurs repère du camion
        u = np.array([-np.sin(theta), np.cos(theta)])
        w = np.array([np.cos(theta), np.sin(theta)])

        rhox = self.xi * w[0] + self.zêta * u[0]
        rhoy = self.xi * w[1] + self.zêta * u[1]

        return rhox, rhoy

    def velocity(self, s):
        x, y, theta, vx, vy, omega = s # NA, NB, NC = r
        
    # Vitesse du point de friction P
        rhox, rhoy = self.position(s)
        vx_P = vx - omega * rhoy
        vy_P = vy + omega * rhox

        return vx_P, vy_P

    def force(self, s):
        vx_P, vy_P = self.velocity(s)
        rhox, rhoy = self.position(s)

        vP_abs = np.sqrt(vx_P ** 2 + vy_P ** 2)

        dFx = -self.n * vx_P / (vP_abs + 1e-10) # 1e-8 to avoid division by zero
        dFy = -self.n * vy_P / (vP_abs + 1e-10)

    # Intégration par la méthode de la valeur moyenne¸
        Fx = self.area * np.mean(dFx)
        Fy = self.area * np.mean(dFy)
        Force = np.sqrt(Fx ** 2 + Fy ** 2)

        torque = self.area * np.mean(rhox * dFy - rhoy * dFx)
        
        return Fx, Fy, Force, torque

    def derive_temporelle(self, s, t): 
        x, y, theta, vx, vy, omega = s
        Fx, Fy, Force, torque = self.force(s)

# Vecteur dS/dt
        return np.array([vx, vy, omega,
                         Fx / self.m, Fy / self.m, torque / self.I])
    
# Simulation du mouvement du camion    
    # Méthode de Runge-Kutta d'ordre 4 (Cours 10)
def rk4_step(f, x, t, h):
    k1 = f(x, t)
    k2 = f(x + h / 2 * k1, t + h / 2)
    k3 = f(x + h / 2 * k2, t + h / 2)
    k4 = f(x + h * k3, t + h)
    return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

def simulate(self, t0, tf, dt):

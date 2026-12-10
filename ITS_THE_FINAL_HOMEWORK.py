import numpy as np 
import scipy 
import matplotlib.pyplot as plt
import matplotlib.animation as mpa 
rng = np.random.default_rng()

# A) Module camion.py

# Force de Friction et Torque
class Camion:
    def __init__(self, m, v0, theta0, omega0, L=10.0, W=2.5, n=800.0, alpha=25.0, N=1000):

        # Paramètres du camion
        self.m = m
        self.v0 = v0 / 3.6 #convertion from km/h to m/s
        #self.theta0 = theta0 #whats the point of this line? 
        self.theta0 = np.radians(theta0) #change theta in radians
        self.omega0 = omega0

        self.L = L 
        self.W = W
        self.area = L * W
        self.n = n
        self.alpha = np.radians(alpha) #converts to radians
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

        dFx = -self.n * vx_P / (vP_abs)
        dFy = -self.n * vy_P / (vP_abs)

    # Intégration par la méthode de la valeur moyenne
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
    def rk4_step(self, f, x, t, h):
     k1 = f(x, t)
     k2 = f(x + h / 2 * k1, t + h / 2)
     k3 = f(x + h / 2 * k2, t + h / 2)
     k4 = f(x + h * k3, t + h)
     return x + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    def get_corners(self, x, y, theta):
        # four corners (to plot later in the simulation)
        u = np.array([-np.sin(theta), np.cos(theta)])  
        w = np.array([np.cos(theta), np.sin(theta)])   

        # center coordinate (array(x,y)), then you add the furhtermost points multiplied by its orientation 
        c1 = np.array([x, y]) + (self.W / 2) * w + (self.L / 2) * u #top right corner
        c2 = np.array([x, y]) - (self.W / 2) * w + (self.L / 2) * u #bottom right corner
        c3 = np.array([x, y]) - (self.W / 2) * w - (self.L / 2) * u #bottom left corner
        c4 = np.array([x, y]) + (self.W / 2) * w - (self.L / 2) * u #top left corner 
        
        corners = np.array([c1, c2, c3, c4, c1]) #had to add an other one at the end or else it would give me a '[' shape and not a rectangle
        return corners

    def simulate(self, t0, tf, dt):

        t = np.arange(t0, tf, dt)
        fun = self.get_corners 

        initial_state = np.zeros((len(t), 6)) # [x, y, theta, Vx, Vy, omega]
        #print(initial_state)
        initial_state[0] = self.initial # [x0, y0, theta0, Vx0, Vy0, Omage0] (only the first row), the rest is still zeroes
        #print(initial_state)

        for i in range(len(t) - 1): #we do a loop, every single time t, we calculate the vector (removed one because we already have the first one)
            initial_state[i +1] = self.rk4_step(self.derive_temporelle, initial_state[i], t[i], dt) #we skip the first one, hence why i + 1 (since its already x0, y0, blablabla)
        #print (initial_state) #yup, it prints a HUGE matrice

        fig, axis = plt.subplots()
        axis.set_aspect('equal')
        animated_plot, = axis.plot([], []) #stole this from a youtube video, according to video: coma is to extract the element 
                                           # of the array 
        axis.set_xlabel('position (m)')
        axis.set_ylabel('position (m)')
        axis.set_xlim([min(initial_state[:,0] - self.L), max(initial_state[:,0]) + self.L]) #min and max point for all row in the x
        axis.set_ylim([min(initial_state[:,1] - self.L), max(initial_state[:,1]) + self.L]) #min and max point for all the row in the y 
                                                                                            #added a self.L for margin

        def update_data(frame):
            x = initial_state[frame, 0] #X coordinate
            #print(x)
            y = initial_state[frame, 1] #y coordinate
            theta = initial_state[frame, 2] #direction 

            corners = self.get_corners(x, y, theta)  #gettings all 5 values (2 repeats) of the corners
            
            animated_plot.set_data(corners[:, 0], corners[:, 1]) #I want to plot x and y 
            
            return animated_plot,


        ani = mpa.FuncAnimation(fig = fig, 
                                 func = update_data, 
                                 frames = len(t),
                                 interval = dt, 
                                 repeat = False
                                 )
        ani.save("truck.gif", fps=int(1/dt))

        plt.show()
#Good youtube tutorial https://www.youtube.com/watch?v=nT16-yQrnFk



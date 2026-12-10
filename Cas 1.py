from ITS_THE_FINAL_HOMEWORK import Camion

def main():

    # (m, v0, theta0, omega0, L, W, n, alpha, N)
    my_truck1 = Camion(
        m=12000,   # Mass (kg)
        v0=100,    #inital speed (km/hrs)
        theta0=25, #initial orientation (degrees)
        omega0=1.1,  #initial angular velocity (rad/s)
        L = 10,      #lenght (m)
        W =2.5,      # width (m)
        n = 800,     #dynamic friction coeff (N/m^2)
        alpha = 25,   #Initial orientation of the center of mass
        N = 1000    #iteration per seconds (in this case ms)
        )

    my_truck1.simulate(t0=0.0, tf=10.0, dt=0.05)

main()
from ITS_THE_FINAL_HOMEWORK import Camion

def main():

    my_truck = Camion(
        m=12000,     # Mass (kg)
        v0=120,      #inital speed (km/hrs)
        theta0=10,   #initial orientation (degrees)
        omega0=0.2,    #initial angular velocity (rad/s)
        L = 10,      #lenght (m)
        W =2.5,      # width (m)
        n = 800,     #dynamic friction coeff (N/m^2)
        alpha = 25,  #Initial orientation of the center of mass
        N = 1000     #iteration per seconds (in this case, converts to ms)
        )

    my_truck.simulate(t0=0.0, tf=10.0, dt=0.01)

main()
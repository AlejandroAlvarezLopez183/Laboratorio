package UV.pendulo;

/**
 * Física del péndulo invertido sobre carro.
 * Ecuaciones de movimiento + integrador Runge-Kutta 4to orden.
 * Porto directo de _derivs() y _step() de pendulo.py.
 *
 * M = masa del carro (kg)
 * m = masa del péndulo (kg)
 * l = longitud varilla (m)
 * g = gravedad (m/s²)
 *
 * Estado: [x, xDot, theta, thetaDot]
 */
public class PendulumPhysics {

    // Parámetros físicos (los mismos que pendulo.py)
    public final double M = 1.0;
    public final double m = 0.1;
    public final double l = 0.5;
    public final double g = 9.81;

    // Estado del sistema
    public double x = 0.0;
    public double xDot = 0.0;
    public double theta = 0.05; // ángulo inicial
    public double thetaDot = 0.0;

    // Límite dinámico del carro (calculado por PenduloApp igual que en Python)
    public double cartLimit = 2.0; // metros (se recalcula si hace falta)

    /**
     * Derivadas del sistema (igual que _derivs en pendulo.py).
     *
     * @return [xDot, xDDot, thetaDot, thetaDDot]
     */
    public double[] derivs(double x, double xd, double th, double thd, double F) {
        double s = Math.sin(th);
        double c = Math.cos(th);
        double den = l * (4.0 / 3.0 - m * c * c / (M + m));
        double nt = (F + m * l * thd * thd * s) / (M + m);
        double thDDot = (g * s - c * nt) / den;
        double xDDot = nt - m * l * thDDot * c / (M + m);
        return new double[] { xd, xDDot, thd, thDDot };
    }

    /**
     * Avanza un paso de tiempo con integrador RK4 y aplica la fuerza F.
     * Incluye la saturación de posición del carro.
     *
     * @param F  fuerza aplicada al carro (N)
     * @param dt paso de tiempo (s)
     */
    public void step(double F, double dt) {
        double x0 = x, v0 = xDot;
        double th0 = theta, om0 = thetaDot;

        double[] k1 = derivs(x0, v0, th0, om0, F);
        double[] k2 = derivs(x0 + 0.5 * dt * k1[0], v0 + 0.5 * dt * k1[1],
                th0 + 0.5 * dt * k1[2], om0 + 0.5 * dt * k1[3], F);
        double[] k3 = derivs(x0 + 0.5 * dt * k2[0], v0 + 0.5 * dt * k2[1],
                th0 + 0.5 * dt * k2[2], om0 + 0.5 * dt * k2[3], F);
        double[] k4 = derivs(x0 + dt * k3[0], v0 + dt * k3[1],
                th0 + dt * k3[2], om0 + dt * k3[3], F);

        double h = dt / 6.0;
        double nx = x0 + h * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0]);
        double nxDot = v0 + h * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1]);

        // Saturación del carro (mismo que Python)
        if (nx > cartLimit) {
            nx = cartLimit;
            nxDot = 0.0;
        }
        if (nx < -cartLimit) {
            nx = -cartLimit;
            nxDot = 0.0;
        }

        x = nx;
        xDot = nxDot;
        theta += h * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2]);
        thetaDot += h * (k1[3] + 2 * k2[3] + 2 * k3[3] + k4[3]);
    }

    /** Restablecer al estado inicial. */
    public void reset() {
        x = 0.0;
        xDot = 0.0;
        theta = 0.05;
        thetaDot = 0.0;
    }
}

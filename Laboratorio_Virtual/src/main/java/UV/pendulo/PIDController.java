package UV.pendulo;

/**
 * Controlador PID con anti-windup y salidas individuales P/I/D.
 * Puerto directo de la clase PIDController de pendulo.py.
 */
public class PIDController {

    public double kp, ki, kd;
    public final double limit; // saturación de salida y windup

    // Acumuladores
    private double integral = 0.0;
    private double prevError = 0.0;

    // Salidas individuales expuestas (para el monitor de señales)
    public double pOut = 0.0;
    public double iOut = 0.0;
    public double dOut = 0.0;

    public PIDController(double kp, double ki, double kd, double limit) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.limit = limit;
    }

    /**
     * Calcula la acción de control PID.
     *
     * @param setpoint valor deseado
     * @param current  valor actual
     * @param dt       paso de tiempo (s)
     * @return salida del controlador (saturada si limit > 0)
     */
    public double compute(double setpoint, double current, double dt) {
        double err = setpoint - current;

        // Proporcional
        pOut = kp * err;

        // Integral con anti-windup
        integral += err * dt;
        if (limit > 0.0) {
            double mi = limit / (ki > 0.0 ? ki : 1.0);
            integral = Math.max(-mi, Math.min(mi, integral));
        }
        iOut = ki * integral;

        // Derivativo
        double deriv = (err - prevError) / dt;
        dOut = kd * deriv;
        prevError = err;

        double out = pOut + iOut + dOut;
        if (limit > 0.0) {
            out = Math.max(-limit, Math.min(limit, out));
        }
        return out;
    }

    /** Reinicia el estado interno del controlador. */
    public void reset() {
        integral = 0.0;
        prevError = 0.0;
        pOut = 0.0;
        iOut = 0.0;
        dOut = 0.0;
    }
}

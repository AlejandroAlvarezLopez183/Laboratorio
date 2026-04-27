package UV.pendulo;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.concurrent.locks.ReentrantLock;

/**
 * Estado compartido entre el hilo de física y el hilo de la GUI.
 * Todos los accesos deben hacerse dentro de lock()/unlock().
 */
public class SimulationState {

    public final ReentrantLock lock = new ReentrantLock();
    private static final int N = 600;

    // ── Señales actuales ─────────────────────────────────────────────────────
    public double t = 0.0;
    public double theta = 0.05;
    public double x = 0.0;
    public double thetaDot = 0.0;
    public double xDot = 0.0;
    public double fOut = 0.0;
    public double thetaD = 0.0; // setpoint ángulo del lazo externo
    public double perturb = 0.0;

    // ── Buffers de historial (deques con tamaño máximo N) ────────────────────
    public final Deque<Double> tBuf = new ArrayDeque<>(N);
    public final Deque<Double> thBuf = new ArrayDeque<>(N);
    public final Deque<Double> xBuf = new ArrayDeque<>(N);
    public final Deque<Double> uBuf = new ArrayDeque<>(N);
    public final Deque<Double> refBuf = new ArrayDeque<>(N);
    public final Deque<Double> thdBuf = new ArrayDeque<>(N);
    public final Deque<Double> xdBuf = new ArrayDeque<>(N);
    public final Deque<Double> errBuf = new ArrayDeque<>(N);
    public final Deque<Double> pBuf = new ArrayDeque<>(N);
    public final Deque<Double> iBuf = new ArrayDeque<>(N);
    public final Deque<Double> dBuf = new ArrayDeque<>(N);

    /** Añade valor al deque con límite de tamaño. */
    public static void push(Deque<Double> d, double v) {
        if (d.size() >= N)
            d.pollFirst();
        d.addLast(v);
    }

    /** Borra todos los buffers y reinicia el tiempo. */
    public void clearBuffers() {
        tBuf.clear();
        thBuf.clear();
        xBuf.clear();
        uBuf.clear();
        refBuf.clear();
        thdBuf.clear();
        xdBuf.clear();
        errBuf.clear();
        pBuf.clear();
        iBuf.clear();
        dBuf.clear();
        t = 0.0;
    }
}

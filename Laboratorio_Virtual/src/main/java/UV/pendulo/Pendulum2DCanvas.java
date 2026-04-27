package UV.pendulo;

import javafx.scene.canvas.Canvas;
import javafx.scene.canvas.GraphicsContext;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;

/**
 * Vista 2D del péndulo invertido dibujada sobre un JavaFX Canvas.
 * Porto directo de PenduloApp._draw() de pendulo.py.
 *
 * Sistema de coordenadas:
 * - origen X = centro del canvas
 * - escala = 100 px / metro
 * - eje Y invertido (positivo hacia abajo en pantalla)
 * - pivote del carro está a cy = H * 0.52
 */
public class Pendulum2DCanvas extends Canvas {

    // ── Paleta (igual que C{} en Python) ─────────────────────────────────────
    static final Color BG_ROOT = Color.web("#0A0C10");
    static final Color BG_CARD = Color.web("#141720");
    static final Color BG_SEP = Color.web("#1E2230");
    static final Color BORDER = Color.web("#252A38");
    static final Color CYAN = Color.web("#00D4FF");
    static final Color AMBER = Color.web("#FFB020");
    static final Color RED = Color.web("#FF4466");
    static final Color GREEN = Color.web("#00E5A0");
    static final Color VIOLET = Color.web("#9D7FEA");
    static final Color ORANGE = Color.web("#FF7733");
    static final Color TXT_MUTED = Color.web("#5A6080");
    static final Color TXT_DIM = Color.web("#2E3450");

    private static final double SCALE = 100.0; // px / m
    private static final double CW = 44.0; // cart half-width px
    private static final double CH = 18.0; // cart half-height px

    private final Font fontLabel = Font.font("Courier New", 8);
    private final Font fontMono = Font.font("Courier New", FontWeight.BOLD, 9);

    public Pendulum2DCanvas(double w, double h) {
        super(w, h);
    }

    /**
     * Redibuja la escena 2D completa con el estado instantáneo dado.
     *
     * @param phys    física del péndulo (posición, ángulo)
     * @param fOut    fuerza de control actual (N)
     * @param thetaD  setpoint ángulo (rad)
     * @param perturb perturbación (N)
     */
    public void draw(PendulumPhysics phys, double fOut, double thetaD, double perturb) {
        GraphicsContext gc = getGraphicsContext2D();
        double W = getWidth();
        double H = getHeight();
        double cx = W / 2.0;
        double cy = H * 0.52;

        // ── fondo ────────────────────────────────────────────────────────────
        gc.setFill(BG_ROOT);
        gc.fillRect(0, 0, W, H);

        // ── grilla sutil ─────────────────────────────────────────────────────
        gc.setStroke(BG_SEP);
        gc.setLineWidth(1);
        for (double gx = 0; gx <= W; gx += 30) {
            gc.strokeLine(gx, 0, gx, H);
        }
        for (double gy = 0; gy <= H; gy += 30) {
            gc.strokeLine(0, gy, W, gy);
        }

        // ── línea central dashed ──────────────────────────────────────────────
        gc.setStroke(BORDER);
        gc.setLineWidth(2);
        gc.setLineDashes(6, 4);
        gc.strokeLine(0, cy + 16, W, cy + 16);
        gc.setLineDashes();

        // ── marcadores límite ─────────────────────────────────────────────────
        double limPx = W / 2.0 - CW - 5;
        gc.setStroke(RED);
        gc.setLineWidth(1);
        gc.setLineDashes(3, 6);
        for (int sign : new int[] { -1, 1 }) {
            double lx = cx + sign * limPx;
            gc.strokeLine(lx, 0, lx, H);
            gc.setLineDashes();
            gc.setFill(RED);
            gc.setFont(fontLabel);
            gc.fillText("LIMIT", lx - 14, H - 8);
            gc.setLineDashes(3, 6);
        }
        gc.setLineDashes();

        // ── carro ─────────────────────────────────────────────────────────────
        double carX = cx + phys.x * SCALE;

        // sombra
        gc.setFill(Color.color(0, 0, 0, 0.5));
        gc.fillRect(carX - CW + 3, cy - CH + 3, CW * 2, CH * 2);

        // cuerpo
        gc.setFill(BG_SEP);
        gc.fillRect(carX - CW, cy - CH, CW * 2, CH * 2);
        gc.setStroke(CYAN);
        gc.setLineWidth(2);
        gc.strokeRect(carX - CW, cy - CH, CW * 2, CH * 2);

        // detalle interior
        gc.setFill(BG_CARD);
        gc.fillRect(carX - CW + 4, cy - CH + 4, CW * 2 - 8, CH * 2 - 8);
        gc.setStroke(BORDER);
        gc.setLineWidth(1);
        gc.strokeRect(carX - CW + 4, cy - CH + 4, CW * 2 - 8, CH * 2 - 8);

        // etiqueta CART
        gc.setFill(CYAN);
        gc.setFont(fontLabel);
        gc.fillText("CART", carX - 10, cy + 4);

        // ruedas
        for (double wx : new double[] { carX - CW + 10, carX + CW - 10 }) {
            gc.setFill(BG_ROOT);
            gc.fillOval(wx - 6, cy + CH - 4, 12, 12);
            gc.setStroke(TXT_MUTED);
            gc.setLineWidth(1);
            gc.strokeOval(wx - 6, cy + CH - 4, 12, 12);
            gc.setFill(TXT_MUTED);
            gc.fillOval(wx - 2, cy + CH, 4, 4);
        }

        // ── varilla del péndulo ───────────────────────────────────────────────
        double plen = phys.l * 2 * SCALE;
        double px = carX + Math.sin(phys.theta) * plen;
        double py = cy - Math.cos(phys.theta) * plen;

        // sombra varilla
        gc.setStroke(Color.color(0, 0, 0, 0.5));
        gc.setLineWidth(4);
        gc.strokeLine(carX + 2, cy + 2, px + 2, py + 2);

        // varilla
        gc.setStroke(AMBER);
        gc.setLineWidth(3);
        gc.strokeLine(carX, cy, px, py);

        // glow exterior del bob
        gc.setFill(BG_ROOT);
        gc.fillOval(px - 14, py - 14, 28, 28);
        gc.setStroke(AMBER);
        gc.setLineWidth(2);
        gc.strokeOval(px - 14, py - 14, 28, 28);

        // bob sólido
        gc.setFill(AMBER);
        gc.fillOval(px - 8, py - 8, 16, 16);

        // pivote del carro
        gc.setFill(BG_CARD);
        gc.fillOval(carX - 5, cy - 5, 10, 10);
        gc.setStroke(CYAN);
        gc.setLineWidth(2);
        gc.strokeOval(carX - 5, cy - 5, 10, 10);

        // ── HUD ──────────────────────────────────────────────────────────────
        double hx = 12;
        gc.setFont(fontLabel);
        drawHud(gc, hx, 12, "X POS :", String.format("%+.3f m", phys.x), CYAN);
        drawHud(gc, hx, 26, "THETA :", String.format("%+.2f°", Math.toDegrees(phys.theta)), AMBER);
        drawHud(gc, hx, 40, "THETA*:", String.format("%+.2f°", Math.toDegrees(thetaD)), VIOLET);
        drawHud(gc, hx, 54, "FORCE :", String.format("%+.2f N", fOut), GREEN);
        drawHud(gc, hx, 68, "DIST  :", String.format("%+.2f N", perturb), ORANGE);
    }

    private void drawHud(GraphicsContext gc, double hx, double y,
            String label, String val, Color valColor) {
        gc.setFill(TXT_MUTED);
        gc.setFont(fontLabel);
        gc.fillText(label, hx, y);
        gc.setFill(valColor);
        gc.setFont(fontMono);
        gc.fillText(val, hx + 56, y);
    }
}

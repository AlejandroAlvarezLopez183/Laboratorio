package UV.pendulo;

import javafx.collections.FXCollections;
import javafx.collections.ObservableList;
import javafx.geometry.Insets;
import javafx.geometry.Side;
import javafx.scene.chart.*;
import javafx.scene.control.Button;
import javafx.scene.layout.*;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;
import javafx.scene.text.Text;

import java.util.*;

/**
 * Panel de gráficas con 7 vistas ciclables.
 * Equivalente al Signal Monitor + NEXT VIEW de pendulo.py.
 *
 * Vista 0 – estado : θ(t) y x(t)
 * Vista 1 – control : F(t)
 * Vista 2 – referencia : θ*(t) vs θ(t)
 * Vista 3 – fase : θ vs dθ/dt
 * Vista 4 – esfuerzo_pid : P(t), I(t), D(t) + ref en eje secundario
 * Vista 5 – velocidades : dθ/dt y dx/dt
 * Vista 6 – error : e(t) = θ* − θ
 */
public class GraphPanel extends VBox {

    // ── Paleta ────────────────────────────────────────────────────────────────
    private static final String AMBER = "#FFB020";
    private static final String CYAN = "#00D4FF";
    private static final String GREEN = "#00E5A0";
    private static final String VIOLET = "#9D7FEA";
    private static final String ORANGE = "#FF7733";
    private static final String TEAL = "#00BFA5";
    private static final String RED = "#FF4466";
    private static final String MUTED = "#5A6080";
    private static final String BG = "#0A0C10";
    private static final String BGCARD = "#141720";
    private static final String BORDER = "#252A38";

    // ── Vistas disponibles ────────────────────────────────────────────────────
    private static final String[] MODES = {
            "estado", "control", "referencia", "fase",
            "esfuerzo_pid", "velocidades", "error"
    };
    private static final String[] TITLES = {
            "STATES  ·  position & angle",
            "CONTROL OUTPUT  ·  force F(t)",
            "OUTER LOOP  ·  θ* vs θ real",
            "PHASE PLANE  ·  θ vs dθ/dt",
            "PID EFFORT  ·  P / I / D + reference r",
            "VELOCITIES  ·  dθ/dt & dx/dt",
            "TRACKING ERROR  ·  e(t) = θ* − θ"
    };

    private int modeIndex = 0;

    // Chart
    private final LineChart<Number, Number> chart;
    private final NumberAxis xAxis = new NumberAxis();
    private final NumberAxis yAxis = new NumberAxis();

    // Series
    private final XYChart.Series<Number, Number> serTheta = series("θ real (rad)", AMBER);
    private final XYChart.Series<Number, Number> serX = series("x (m)", CYAN);
    private final XYChart.Series<Number, Number> serU = series("F (N)", GREEN);
    private final XYChart.Series<Number, Number> serRef = series("θ* (rad)", VIOLET);
    private final XYChart.Series<Number, Number> serThetaD = series("dθ/dt (rad/s)", ORANGE);
    private final XYChart.Series<Number, Number> serXD = series("dx/dt (m/s)", TEAL);
    private final XYChart.Series<Number, Number> serP = series("P", CYAN);
    private final XYChart.Series<Number, Number> serI = series("I", GREEN);
    private final XYChart.Series<Number, Number> serD = series("D", RED);
    private final XYChart.Series<Number, Number> serErr = series("e(t)", AMBER);
    private final XYChart.Series<Number, Number> serFase = series("phase traj.", VIOLET);

    // Botón y título
    private final Button btnNext;
    private final Text lblTitle;

    @SuppressWarnings("unchecked")
    public GraphPanel() {
        setBackground(new Background(new BackgroundFill(
                Color.web(BGCARD), CornerRadii.EMPTY, Insets.EMPTY)));

        // ── Cabecera ──────────────────────────────────────────────────────────
        HBox header = new HBox();
        header.setPadding(new Insets(6, 10, 4, 10));
        header.setBackground(new Background(new BackgroundFill(
                Color.web(BGCARD), CornerRadii.EMPTY, Insets.EMPTY)));

        lblTitle = new Text("SIGNAL MONITOR");
        lblTitle.setFill(Color.web(MUTED));
        lblTitle.setFont(Font.font("Courier New", FontWeight.NORMAL, 9));

        Region spacer = new Region();
        HBox.setHgrow(spacer, Priority.ALWAYS);

        btnNext = new Button("NEXT VIEW  ▸");
        btnNext.setFont(Font.font("Courier New", FontWeight.NORMAL, 9));
        btnNext.setStyle(
                "-fx-background-color:#1E2230; -fx-text-fill:#00D4FF;" +
                        "-fx-border-color:transparent; -fx-cursor: hand;" +
                        "-fx-padding: 3 8 3 8;");
        btnNext.setOnAction(e -> nextView());
        btnNext.setOnMouseEntered(e -> btnNext.setStyle(
                "-fx-background-color:#252A38; -fx-text-fill:#00D4FF;" +
                        "-fx-border-color:transparent; -fx-cursor: hand;" +
                        "-fx-padding: 3 8 3 8;"));
        btnNext.setOnMouseExited(e -> btnNext.setStyle(
                "-fx-background-color:#1E2230; -fx-text-fill:#00D4FF;" +
                        "-fx-border-color:transparent; -fx-cursor: hand;" +
                        "-fx-padding: 3 8 3 8;"));

        header.getChildren().addAll(lblTitle, spacer, btnNext);

        // ── Chart ─────────────────────────────────────────────────────────────
        xAxis.setAutoRanging(false);
        xAxis.setTickLabelFont(Font.font("Courier New", 7));
        xAxis.setTickLabelFill(Color.web(MUTED));

        yAxis.setAutoRanging(false);
        yAxis.setTickLabelFont(Font.font("Courier New", 7));
        yAxis.setTickLabelFill(Color.web(MUTED));

        chart = new LineChart<>(xAxis, yAxis);
        chart.setAnimated(false);
        chart.setCreateSymbols(false);
        chart.setLegendSide(Side.TOP);
        chart.setPadding(new Insets(0, 4, 4, 4));
        chart.setStyle(
                "-fx-background-color:" + BG + ";" +
                        "-fx-plot-background-color:" + BGCARD + ";" +
                        "-fx-chart-legend-background-color:" + BGCARD + ";" +
                        "-fx-chart-legend-text-fill:" + MUTED + ";");

        VBox.setVgrow(chart, Priority.ALWAYS);

        getChildren().addAll(header, chart);

        // Inicializar primera vista
        applyView();
    }

    // ── API pública ───────────────────────────────────────────────────────────

    /** Actualiza las series de la gráfica con los datos del estado compartido. */
    @SuppressWarnings("unchecked")
    public void update(SimulationState st) {
        if (st.tBuf.size() < 2)
            return;

        Double[] t = st.tBuf.toArray(new Double[0]);
        Double[] th = st.thBuf.toArray(new Double[0]);
        Double[] x = st.xBuf.toArray(new Double[0]);
        Double[] u = st.uBuf.toArray(new Double[0]);
        Double[] ref = st.refBuf.toArray(new Double[0]);
        Double[] thd = st.thdBuf.toArray(new Double[0]);
        Double[] xd = st.xdBuf.toArray(new Double[0]);
        Double[] err = st.errBuf.toArray(new Double[0]);
        Double[] p = st.pBuf.toArray(new Double[0]);
        Double[] ii = st.iBuf.toArray(new Double[0]);
        Double[] d = st.dBuf.toArray(new Double[0]);

        String mode = MODES[modeIndex];

        // Ventana temporal: últimos 4 s
        double tMax = t[t.length - 1];
        double tMin = Math.max(0, tMax - 4.0);

        switch (mode) {
            case "estado" -> {
                fill(serTheta, t, th);
                fill(serX, t, x);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 0.2, th, x);
                xAxis.setLabel("time (s)");
            }
            case "control" -> {
                fill(serU, t, u);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 5.0, u);
                xAxis.setLabel("time (s)");
            }
            case "referencia" -> {
                fill(serTheta, t, th);
                fill(serRef, t, ref);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 0.2, th, ref);
                xAxis.setLabel("time (s)");
            }
            case "fase" -> {
                fillXY(serFase, th, thd);
                double mn = min(th);
                double mx = max(th);
                double mg = Math.max(0.05, Math.abs(mx - mn) * 0.1);
                xAxis.setLowerBound(mn - mg);
                xAxis.setUpperBound(mx + mg);
                autoY(yAxis, 0.5, thd);
                xAxis.setLabel("θ (rad)");
            }
            case "esfuerzo_pid" -> {
                fill(serP, t, p);
                fill(serI, t, ii);
                fill(serD, t, d);
                fill(serRef, t, ref);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 1.0, p, ii, d);
                xAxis.setLabel("time (s)");
            }
            case "velocidades" -> {
                fill(serThetaD, t, thd);
                fill(serXD, t, xd);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 0.5, thd, xd);
                xAxis.setLabel("time (s)");
            }
            case "error" -> {
                fill(serErr, t, err);
                xAxis.setLowerBound(tMin);
                xAxis.setUpperBound(tMax + 0.1);
                autoY(yAxis, 0.1, err);
                xAxis.setLabel("time (s)");
            }
        }
    }

    // ── Helpers ───────────────────────────────────────────────────────────────

    private void nextView() {
        modeIndex = (modeIndex + 1) % MODES.length;
        applyView();
    }

    @SuppressWarnings("unchecked")
    private void applyView() {
        chart.getData().clear();
        lblTitle.setText(TITLES[modeIndex]);
        int next = (modeIndex + 1) % MODES.length;
        btnNext.setText("NEXT: " + MODES[next].toUpperCase() + "  ▸");

        switch (MODES[modeIndex]) {
            case "estado" -> chart.getData().addAll(serTheta, serX);
            case "control" -> chart.getData().add(serU);
            case "referencia" -> chart.getData().addAll(serTheta, serRef);
            case "fase" -> chart.getData().add(serFase);
            case "esfuerzo_pid" -> chart.getData().addAll(serP, serI, serD, serRef);
            case "velocidades" -> chart.getData().addAll(serThetaD, serXD);
            case "error" -> chart.getData().add(serErr);
        }

        // Aplicar colores CSS a cada serie
        applySeriesStyle(serTheta, AMBER);
        applySeriesStyle(serX, CYAN);
        applySeriesStyle(serU, GREEN);
        applySeriesStyle(serRef, VIOLET);
        applySeriesStyle(serThetaD, ORANGE);
        applySeriesStyle(serXD, TEAL);
        applySeriesStyle(serP, CYAN);
        applySeriesStyle(serI, GREEN);
        applySeriesStyle(serD, RED);
        applySeriesStyle(serErr, AMBER);
        applySeriesStyle(serFase, VIOLET);
    }

    private static void applySeriesStyle(XYChart.Series<Number, Number> s, String hexColor) {
        if (s.getNode() != null) {
            s.getNode().setStyle("-fx-stroke:" + hexColor + "; -fx-stroke-width: 1.5px;");
        }
    }

    private static XYChart.Series<Number, Number> series(String name, String color) {
        XYChart.Series<Number, Number> s = new XYChart.Series<>();
        s.setName(name);
        return s;
    }

    private static void fill(XYChart.Series<Number, Number> s, Double[] xs, Double[] ys) {
        ObservableList<XYChart.Data<Number, Number>> data = FXCollections.observableArrayList();
        int n = Math.min(xs.length, ys.length);
        for (int i = 0; i < n; i++)
            data.add(new XYChart.Data<>(xs[i], ys[i]));
        s.setData(data);
    }

    private static void fillXY(XYChart.Series<Number, Number> s, Double[] xs, Double[] ys) {
        fill(s, xs, ys);
    }

    private static void autoY(NumberAxis ax, double minMargin, Double[]... arrays) {
        double mn = Double.MAX_VALUE;
        double mx = -Double.MAX_VALUE;
        for (Double[] arr : arrays) {
            for (double v : arr) {
                mn = Math.min(mn, v);
                mx = Math.max(mx, v);
            }
        }
        double mg = Math.max(minMargin, Math.abs(mx - mn) * 0.12);
        ax.setLowerBound(mn - mg);
        ax.setUpperBound(mx + mg);
    }

    private static double min(Double[] a) {
        return Arrays.stream(a).mapToDouble(Double::doubleValue).min().orElse(-1);
    }

    private static double max(Double[] a) {
        return Arrays.stream(a).mapToDouble(Double::doubleValue).max().orElse(1);
    }
}

package UV.pendulo;

import javafx.animation.AnimationTimer;
import javafx.application.Application;
import javafx.geometry.Insets;
import javafx.geometry.Pos;
import javafx.scene.Scene;
import javafx.scene.control.*;
import javafx.scene.layout.*;
import javafx.scene.paint.Color;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;
import javafx.scene.text.Text;
import javafx.stage.Stage;

/**
 * Aplicación principal del simulador PID Cascade — Péndulo Invertido.
 * Porta la lógica completa de pendulo.py a JavaFX.
 *
 * Arquitectura de hilos:
 * • Hilo de física (daemon Thread): integra RK4 y los PIDs cada 16 ms
 * • AnimationTimer (JavaFX thread): actualiza Canvas/3D y gráficas a ~60 fps
 * • SimulationState + ReentrantLock: sincronización entre ambos hilos
 */
public class PenduloApp extends Application {

    // ── Física y control ──────────────────────────────────────────────────────
    private final SimulationState state = new SimulationState();
    private final PendulumPhysics phys = new PendulumPhysics();
    private final PIDController pidAng = new PIDController(100.0, 0.0, 20.0, 20.0);
    private final PIDController pidPos = new PIDController(0.1, 0.0, 0.1, 0.2);

    // ── UI ────────────────────────────────────────────────────────────────────
    private Pendulum2DCanvas canvas2D;
    private Pendulum3DView view3D;
    private GraphPanel graphPanel;
    private StackPane viewStack;

    // Campos de ganancias PID
    private TextField fKpA, fKiA, fKdA;
    private TextField fKpX, fKiX, fKdX;

    // Telemetría
    private Text telX, telTheta, telThetaD, telForce, telPerturb;

    // Tiempo en cabecera
    private Text lblTime;
    private Text lblStatus;

    private boolean is3D = false;

    @Override
    public void start(Stage stage) {
        stage.setTitle("PID CASCADE CONTROL  ·  Inverted Pendulum Simulator");
        stage.setMinWidth(1100);
        stage.setMinHeight(720);

        BorderPane root = new BorderPane();
        root.setStyle("-fx-background-color:#0A0C10;");

        // ── Barra de título ───────────────────────────────────────────────────
        root.setTop(buildHeader());

        // ── Cuerpo ────────────────────────────────────────────────────────────
        HBox body = new HBox();
        body.setPadding(new Insets(6, 10, 10, 10));
        body.setSpacing(8);
        body.setStyle("-fx-background-color:#0A0C10;");

        VBox leftCol = buildLeftColumn();
        HBox.setHgrow(leftCol, Priority.ALWAYS);

        VBox rightPanel = buildRightPanel();
        rightPanel.setMinWidth(270);
        rightPanel.setMaxWidth(270);

        body.getChildren().addAll(leftCol, rightPanel);
        root.setCenter(body);

        Scene scene = new Scene(root, 1200, 760, Color.web("#0A0C10"));
        stage.setScene(scene);
        stage.show();

        // Hilo de física
        Thread physThread = new Thread(this::physicsLoop);
        physThread.setDaemon(true);
        physThread.start();


        new AnimationTimer() {
            @Override
            public void handle(long now) {
                updateGUI();
            }
        }.start();
    }

    private HBox buildHeader() {
        HBox bar = new HBox();
        bar.setAlignment(Pos.CENTER_LEFT);
        bar.setPadding(new Insets(8, 18, 8, 18));
        bar.setStyle("-fx-background-color:#0A0C10;" +
                "-fx-border-color:#252A38; -fx-border-width: 0 0 1 0;");

        Text title = new Text("▶  PID CASCADE CONTROL SIMULATOR  ·  INVERTED PENDULUM");
        title.setFill(Color.web("#00D4FF"));
        title.setFont(Font.font("Courier New", FontWeight.BOLD, 13));

        Region sp = new Region();
        HBox.setHgrow(sp, Priority.ALWAYS);

        lblTime = new Text("T = 0.000 s");
        lblTime.setFill(Color.web("#5A6080"));
        lblTime.setFont(Font.font("Courier New", FontWeight.BOLD, 9));

        bar.getChildren().addAll(title, sp, lblTime);
        return bar;
    }

    private VBox buildLeftColumn() {
        VBox col = new VBox(6);
        col.setStyle("-fx-background-color:#0A0C10;");
        canvas2D = new Pendulum2DCanvas(640, 260);
        view3D = new Pendulum3DView(640, 260);

        viewStack = new StackPane(canvas2D);
        viewStack.setMinHeight(260);
        viewStack.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");
        VBox.setVgrow(viewStack, Priority.ALWAYS);
        HBox viewHeader = new HBox();
        viewHeader.setPadding(new Insets(6, 10, 4, 10));
        viewHeader.setAlignment(Pos.CENTER_LEFT);
        viewHeader.setStyle("-fx-background-color:#141720;");

        Text viewLabel = new Text("SIMULATION VIEWPORT");
        viewLabel.setFill(Color.web("#5A6080"));
        viewLabel.setFont(Font.font("Courier New", 9));

        Region sp2 = new Region();
        HBox.setHgrow(sp2, Priority.ALWAYS);

        lblStatus = new Text("● RUNNING");
        lblStatus.setFill(Color.web("#00E5A0"));
        lblStatus.setFont(Font.font("Courier New", 9));

        ToggleButton toggleView = new ToggleButton("3D VIEW  ⬡");
        toggleView.setFont(Font.font("Courier New", FontWeight.BOLD, 9));
        toggleView.setStyle(
                "-fx-background-color:#1E2230; -fx-text-fill:#FFB020;" +
                        "-fx-border-color:#252A38; -fx-cursor:hand;" +
                        "-fx-padding: 3 8 3 8;");
        toggleView.setOnAction(e -> {
            is3D = toggleView.isSelected();
            viewStack.getChildren().clear();
            viewStack.getChildren().add(is3D ? view3D : canvas2D);
            toggleView.setText(is3D ? "2D VIEW  ▣" : "3D VIEW  ⬡");
        });

        viewHeader.getChildren().addAll(viewLabel, sp2, lblStatus,
                new Separator(), toggleView);

        VBox viewBox = new VBox(viewHeader, viewStack);
        viewBox.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");
        VBox.setVgrow(viewBox, Priority.ALWAYS);
        VBox.setVgrow(viewStack, Priority.ALWAYS);

        VBox perturbBox = buildPerturbPanel();

        graphPanel = new GraphPanel();
        VBox.setVgrow(graphPanel, Priority.ALWAYS);

        col.getChildren().addAll(viewBox, perturbBox, graphPanel);
        VBox.setVgrow(viewBox, Priority.ALWAYS);
        return col;
    }

    private VBox buildPerturbPanel() {
        VBox box = new VBox(6);
        box.setPadding(new Insets(8, 12, 8, 12));
        box.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");

        Text lbl = new Text("EXTERNAL DISTURBANCE FORCE");
        lbl.setFill(Color.web("#5A6080"));
        lbl.setFont(Font.font("Courier New", 9));

        Slider slider = new Slider(-15, 15, 0);
        slider.setShowTickLabels(false);
        slider.setShowTickMarks(true);
        slider.setMajorTickUnit(5);
        slider.setBlockIncrement(0.5);
        slider.setStyle("-fx-control-inner-background:#1E2230; -fx-accent:#FF7733;");

        Text valLabel = new Text("  0.0 N");
        valLabel.setFill(Color.web("#FF7733"));
        valLabel.setFont(Font.font("Courier New", FontWeight.BOLD, 11));

        slider.valueProperty().addListener((obs, oldV, newV) -> {
            double v = newV.doubleValue();
            state.lock.lock();
            try {
                state.perturb = v;
            } finally {
                state.lock.unlock();
            }
            valLabel.setText(String.format("%+.1f N", v));
        });

        HBox row = new HBox(6);
        row.setAlignment(Pos.CENTER_LEFT);
        Text lblMinus = new Text("-15 N");
        lblMinus.setFill(Color.web("#5A6080"));
        lblMinus.setFont(Font.font("Courier New", 8));
        Text lblPlus = new Text("+15 N");
        lblPlus.setFill(Color.web("#5A6080"));
        lblPlus.setFont(Font.font("Courier New", 8));
        HBox.setHgrow(slider, Priority.ALWAYS);
        row.getChildren().addAll(lblMinus, slider, lblPlus, valLabel);

        box.getChildren().addAll(lbl, row);
        return box;
    }

    private VBox buildRightPanel() {
        VBox panel = new VBox(6);
        panel.setPadding(new Insets(0, 0, 0, 0));
        panel.setStyle("-fx-background-color:#0A0C10;");
        VBox secAng = buildSection("INNER LOOP — ANGLE", "#FFB020");
        fKpA = gainRow(secAng, "Kp", pidAng.kp, "#FFB020");
        fKiA = gainRow(secAng, "Ki", pidAng.ki, "#FFB020");
        fKdA = gainRow(secAng, "Kd", pidAng.kd, "#FFB020");


        VBox secPos = buildSection("OUTER LOOP — POSITION", "#00D4FF");
        fKpX = gainRow(secPos, "Kp", pidPos.kp, "#00D4FF");
        fKiX = gainRow(secPos, "Ki", pidPos.ki, "#00D4FF");
        fKdX = gainRow(secPos, "Kd", pidPos.kd, "#00D4FF");

        Button btnApply = new Button("▶  APPLY GAINS");
        btnApply.setMaxWidth(Double.MAX_VALUE);
        btnApply.setFont(Font.font("Courier New", FontWeight.BOLD, 11));
        btnApply.setStyle(
                "-fx-background-color:#00D4FF; -fx-text-fill:#0A0C10;" +
                        "-fx-cursor:hand; -fx-padding: 9 0 9 0;");
        btnApply.setOnAction(e -> applyGains());

        Button btnReset = new Button("↺  RESET SIMULATION");
        btnReset.setMaxWidth(Double.MAX_VALUE);
        btnReset.setFont(Font.font("Courier New", FontWeight.BOLD, 9));
        btnReset.setStyle(
                "-fx-background-color:#1E2230; -fx-text-fill:#E8EAF0;" +
                        "-fx-cursor:hand; -fx-padding: 7 0 7 0;");
        btnReset.setOnAction(e -> resetSimulation());

        VBox btnBox = new VBox(6, btnApply, btnReset);
        btnBox.setPadding(new Insets(8, 10, 8, 10));
        btnBox.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");


        VBox teleBox = buildTelemetryPanel();

        panel.getChildren().addAll(secAng, secPos, btnBox, teleBox);
        return panel;
    }

    private VBox buildSection(String title, String hexColor) {
        VBox box = new VBox(6);
        box.setPadding(new Insets(10, 12, 10, 12));
        box.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");


        HBox header = new HBox(8);
        header.setAlignment(Pos.CENTER_LEFT);
        Pane accent = new Pane();
        accent.setMinWidth(3);
        accent.setMaxWidth(3);
        accent.setMinHeight(14);
        accent.setStyle("-fx-background-color:" + hexColor + ";");
        Text lbl = new Text(title);
        lbl.setFill(Color.web(hexColor));
        lbl.setFont(Font.font("Courier New", FontWeight.BOLD, 11));
        header.getChildren().addAll(accent, lbl);
        box.getChildren().add(header);
        return box;
    }

    private TextField gainRow(VBox parent, String label, double defaultVal, String accent) {
        HBox row = new HBox(6);
        row.setAlignment(Pos.CENTER_LEFT);

        Text lbl = new Text(label);
        lbl.setFill(Color.web(accent));
        lbl.setFont(Font.font("Courier New", FontWeight.BOLD, 9));
        lbl.setWrappingWidth(24);

        TextField tf = new TextField(String.valueOf(defaultVal));
        tf.setFont(Font.font("Courier New", 10));
        tf.setStyle(
                "-fx-background-color:#0A0C10; -fx-text-fill:" + accent + ";" +
                        "-fx-border-color:#252A38; -fx-border-width:1;" +
                        "-fx-alignment:center-right; -fx-padding: 5;");
        HBox.setHgrow(tf, Priority.ALWAYS);

        row.getChildren().addAll(lbl, tf);
        parent.getChildren().add(row);
        return tf;
    }

    private VBox buildTelemetryPanel() {
        VBox box = new VBox(6);
        box.setPadding(new Insets(10, 12, 10, 12));
        box.setStyle("-fx-background-color:#141720; -fx-border-color:#252A38; -fx-border-width:1;");

        Text hdr = new Text("TELEMETRY");
        hdr.setFill(Color.web("#5A6080"));
        hdr.setFont(Font.font("Courier New", 9));
        box.getChildren().add(hdr);

        telX = teleRow(box, "X POSITION", "0.000 m", "#00D4FF");
        telTheta = teleRow(box, "ANGLE θ", "0.000 rad", "#FFB020");
        telThetaD = teleRow(box, "SETPOINT θ*", "0.000 rad", "#9D7FEA");
        telForce = teleRow(box, "FORCE OUT", "0.000 N", "#00E5A0");
        telPerturb = teleRow(box, "DISTURBANCE", "0.000 N", "#FF7733");
        return box;
    }

    private Text teleRow(VBox parent, String label, String init, String hex) {
        HBox row = new HBox();
        row.setAlignment(Pos.CENTER_LEFT);

        Text lblT = new Text(label);
        lblT.setFill(Color.web("#5A6080"));
        lblT.setFont(Font.font("Courier New", 8));
        lblT.setWrappingWidth(90);

        Text val = new Text(init);
        val.setFill(Color.web(hex));
        val.setFont(Font.font("Courier New", FontWeight.BOLD, 9));

        Region sp = new Region();
        HBox.setHgrow(sp, Priority.ALWAYS);

        row.getChildren().addAll(lblT, sp, val);
        parent.getChildren().add(row);
        return val;
    }

    // LÓGICA DE FÍSICA (hilo daemon)


    private void physicsLoop() {
        while (!Thread.currentThread().isInterrupted()) {
            long t0 = System.currentTimeMillis();

            state.lock.lock();
            try {
                double dt = 0.016 / 5.0;
                double perturb = state.perturb;

                for (int i = 0; i < 5; i++) {
                    // Lazo externo: setpoint de ángulo desde posición
                    double thetaD = pidPos.compute(0.0, phys.x, dt);
                    // Lazo interno: fuerza desde ángulo
                    double u = pidAng.compute(thetaD, phys.theta, dt);
                    double F = -u + perturb;

                    phys.step(F, dt);
                    state.t += dt;
                    state.thetaD = thetaD;
                    state.fOut = F;
                }

                // Copiar estado al objeto compartido
                state.theta = phys.theta;
                state.x = phys.x;
                state.thetaDot = phys.thetaDot;
                state.xDot = phys.xDot;

                // Pushear a los buffers
                SimulationState.push(state.tBuf, state.t);
                SimulationState.push(state.thBuf, state.theta);
                SimulationState.push(state.xBuf, state.x);
                SimulationState.push(state.uBuf, state.fOut);
                SimulationState.push(state.refBuf, state.thetaD);
                SimulationState.push(state.thdBuf, state.thetaDot);
                SimulationState.push(state.xdBuf, state.xDot);
                SimulationState.push(state.errBuf, state.thetaD - state.theta);
                SimulationState.push(state.pBuf, pidAng.pOut);
                SimulationState.push(state.iBuf, pidAng.iOut);
                SimulationState.push(state.dBuf, pidAng.dOut);

            } finally {
                state.lock.unlock();
            }

            long elapsed = System.currentTimeMillis() - t0;
            long sleep = 16 - elapsed;
            if (sleep > 0) {
                try {
                    Thread.sleep(sleep);
                } catch (InterruptedException ex) {
                    break;
                }
            }
        }
    }

    private void updateGUI() {
        // Snapshot thread-safe
        double snapX, snapTheta, snapThetaDot, snapXDot, snapF, snapThetaD, snapPerturb, snapT;

        state.lock.lock();
        try {
            snapX = state.x;
            snapTheta = state.theta;
            snapThetaDot = state.thetaDot;
            snapXDot = state.xDot;
            snapF = state.fOut;
            snapThetaD = state.thetaD;
            snapPerturb = state.perturb;
            snapT = state.t;

            phys.x = snapX;
            phys.theta = snapTheta;
            phys.thetaDot = snapThetaDot;
            phys.xDot = snapXDot;
        } finally {
            state.lock.unlock();
        }

        if (is3D) {
            view3D.update(phys, snapF);
        } else {
            canvas2D.draw(phys, snapF, snapThetaD, snapPerturb);
        }

        state.lock.lock();
        try {
            graphPanel.update(state);
        } finally {
            state.lock.unlock();
        }

        telX.setText(String.format("%+.3f m", snapX));
        telTheta.setText(String.format("%+.3f rad", snapTheta));
        telThetaD.setText(String.format("%+.3f rad", snapThetaD));
        telForce.setText(String.format("%+.2f N", snapF));
        telPerturb.setText(String.format("%+.2f N", snapPerturb));
        lblTime.setText(String.format("T = %7.3f s", snapT));
    }

    // ═══════════════════════════════════════════════════════════════════════════
    // CALLBACKS DE BOTONES
    // ═══════════════════════════════════════════════════════════════════════════

    private void applyGains() {
        state.lock.lock();
        try {
            pidAng.kp = parseDouble(fKpA, pidAng.kp);
            pidAng.ki = parseDouble(fKiA, pidAng.ki);
            pidAng.kd = parseDouble(fKdA, pidAng.kd);
            pidPos.kp = parseDouble(fKpX, pidPos.kp);
            pidPos.ki = parseDouble(fKiX, pidPos.ki);
            pidPos.kd = parseDouble(fKdX, pidPos.kd);
        } finally {
            state.lock.unlock();
        }
    }

    private void resetSimulation() {
        state.lock.lock();
        try {
            phys.reset();
            pidAng.reset();
            pidPos.reset();
            state.t = 0.0;
            state.theta = phys.theta;
            state.x = phys.x;
            state.thetaDot = 0.0;
            state.xDot = 0.0;
            state.fOut = 0.0;
            state.thetaD = 0.0;
            state.clearBuffers();
        } finally {
            state.lock.unlock();
        }
    }

    private double parseDouble(TextField tf, double fallback) {
        try {
            return Double.parseDouble(tf.getText().trim());
        } catch (NumberFormatException ex) {
            return fallback;
        }
    }

    // ── Entry point ───────────────────────────────────────────────────────────
    public static void main(String[] args) {
        launch(args);
    }
}

package UV.pendulo;

import javafx.scene.*;
import javafx.scene.input.MouseButton;
import javafx.scene.input.MouseEvent;
import javafx.scene.input.ScrollEvent;
import javafx.scene.layout.Pane;
import javafx.scene.layout.StackPane;
import javafx.scene.paint.Color;
import javafx.scene.paint.PhongMaterial;
import javafx.scene.shape.*;
import javafx.scene.text.Font;
import javafx.scene.text.FontWeight;
import javafx.scene.text.Text;
import javafx.scene.transform.Rotate;
import javafx.scene.transform.Translate;

/**
 * Vista 3D interactiva del péndulo invertido.
 *
 * Controles de cámara:
 * • Arrastrar botón izquierdo → órbita (azimut + elevación)
 * • Rueda del ratón → zoom
 * • Arrastrar botón derecho → paneo lateral
 * • Doble clic → restaurar vista por defecto
 */
public class Pendulum3DView extends StackPane {

    // ── Escala de la escena ───────────────────────────────────────────────────
    private static final double UNIT = 100.0;
    private static final double RAIL_LEN = 520.0;
    private static final double CART_W = 42.0;
    private static final double CART_H = 26.0;
    private static final double CART_D = 22.0;
    private static final double ROD_RADIUS = 3.5;
    private static final double BOB_RADIUS = 13.0;
    private static final double PIVOT_R = 7.5;
    private static final double WHEEL_R = 6.0;
    private static final double WHEEL_THK = 4.5; // thickness of cylinder wheel

    // ── Cámara y pivot ────────────────────────────────────────────────────────
    private static final double DEFAULT_AZIMUTH = -45.0;
    private static final double DEFAULT_ELEVATION = -20.0;
    private static final double DEFAULT_ZOOM = -750.0;

    private final Rotate rotAzimuth = new Rotate(DEFAULT_AZIMUTH, Rotate.Y_AXIS);
    private final Rotate rotElevation = new Rotate(DEFAULT_ELEVATION, Rotate.X_AXIS);
    private final Translate camTranslate = new Translate(0, 0, DEFAULT_ZOOM);
    private final Translate panTranslate = new Translate(0, 0, 0);

    private double dragStartX, dragStartY;

    // ── Materiales ────────────────────────────────────────────────────────────
    private final PhongMaterial matRail = mat("#1A1E2C", "#3A4060", 64);
    private final PhongMaterial matCart = mat("#1E2230", "#00D4FF", 96);
    private final PhongMaterial matRod = mat("#D08000", "#FFE080", 128);
    private final PhongMaterial matBob = mat("#CC8800", "#FFEE88", 200);
    private final PhongMaterial matPivot = mat("#00B8DC", "#80EEFF", 128);
    private final PhongMaterial matWheel = mat("#2A3050", "#6070A0", 48);
    private final PhongMaterial matForceP = mat("#00C080", "#80FFD0", 64);
    private final PhongMaterial matForceN = mat("#E03050", "#FF8099", 64);
    private final PhongMaterial matTie = mat("#151820", "#252A38", 32);
    private final PhongMaterial matLimit = mat("#CC2244", "#FF4466", 32);
    private final PhongMaterial matFloor = mat("#0E1118", "#1E2230", 16);

    // ── Nodos actualizables ───────────────────────────────────────────────────
    private final Box cart = new Box(CART_W, CART_H, CART_D);
    private final Cylinder rod;
    private final Sphere bob = new Sphere(BOB_RADIUS);
    private final Sphere pivot = new Sphere(PIVOT_R);
    private final Box forceShaft = new Box(1, 5, 5);
    private final Box forceHead = new Box(1, 9, 9);
    private final Cylinder[] wheels = new Cylinder[4];

    private final Rotate rodRotate = new Rotate(0, Rotate.Z_AXIS);

    // ── HUD ──────────────────────────────────────────────────────────────────
    private final Text hudX = hudText("#00D4FF");
    private final Text hudTh = hudText("#FFB020");
    private final Text hudF = hudText("#00E5A0");
    private final Text hudHint = hudHintText();

    private final SubScene subScene;

    // ─────────────────────────────────────────────────────────────────────────
    public Pendulum3DView(double width, double height) {
        double rodLen = 0.5 * 2 * UNIT;

        // ── Cámara dentro de un pivot compuesto ──────────────────────────────
        PerspectiveCamera camera = new PerspectiveCamera(true);
        camera.setNearClip(0.1);
        camera.setFarClip(15000);
        camera.setFieldOfView(45);

        // cameraPivot: rotAzimuth → rotElevation → panTranslate → camTranslate(zoom)
        Group cameraPivot = new Group();
        cameraPivot.getTransforms().addAll(panTranslate, rotAzimuth, rotElevation);
        camera.getTransforms().add(camTranslate);
        cameraPivot.getChildren().add(camera);

        // ── Suelo / grid ─────────────────────────────────────────────────────
        Box floor = new Box(RAIL_LEN + 60, 2, 280);
        floor.setTranslateY(CART_H / 2.0 + 22 + 2 + 1 + 20); // debajo del rail
        floor.setMaterial(matFloor);

        // ── Rails (par de rieles I-beam) ──────────────────────────────────────
        Group rails = buildRails();

        // ── Carro ─────────────────────────────────────────────────────────────
        cart.setMaterial(matCart);

        // ── Ruedas (cilindros) ────────────────────────────────────────────────
        Group wheelGroup = buildWheels();

        // ── Varilla ───────────────────────────────────────────────────────────
        rod = new Cylinder(ROD_RADIUS, rodLen);
        rod.setMaterial(matRod);
        rod.setTranslateY(-rodLen / 2.0);
        rodRotate.setPivotY(rodLen / 2.0);
        rod.getTransforms().add(rodRotate);

        // ── Bob ───────────────────────────────────────────────────────────────
        bob.setMaterial(matBob);

        // ── Pivote ────────────────────────────────────────────────────────────
        pivot.setMaterial(matPivot);

        // ── Flecha de fuerza (shaft + head) ──────────────────────────────────
        forceShaft.setMaterial(matForceP);
        forceHead.setMaterial(matForceP);
        forceShaft.setTranslateY(CART_H / 2.0 + 4);
        forceHead.setTranslateY(CART_H / 2.0 + 4);

        // ── Límites laterales ─────────────────────────────────────────────────
        Box limL = limitPost(-200);
        Box limR = limitPost(200);

        // ── Grupo raíz ────────────────────────────────────────────────────────
        Group root3D = new Group(
                floor, rails,
                cart, wheelGroup,
                rod, bob, pivot,
                forceShaft, forceHead,
                limL, limR,
                cameraPivot);

        // ── Iluminación ───────────────────────────────────────────────────────
        AmbientLight ambient = new AmbientLight(Color.color(0.28, 0.28, 0.32));

        PointLight keyLight = new PointLight(Color.color(0.9, 0.93, 1.0));
        keyLight.setTranslateX(150);
        keyLight.setTranslateY(-400);
        keyLight.setTranslateZ(-350);

        PointLight fillLight = new PointLight(Color.color(0.15, 0.20, 0.30));
        fillLight.setTranslateX(-250);
        fillLight.setTranslateY(-100);
        fillLight.setTranslateZ(200);

        root3D.getChildren().addAll(ambient, keyLight, fillLight);

        // ── SubScene ──────────────────────────────────────────────────────────
        subScene = new SubScene(root3D, width, height, true, SceneAntialiasing.BALANCED);
        subScene.setFill(Color.web("#080A0E"));
        subScene.setCamera(camera);

        // ── HUD 2D ────────────────────────────────────────────────────────────
        Pane hud = new Pane();
        hud.setPickOnBounds(false);
        hudX.setLayoutX(10);
        hudX.setLayoutY(20);
        hudTh.setLayoutX(10);
        hudTh.setLayoutY(36);
        hudF.setLayoutX(10);
        hudF.setLayoutY(52);
        hudHint.setLayoutX(10);
        hudHint.layoutYProperty().bind(heightProperty().subtract(10));
        hud.getChildren().addAll(hudX, hudTh, hudF, hudHint);

        getChildren().addAll(subScene, hud);

        subScene.widthProperty().bind(widthProperty());
        subScene.heightProperty().bind(heightProperty());

        // ── Interacción de cámara ─────────────────────────────────────────────
        installCameraControls();
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Controles de cámara
    // ─────────────────────────────────────────────────────────────────────────
    private void installCameraControls() {
        subScene.setOnMousePressed(e -> {
            dragStartX = e.getSceneX();
            dragStartY = e.getSceneY();
        });

        subScene.setOnMouseDragged(e -> {
            double dx = e.getSceneX() - dragStartX;
            double dy = e.getSceneY() - dragStartY;
            dragStartX = e.getSceneX();
            dragStartY = e.getSceneY();

            if (e.getButton() == MouseButton.PRIMARY) {
                // Órbita
                rotAzimuth.setAngle(rotAzimuth.getAngle() + dx * 0.4);
                double newEl = rotElevation.getAngle() + dy * 0.4;
                rotElevation.setAngle(Math.max(-85, Math.min(5, newEl)));
            } else if (e.getButton() == MouseButton.SECONDARY) {
                // Paneo
                panTranslate.setX(panTranslate.getX() + dx * 0.8);
                panTranslate.setY(panTranslate.getY() + dy * 0.8);
            }
        });

        subScene.setOnScroll((ScrollEvent e) -> {
            double delta = e.getDeltaY();
            double newZ = camTranslate.getZ() + delta * 1.2;
            camTranslate.setZ(Math.max(-2500, Math.min(-80, newZ)));
        });

        subScene.setOnMouseClicked((MouseEvent e) -> {
            if (e.getClickCount() == 2) {
                resetCamera();
            }
        });
    }

    private void resetCamera() {
        rotAzimuth.setAngle(DEFAULT_AZIMUTH);
        rotElevation.setAngle(DEFAULT_ELEVATION);
        camTranslate.setZ(DEFAULT_ZOOM);
        panTranslate.setX(0);
        panTranslate.setY(0);
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Actualización de la simulación
    // ─────────────────────────────────────────────────────────────────────────
    public void update(PendulumPhysics phys, double fOut) {
        double L = phys.l * 2 * UNIT;
        double cartX = phys.x * UNIT;

        // Carro
        cart.setTranslateX(cartX);

        // Ruedas
        for (Cylinder w : wheels)
            w.setTranslateX(cartX);

        // Posición punta varilla
        double bx = cartX + Math.sin(phys.theta) * L;
        double by = -Math.cos(phys.theta) * L;

        // Varilla — el cilindro está centrado en Y=0, su base (fondo) queda en +L/2.
        // El Rotate tiene su pivote en esa base (setPivotY = L/2), y el translate
        // desplaza la base hasta Y=0 del mundo → siempre se necesita -L/2, NO 0.
        rodRotate.setAngle(Math.toDegrees(phys.theta));
        rod.setTranslateX(cartX);
        rod.setTranslateY(-L / 2.0); // ← fix: mantiene el fondo del cilindro en el pivote

        // Bob — debe coincidir exactamente con la punta de la varilla
        bob.setTranslateX(bx);
        bob.setTranslateY(by);

        // Pivote
        pivot.setTranslateX(cartX);
        pivot.setTranslateY(0);

        // Flecha de fuerza
        double fMag = Math.max(3.0, Math.abs(fOut) / 25.0 * 60.0);
        double fDir = fOut >= 0 ? 1.0 : -1.0;
        boolean pos = fOut >= 0;
        double shaftW = Math.max(1, fMag - 8);
        double headX = cartX + fDir * (shaftW / 2.0 + 4);
        double shaftX = cartX + fDir * (shaftW / 2.0);

        forceShaft.setWidth(shaftW);
        forceShaft.setTranslateX(shaftX - fDir * shaftW / 2.0 + fDir * shaftW / 2.0);
        forceShaft.setTranslateX(cartX + fDir * shaftW / 2.0);
        forceHead.setWidth(8);
        forceHead.setTranslateX(cartX + fDir * (shaftW + 4));

        PhongMaterial fm = pos ? matForceP : matForceN;
        forceShaft.setMaterial(fm);
        forceHead.setMaterial(fm);

        // HUD
        hudX.setText(String.format("X  = %+.3f m", phys.x));
        hudTh.setText(String.format("θ  = %+.2f°", Math.toDegrees(phys.theta)));
        hudF.setText(String.format("F  = %+.2f N", fOut));
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Builders de sub-modelos
    // ─────────────────────────────────────────────────────────────────────────
    private Group buildRails() {
        Group g = new Group();
        double railY = CART_H / 2.0 + 11 + 2; // debajo del carro

        // Dos rieles paralelos (izq / der en Z)
        for (double rz : new double[] { -CART_D / 2.0 + 2, CART_D / 2.0 - 2 }) {
            // Alma del riel (parte vertical)
            Box web = new Box(RAIL_LEN, 18, 4);
            web.setTranslateY(railY);
            web.setTranslateZ(rz);
            web.setMaterial(matRail);

            // Patín inferior
            Box flange = new Box(RAIL_LEN, 4, 10);
            flange.setTranslateY(railY + 11);
            flange.setTranslateZ(rz);
            flange.setMaterial(matRail);

            g.getChildren().addAll(web, flange);
        }

        // Traviesas (cross-ties) cada 50px
        for (double tx = -RAIL_LEN / 2; tx <= RAIL_LEN / 2; tx += 50) {
            Box tie = new Box(6, 5, CART_D + 14);
            tie.setTranslateX(tx);
            tie.setTranslateY(railY + 13);
            tie.setMaterial(matTie);
            g.getChildren().add(tie);
        }
        return g;
    }

    private Group buildWheels() {
        Group g = new Group();
        double[] wx = { -CART_W / 2 + 6, CART_W / 2 - 6 };
        double[] wz = { -CART_D / 2 - WHEEL_THK / 2 - 1, CART_D / 2 + WHEEL_THK / 2 + 1 };
        double wy = CART_H / 2.0 + WHEEL_R - 1;
        int i = 0;
        for (double x : wx) {
            for (double z : wz) {
                Cylinder w = new Cylinder(WHEEL_R, WHEEL_THK);
                w.setMaterial(matWheel);
                // Rotar 90° en X para que el eje sea Z (el cilindro por defecto es vertical)
                w.getTransforms().add(new Rotate(90, Rotate.X_AXIS));
                w.setTranslateX(x);
                w.setTranslateY(wy);
                w.setTranslateZ(z);
                wheels[i++] = w;
                g.getChildren().add(w);
            }
        }
        return g;
    }

    private Box limitPost(double tx) {
        Box b = new Box(3, 130, 3);
        b.setTranslateX(tx);
        b.setTranslateY(-40);
        b.setMaterial(matLimit);
        return b;
    }

    // ─────────────────────────────────────────────────────────────────────────
    // Helpers de material y texto
    // ─────────────────────────────────────────────────────────────────────────
    private static PhongMaterial mat(String diffuse, String specular, double specPower) {
        PhongMaterial m = new PhongMaterial();
        m.setDiffuseColor(Color.web(diffuse));
        m.setSpecularColor(Color.web(specular));
        m.setSpecularPower(specPower);
        return m;
    }

    private static Text hudText(String hex) {
        Text t = new Text();
        t.setFill(Color.web(hex));
        t.setFont(Font.font("Courier New", FontWeight.BOLD, 11));
        return t;
    }

    private static Text hudHintText() {
        Text t = new Text("🖱  Drag: orbit  ·  Right-drag: pan  ·  Scroll: zoom  ·  Dbl-click: reset");
        t.setFill(Color.web("#3A4060"));
        t.setFont(Font.font("Courier New", 9));
        return t;
    }
}

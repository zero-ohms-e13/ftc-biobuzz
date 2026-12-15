package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y (pulgadas) y heading (radianes)
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas

import java.util.function.Supplier; // Para pedir la pose cada ciclo

// Decide A QUE PUNTO se apunta. Cada alianza tiene 2 puntos posibles; en cada ciclo se elige
// el mas cercano al robot. La torreta y el shooter leen de aqui, asi siempre usan el MISMO punto.
//
// Coordenadas de Pedro: origen en la esquina inferior izquierda, x a la derecha, y hacia arriba,
// pulgadas. Angulo 0 = mirando a +x, antihorario positivo (igual que Math.atan2).
//
// Distancia a cada punto (Pitagoras):
//   d = raiz( (puntoX - xRobot)^2 + (puntoY - yRobot)^2 )
//
// Margen de cambio (para que no brinque entre puntos cuando estan casi a la misma distancia):
//   si apunto al 1, cambio al 2 solo si   d2 < d1 - SWITCH_MARGIN_INCHES
//   si apunto al 2, cambio al 1 solo si   d1 < d2 - SWITCH_MARGIN_INCHES
//
// ===================== DISPARO EN MOVIMIENTO (SOTM) =====================
// Si el robot se mueve, la pelota sale con la velocidad del robot sumada. Para que caiga en el
// objetivo, apuntamos a un OBJETIVO VIRTUAL: el objetivo real "recorrido hacia atras" lo que el
// robot avanza mientras la pelota vuela.
//   1) Velocidad del robot: v = (pose ahora - pose anterior) / tiempo   (filtrada)
//   2) Tiempo de vuelo t con tiro parabolico (angulo de salida = el que pone el hood a esa distancia):
//        t = raiz( 2 * (d * tan(angulo) - altura) / g )      g = 386.09 in/s^2
//      Se multiplica por TOF_SCALE (calibracion) y se suma LATENCY_SEC (lo que tarda en salir).
//   3) Objetivo virtual:  xv = xObjetivo - vx * t    yv = yObjetivo - vy * t
//   4) Con el objetivo virtual se recalcula d y t (3 veces, cada vez mas exacto).
// La torreta usa el angulo hacia el objetivo VIRTUAL; el flywheel y el hood usan la distancia VIRTUAL,
// asi que AimTurretCommand, TrackGoalSpeedCommand y HoodTrackCommand no tienen que saber de SOTM.
// Es la misma idea que el codigo de DECODE (componentes paralela y perpendicular de la velocidad),
// pero con tablas medidas en lugar de la formula de velocidad del flywheel.
// OJO: el flywheel va arriba y el hood abajo -> la pelota sale con TOPSPIN y cae un poco mas rapido
// que el tiro ideal; por eso TOF_SCALE probablemente quede entre 0.8 y 0.95.
@Configurable
public class GoalSelectorSub extends SubsystemBase {

    public enum Alliance { RED, BLUE } // Las dos alianzas posibles

    // Puntos AZULES (pulgadas, sistema de Pedro). El rojo es el bien medido; el azul es su espejo.
    public static double BLUE_GOAL_1_X = 56.924, BLUE_GOAL_1_Y = 53.9683;
    public static double BLUE_GOAL_2_X = 56.924, BLUE_GOAL_2_Y = 91.1567;

    // Puntos ROJOS. Solo se usan si RED_MIRRORS_BLUE = false.
    public static double RED_GOAL_1_X = 84.576, RED_GOAL_1_Y = 53.9683;
    public static double RED_GOAL_2_X = 84.576, RED_GOAL_2_Y = 91.1567;

    public static boolean RED_MIRRORS_BLUE = false; // true: los rojos se calculan reflejando los azules
    public static double FIELD_SIZE = 141.5; // Tamano del campo en Pedro (pulgadas)

    public static double SWITCH_MARGIN_INCHES = 6; // Cuanto mas cerca debe estar el otro punto para cambiar

    // ---------- Disparo en movimiento (SOTM) ----------
    public static boolean SOTM_ENABLED = false;   // false hasta calibrar (TeleOpCalibracion, modo SOTM)
    public static boolean USE_HOOD_TABLE = true;  // true: el angulo de salida sale de la tabla del hood (HoodSub)
    public static double LAUNCH_ANGLE_DEG = 45;   // Solo si USE_HOOD_TABLE = false (hood fijo)
    public static double TARGET_HEIGHT_IN = 50;   // Altura del centro de la abertura de la CELL de arriba (MEDIRLA)
    public static double EXIT_HEIGHT_IN = 14;     // Altura de donde sale la pelota del shooter (MEDIRLA)
    public static double TOF_SCALE = 1.0;         // Ajuste fino del tiempo de vuelo (se calibra)
    public static double LATENCY_SEC = 0.05;      // Tiempo desde que se decide hasta que sale la pelota
    public static double FALLBACK_TOF_SEC = 0.6;  // Si la fisica no da resultado (tiro imposible)
    public static double VELOCITY_FILTER = 0.5;   // 0..1: mas bajo = velocidad mas suave pero mas lenta
    public static double MIN_SPEED_IN_PER_SEC = 2;// Menos que esto se toma como robot quieto (evita temblor)
    public static int SOTM_ITERATIONS = 3;        // Veces que se recalcula el objetivo virtual

    private static final double G_IN_PER_S2 = 386.09; // Gravedad en pulgadas/s^2

    private final Supplier<Pose> poseSupplier; // De aqui se lee la pose (drive::getPose)
    private Alliance alliance; // Alianza actual

    private boolean hasGoal = false; // false hasta que llega la primera pose
    private int currentGoal = 1; // Punto elegido: 1 o 2
    private double goalX = 0, goalY = 0; // Coordenadas del punto elegido (REAL)

    // Lo que leen la torreta y el shooter (virtual si SOTM esta activo, real si no)
    private double distanceInches = 0;
    private double fieldAngleDegrees = 0;

    // Datos reales y de SOTM (telemetria y calibracion)
    private double realDistanceInches = 0, realFieldAngleDegrees = 0;
    private double virtualX = 0, virtualY = 0, timeOfFlightSec = 0;

    // Velocidad estimada del robot (pulgadas/s, marco del campo)
    private double vx = 0, vy = 0;
    private double lastX = 0, lastY = 0;
    private long lastTimeNs = 0;
    private boolean hasLastPose = false;

    public GoalSelectorSub(Supplier<Pose> poseSupplier, Alliance alliance) {
        this.poseSupplier = poseSupplier;
        this.alliance = alliance;
    }

    @Override
    public void periodic() {
        Pose pose = poseSupplier.get();
        if (pose == null) return; // Sin pose: se queda con el ultimo punto

        double rx = pose.x(), ry = pose.y();
        updateVelocity(rx, ry);

        // 1) Los dos puntos de MI alianza (se leen cada ciclo para que el panel aplique en vivo)
        double g1x, g1y, g2x, g2y;
        if (alliance == Alliance.RED) {
            if (RED_MIRRORS_BLUE) { // Espejo sobre el centro del campo
                g1x = FIELD_SIZE - BLUE_GOAL_1_X;  g1y = BLUE_GOAL_1_Y;
                g2x = FIELD_SIZE - BLUE_GOAL_2_X;  g2y = BLUE_GOAL_2_Y;
            } else { // Puntos rojos medidos a mano
                g1x = RED_GOAL_1_X;  g1y = RED_GOAL_1_Y;
                g2x = RED_GOAL_2_X;  g2y = RED_GOAL_2_Y;
            }
        } else {
            g1x = BLUE_GOAL_1_X; g1y = BLUE_GOAL_1_Y;
            g2x = BLUE_GOAL_2_X; g2y = BLUE_GOAL_2_Y;
        }

        // 2) Distancia REAL del robot a cada punto (el selector usa siempre la real)
        double d1 = Math.hypot(g1x - rx, g1y - ry);
        double d2 = Math.hypot(g2x - rx, g2y - ry);

        // 3) Elegir punto
        if (!hasGoal) { // Primera vez: simplemente el mas cercano
            currentGoal = (d1 <= d2) ? 1 : 2;
            hasGoal = true;
        } else if (currentGoal == 1 && d2 < d1 - SWITCH_MARGIN_INCHES) {
            currentGoal = 2; // El 2 esta claramente mas cerca
        } else if (currentGoal == 2 && d1 < d2 - SWITCH_MARGIN_INCHES) {
            currentGoal = 1; // El 1 esta claramente mas cerca
        }

        // 4) Datos REALES del punto elegido
        goalX = (currentGoal == 1) ? g1x : g2x;
        goalY = (currentGoal == 1) ? g1y : g2y;
        realDistanceInches = (currentGoal == 1) ? d1 : d2;
        realFieldAngleDegrees = Math.toDegrees(Math.atan2(goalY - ry, goalX - rx)); // atan2(dy, dx)

        // 5) Objetivo VIRTUAL (disparo en movimiento)
        virtualX = goalX;
        virtualY = goalY;
        double d = realDistanceInches;
        timeOfFlightSec = timeOfFlight(d);
        if (SOTM_ENABLED) {
            for (int i = 0; i < SOTM_ITERATIONS; i++) {
                virtualX = goalX - vx * timeOfFlightSec; // El objetivo "se recorre" al reves de la velocidad
                virtualY = goalY - vy * timeOfFlightSec;
                d = Math.hypot(virtualX - rx, virtualY - ry);
                timeOfFlightSec = timeOfFlight(d); // Nueva distancia -> nuevo tiempo de vuelo
            }
        }

        // 6) Lo que leen la torreta y el shooter
        distanceInches = Math.hypot(virtualX - rx, virtualY - ry);
        fieldAngleDegrees = Math.toDegrees(Math.atan2(virtualY - ry, virtualX - rx));
    }

    // Velocidad = cambio de posicion / tiempo, con filtro para que no tiemble
    private void updateVelocity(double x, double y) {
        long now = System.nanoTime();
        if (hasLastPose) {
            double dt = (now - lastTimeNs) / 1e9;
            if (dt > 1e-3 && dt < 0.5) { // Ignora ciclos raros (pausas largas)
                double rawVx = (x - lastX) / dt;
                double rawVy = (y - lastY) / dt;
                vx = VELOCITY_FILTER * rawVx + (1 - VELOCITY_FILTER) * vx;
                vy = VELOCITY_FILTER * rawVy + (1 - VELOCITY_FILTER) * vy;
                if (Math.hypot(vx, vy) < MIN_SPEED_IN_PER_SEC) { vx = 0; vy = 0; }
            }
        }
        lastX = x; lastY = y; lastTimeNs = now; hasLastPose = true;
    }

    // Tiempo de vuelo de un tiro parabolico:
    //   t = raiz( 2 * (d * tan(angulo) - altura) / g ) * TOF_SCALE + LATENCY_SEC
    public static double timeOfFlight(double horizontalDistanceIn) {
        double angleDeg = USE_HOOD_TABLE ? HoodSub.launchAngleFor(horizontalDistanceIn) : LAUNCH_ANGLE_DEG;
        double theta = Math.toRadians(angleDeg);
        double h = TARGET_HEIGHT_IN - EXIT_HEIGHT_IN;
        double inside = horizontalDistanceIn * Math.tan(theta) - h;
        double t = (inside > 0) ? Math.sqrt(2 * inside / G_IN_PER_S2) : FALLBACK_TOF_SEC;
        return t * TOF_SCALE + LATENCY_SEC;
    }

    // Cambiar alianza (p. ej. si algun dia la eliges con un boton). Vuelve a elegir desde cero.
    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
        hasGoal = false;
    }

    public boolean hasGoal() { return hasGoal; }
    public Alliance getAlliance() { return alliance; }
    public int getCurrentGoal() { return currentGoal; }
    public double getGoalX() { return goalX; }
    public double getGoalY() { return goalY; }
    public double getDistanceInches() { return distanceInches; }       // Virtual si SOTM esta activo
    public double getFieldAngleDegrees() { return fieldAngleDegrees; } // Virtual si SOTM esta activo

    // ---------- Telemetria / calibracion ----------
    public double getRealDistanceInches() { return realDistanceInches; }
    public double getRealFieldAngleDegrees() { return realFieldAngleDegrees; }
    public double getVirtualX() { return virtualX; }
    public double getVirtualY() { return virtualY; }
    public double getTimeOfFlightSec() { return timeOfFlightSec; }
    public double getVx() { return vx; }
    public double getVy() { return vy; }
    public double getSpeed() { return Math.hypot(vx, vy); }
    public double getLeadAngleDegrees() { // Cuanto se adelanta la torreta por el movimiento
        double diff = fieldAngleDegrees - realFieldAngleDegrees;
        while (diff > 180) diff -= 360;
        while (diff < -180) diff += 360;
        return diff;
    }
}
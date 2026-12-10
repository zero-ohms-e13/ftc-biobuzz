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
// Ejemplo con margen 6: d1 = 50, d2 = 46 -> sigue en el 1 (solo esta 4 in mas cerca).
//                       d1 = 50, d2 = 20 -> cambia al 2.
//
// Espejo (RED_MIRRORS_BLUE = true): solo se miden los puntos AZULES y los rojos se calculan:
//   x_rojo = FIELD_SIZE - x_azul,   y_rojo = y_azul
// Usarlo SOLO si el campo de la temporada es simetrico en espejo izquierda-derecha.
@Configurable
public class GoalSelectorSub extends SubsystemBase {

    public enum Alliance { RED, BLUE } // Las dos alianzas posibles

    // Puntos AZULES (pulgadas, sistema de Pedro). VALORES DE EJEMPLO: midelos en el campo.
    public static double BLUE_GOAL_1_X = 57.5154, BLUE_GOAL_1_Y = 53.9683;
    public static double BLUE_GOAL_2_X = 57.5154, BLUE_GOAL_2_Y = 91.1567;

    // Puntos ROJOS. Solo se usan si RED_MIRRORS_BLUE = false. VALORES DE EJEMPLO.
    public static double RED_GOAL_1_X = 84.576, RED_GOAL_1_Y = 53.9683;
    public static double RED_GOAL_2_X = 84.576, RED_GOAL_2_Y = 91.1567;

    public static boolean RED_MIRRORS_BLUE = false; // true: los rojos se calculan reflejando los azules
    public static double FIELD_SIZE = 141.5; // Tamano del campo en Pedro (pulgadas)

    public static double SWITCH_MARGIN_INCHES = 6; // Cuanto mas cerca debe estar el otro punto para cambiar

    private final Supplier<Pose> poseSupplier; // De aqui se lee la pose (drive::getPose)
    private Alliance alliance; // Alianza actual

    private boolean hasGoal = false; // false hasta que llega la primera pose
    private int currentGoal = 1; // Punto elegido: 1 o 2
    private double goalX = 0, goalY = 0; // Coordenadas del punto elegido
    private double distanceInches = 0; // Distancia al punto elegido
    private double fieldAngleDegrees = 0; // Angulo del campo hacia el punto elegido (0 = mirando a +X)

    public GoalSelectorSub(Supplier<Pose> poseSupplier, Alliance alliance) {
        this.poseSupplier = poseSupplier;
        this.alliance = alliance;
    }

    @Override
    public void periodic() {
        Pose pose = poseSupplier.get();
        if (pose == null) return; // Sin pose: se queda con el ultimo punto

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

        // 2) Distancia del robot a cada punto
        double d1 = Math.hypot(g1x - pose.x(), g1y - pose.y());
        double d2 = Math.hypot(g2x - pose.x(), g2y - pose.y());

        // 3) Elegir punto
        if (!hasGoal) { // Primera vez: simplemente el mas cercano
            currentGoal = (d1 <= d2) ? 1 : 2;
            hasGoal = true;
        } else if (currentGoal == 1 && d2 < d1 - SWITCH_MARGIN_INCHES) {
            currentGoal = 2; // El 2 esta claramente mas cerca
        } else if (currentGoal == 2 && d1 < d2 - SWITCH_MARGIN_INCHES) {
            currentGoal = 1; // El 1 esta claramente mas cerca
        }

        // 4) Guardar datos del punto elegido
        goalX = (currentGoal == 1) ? g1x : g2x;
        goalY = (currentGoal == 1) ? g1y : g2y;
        distanceInches = (currentGoal == 1) ? d1 : d2;
        fieldAngleDegrees = Math.toDegrees(Math.atan2(goalY - pose.y(), goalX - pose.x())); // atan2(dy, dx)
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
    public double getDistanceInches() { return distanceInches; }
    public double getFieldAngleDegrees() { return fieldAngleDegrees; }
}
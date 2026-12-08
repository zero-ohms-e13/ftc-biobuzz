package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y, heading
import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos
import com.seattlesolvers.solverslib.util.MathUtils; // normalizeDegrees

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Punto elegido (rojo/azul, cercano)
import org.firstinspires.ftc.teamcode.Subsistemas.TurretSub; // Subsistema de la torreta

import java.util.function.Supplier; // Para pedir la pose cada ciclo

// Apunta la torreta al punto que eligio GoalSelectorSub. DEFAULT COMMAND de la torreta.
//   Paso 1: anguloCampo = atan2(dy, dx) hacia el punto (lo calcula GoalSelectorSub)
//   Paso 2: relativo = anguloCampo - headingRobot + offsetManual, normalizado a [-180, 180]
//   Paso 3: la torreta aplica invertDirection, los topes y elige la vuelta mas corta
//
// OJO: NO se pide GoalSelectorSub con addRequirements. Solo se LEE. Si este comando y
// TrackGoalSpeedCommand lo pidieran, se interrumpirian entre ellos.
@Configurable
public class AimTurretCommand extends CommandBase {

    public static double manualAimOffsetDegrees = 0; // Correccion de punteria (D-pad)

    private final TurretSub turret;
    private final GoalSelectorSub goals;
    private final Supplier<Pose> poseSupplier;

    public AimTurretCommand(TurretSub turret, GoalSelectorSub goals, Supplier<Pose> poseSupplier) {
        this.turret = turret;
        this.goals = goals;
        this.poseSupplier = poseSupplier;
        addRequirements(turret); // Solo la torreta
    }

    @Override
    public void execute() {
        Pose pose = poseSupplier.get();
        if (pose == null || !goals.hasGoal()) return; // Sin datos: la torreta se queda con el ultimo angulo

        double robotHeading = Math.toDegrees(pose.heading()); // Pedro da radianes
        double relative = MathUtils.normalizeDegrees(                       // Paso 2
                goals.getFieldAngleDegrees() - robotHeading + manualAimOffsetDegrees,
                false); // false -> resultado entre -180 y +180 grados

        turret.aimRobotRelative(relative); // Paso 3
    }
}
package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y, heading
import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos
import com.seattlesolvers.solverslib.util.MathUtils; // normalizeDegrees

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Angulo hacia el objetivo (real o virtual)
import org.firstinspires.ftc.teamcode.Subsistemas.TurretSub; // Subsistema de la torreta

import java.util.function.Supplier; // Para pedir la pose cada ciclo

// Apunta la torreta al objetivo usando la odometria. DEFAULT COMMAND de la torreta.
//   Paso 1: anguloCampo = el que calcula GoalSelectorSub (atan2 hacia el objetivo; virtual si SOTM esta activo)
//   Paso 2: relativo = anguloCampo - headingRobot + offsetManual, normalizado a [-180, 180]
//   Paso 3: la torreta se encarga de invertDirection, de los topes y de elegir la vuelta mas corta
@Configurable
public class AimTurretCommand extends CommandBase {

    public static double manualAimOffsetDegrees = 0; // Correccion de punteria (driver 2, D-pad izq/der)

    private final TurretSub turret;
    private final GoalSelectorSub goals;
    private final Supplier<Pose> poseSupplier;

    public AimTurretCommand(TurretSub turret, GoalSelectorSub goals, Supplier<Pose> poseSupplier) {
        this.turret = turret;
        this.goals = goals;
        this.poseSupplier = poseSupplier;
        addRequirements(turret); // Solo la torreta (GoalSelectorSub lo leen varios comandos)
    }

    @Override
    public void execute() {
        Pose pose = poseSupplier.get();
        if (pose == null || !goals.hasGoal()) return; // Sin pose u objetivo: se queda con el ultimo angulo

        double fieldAngle = goals.getFieldAngleDegrees(); // Paso 1
        double robotHeading = Math.toDegrees(pose.heading()); // Pedro da radianes
        double relative = MathUtils.normalizeDegrees(fieldAngle - robotHeading + manualAimOffsetDegrees, false); // Paso 2

        turret.aimRobotRelative(relative); // Paso 3
    }
}
package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Punto elegido (rojo/azul, cercano)
import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub; // Subsistema del shooter

// Velocidad del shooter segun la distancia al punto elegido. DEFAULT COMMAND del shooter.
//   distanciaCm = distanciaPulgadas * 2.54 + distanceOffsetCm
// No enciende ni apaga el shooter: solo decide QUE velocidad usar cuando este encendido.
// Tampoco pide GoalSelectorSub (solo lo lee).
@Configurable
public class TrackGoalSpeedCommand extends CommandBase {

    public static double CM_PER_INCH = 2.54;
    public static double distanceOffsetCm = 0.0; // Correccion de medicion

    // MODO CALIBRACION: con MANUAL_SPEED = true se ignora la tabla y se usa MANUAL_TICKS_PER_SEC
    public static boolean MANUAL_SPEED = false;
    public static double MANUAL_TICKS_PER_SEC = 1000;

    private final LauncherSub launcher;
    private final GoalSelectorSub goals;

    public TrackGoalSpeedCommand(LauncherSub launcher, GoalSelectorSub goals) {
        this.launcher = launcher;
        this.goals = goals;
        addRequirements(launcher); // Solo el shooter
    }

    @Override
    public void execute() {
        if (!goals.hasGoal()) return; // Sin punto todavia: conserva la ultima velocidad
        double distanceCm = goals.getDistanceInches() * CM_PER_INCH + distanceOffsetCm;
        if (MANUAL_SPEED) {
            launcher.setManualTarget(MANUAL_TICKS_PER_SEC, distanceCm); // Calibracion
        } else {
            launcher.setTargetFromDistanceCm(distanceCm); // Normal: desde la tabla
        }
    }
}
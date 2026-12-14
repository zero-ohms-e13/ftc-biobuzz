package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Elige el objetivo y calcula la distancia
import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub; // Subsistema del shooter

// Actualiza la velocidad objetivo del shooter segun la distancia al objetivo. DEFAULT COMMAND del shooter.
//   distancia (pulgadas) = Pitagoras con la pose de Pedro (la calcula GoalSelectorSub) + distanceOffsetIn
// No enciende ni apaga el shooter: solo decide QUE velocidad usar cuando este encendido.
@Configurable
public class TrackGoalSpeedCommand extends CommandBase {

    public static double distanceOffsetIn = 0.0; // Correccion de medicion, en pulgadas

    // MODO CALIBRACION: con MANUAL_SPEED = true el shooter ignora la tabla y usa MANUAL_TICKS_PER_SEC.
    public static boolean MANUAL_SPEED = false;
    public static double MANUAL_TICKS_PER_SEC = 1000;

    private final LauncherSub launcher;
    private final GoalSelectorSub goals;

    public TrackGoalSpeedCommand(LauncherSub launcher, GoalSelectorSub goals) {
        this.launcher = launcher;
        this.goals = goals;
        addRequirements(launcher); // Solo el shooter (GoalSelectorSub lo pueden leer varios comandos)
    }

    @Override
    public void execute() {
        if (!goals.hasGoal()) return; // Sin objetivo todavia: conserva la ultima velocidad
        double distanceIn = goals.getDistanceInches() + distanceOffsetIn; // Ya viene en pulgadas de Pedro
        if (MANUAL_SPEED) {
            launcher.setManualTarget(MANUAL_TICKS_PER_SEC, distanceIn); // Calibracion: velocidad a mano
        } else {
            launcher.setTargetFromDistanceIn(distanceIn); // Normal: velocidad desde la tabla
        }
    }
}
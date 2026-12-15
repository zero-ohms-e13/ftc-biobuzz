package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Distancia al objetivo
import org.firstinspires.ftc.teamcode.Subsistemas.HoodSub; // Subsistema del hood

// Ajusta el angulo del hood segun la distancia al objetivo. DEFAULT COMMAND del hood.
// La distancia ya viene compensada por el disparo en movimiento (GoalSelectorSub), igual que
// la que usa el flywheel, asi que hood y velocidad siempre apuntan al mismo objetivo virtual.
@Configurable
public class HoodTrackCommand extends CommandBase {

    public static double angleOffsetDeg = 0.0; // Correccion fina (si todos los tiros salen altos o bajos)

    private final HoodSub hood;
    private final GoalSelectorSub goals;

    public HoodTrackCommand(HoodSub hood, GoalSelectorSub goals) {
        this.hood = hood;
        this.goals = goals;
        addRequirements(hood); // Solo el hood
    }

    @Override
    public void execute() {
        if (!goals.hasGoal()) return; // Sin objetivo todavia: se queda en el ultimo angulo
        hood.setLaunchAngleDeg(HoodSub.launchAngleFor(goals.getDistanceInches()) + angleOffsetDeg);
    }
}
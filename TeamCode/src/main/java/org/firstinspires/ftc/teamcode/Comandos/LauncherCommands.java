package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.seattlesolvers.solverslib.command.Command; // Interfaz de comando
import com.seattlesolvers.solverslib.command.InstantCommand; // Accion de una sola vez
import com.seattlesolvers.solverslib.command.WaitUntilCommand; // Espera hasta que algo sea verdadero

import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub; // Subsistema del shooter

// Fabrica de comandos cortos del shooter, armados con las piezas de SolversLib.
//
// Ojo con los requisitos: estos comandos NO piden LauncherSub con addRequirements. Si lo pidieran,
// interrumpirian a TrackGoalSpeedCommand (el default command) y el shooter dejaria de ajustar su
// velocidad con la distancia mientras corren. Solo cambian el estado encendido/apagado.
public final class LauncherCommands {

    private LauncherCommands() {} // Solo metodos estaticos

    // Alterna encendido/apagado (boton A en TeleOp)
    public static Command toggle(LauncherSub launcher) {
        return new InstantCommand(launcher::toggleShooter);
    }

    // Enciende y TERMINA cuando ya esta a la velocidad correcta. Para el autonomo:
    //   LauncherCommands.spinUpAndWait(launcher).withTimeout(1500)  -> nunca se queda esperando para siempre
    public static Command spinUpAndWait(LauncherSub launcher) {
        return new InstantCommand(launcher::startShooter)
                .andThen(new WaitUntilCommand(launcher::isReady));
    }

    // Regresa a idlePower
    public static Command stop(LauncherSub launcher) {
        return new InstantCommand(launcher::stopShooter);
    }
}
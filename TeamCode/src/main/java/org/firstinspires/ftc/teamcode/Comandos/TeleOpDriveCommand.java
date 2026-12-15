package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos de SolversLib

import org.firstinspires.ftc.teamcode.Subsistemas.DriveSub; // Subsistema del chasis

import java.util.function.DoubleSupplier; // Entrega un numero cuando se le pide (los sticks)

// Manejo con los sticks del driver 1 (ROBOT-CENTRIC, matematicas propias en DriveSub).
// Es el DEFAULT COMMAND del chasis: corre siempre que ningun otro comando use el chasis.
public class TeleOpDriveCommand extends CommandBase {

    private final DriveSub drive;
    private final DoubleSupplier forward, lateral, turn; // Se leen en cada ciclo, no una sola vez

    public TeleOpDriveCommand(DriveSub drive, DoubleSupplier forward, DoubleSupplier lateral, DoubleSupplier turn) {
        this.drive = drive;
        this.forward = forward;
        this.lateral = lateral;
        this.turn = turn;
        addRequirements(drive); // Este comando "ocupa" el chasis
    }

    @Override
    public void execute() { // Cada ciclo
        drive.driveRobotCentric(forward.getAsDouble(), lateral.getAsDouble(), turn.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        drive.stop(); // Si otro comando toma el chasis, se detiene
    }
}
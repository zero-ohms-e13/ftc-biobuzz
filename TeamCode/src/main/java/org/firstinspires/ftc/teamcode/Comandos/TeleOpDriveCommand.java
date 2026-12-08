package org.firstinspires.ftc.teamcode.Comandos; // Carpeta donde vive este archivo

import com.seattlesolvers.solverslib.command.CommandBase; // Base de comandos de SolversLib

import org.firstinspires.ftc.teamcode.Subsistemas.DriveSub; // Subsistema del chasis

import java.util.function.BooleanSupplier; // Entrega un true/false cuando se le pide
import java.util.function.DoubleSupplier; // Entrega un numero cuando se le pide (los sticks)

// Comando de manejo con los sticks. Se usa como DEFAULT COMMAND del chasis:
// corre siempre que ningun otro comando este usando el chasis.
// Si en TeleOp se agenda un comando de Pedro (p. ej. ir solo a una posicion), este se interrumpe
// automaticamente porque ambos piden DriveSub, y vuelve solo cuando el otro termina.
public class TeleOpDriveCommand extends CommandBase {

    private final DriveSub drive;
    private final DoubleSupplier forward, lateral, turn; // Se leen en cada ciclo, no una sola vez
    private final BooleanSupplier fieldCentric;

    public TeleOpDriveCommand(DriveSub drive, DoubleSupplier forward, DoubleSupplier lateral,
                              DoubleSupplier turn, BooleanSupplier fieldCentric) {
        this.drive = drive;
        this.forward = forward;
        this.lateral = lateral;
        this.turn = turn;
        this.fieldCentric = fieldCentric;
        addRequirements(drive); // Este comando "ocupa" el chasis
    }

    @Override
    public void execute() { // Cada ciclo
        if (fieldCentric.getAsBoolean()) {
            drive.driveFieldCentric(forward.getAsDouble(), lateral.getAsDouble(), turn.getAsDouble());
        } else {
            drive.driveRobotCentric(forward.getAsDouble(), lateral.getAsDouble(), turn.getAsDouble());
        }
    }
    // isFinished() no se sobreescribe: por defecto es false, el comando nunca termina solo
}
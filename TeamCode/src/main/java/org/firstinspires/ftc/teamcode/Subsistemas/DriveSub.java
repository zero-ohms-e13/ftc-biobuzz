package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.pedropathing.follower.Follower; // Follower de Pedro: odometria + conduccion
import com.pedropathing.follower.ManualDrive; // Ayuda de Pedro para field-centric
import com.pedropathing.math.Pose; // x, y, heading
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas de SolversLib

// Subsistema del chasis. Envuelve al Follower de Pedro para que el scheduler lo maneje como
// cualquier otro subsistema:
//   - periodic() llama follower.update() en CADA ciclo (Pedro lo exige, tambien en TeleOp).
//   - Los comandos que manejan el chasis piden este subsistema con addRequirements(),
//     asi nunca hay dos comandos mandando potencia a las ruedas al mismo tiempo.
//
// IMPORTANTE: crear este subsistema ANTES que los demas. El scheduler corre los periodic()
// en el orden en que se registraron, y asi la pose ya esta actualizada cuando los demas la leen.
public class DriveSub extends SubsystemBase { // El constructor de SubsystemBase lo registra solo

    private final Follower follower; // El follower ya configurado con Constants

    public DriveSub(Follower follower) {
        this.follower = follower; // Se recibe ya creado (asi el auto y el TeleOp pueden crearlo igual)
    }

    @Override
    public void periodic() {
        follower.update(); // Odometria + aplica la ultima potencia pedida con manual() o la ruta activa
    }

    // Robot-centric. Convencion de Pedro: +adelante, +izquierda, +giro antihorario
    public void driveRobotCentric(double forward, double lateral, double turn) {
        follower.manual(forward, lateral, turn);
    }

    // Field-centric: depende de que la odometria este bien tuneada
    public void driveFieldCentric(double forward, double lateral, double turn) {
        follower.manual(ManualDrive.fieldCentric(forward, lateral, turn, follower.pose().heading()));
    }

    public Pose getPose() { return follower.pose(); } // Pose actual (se usa como Supplier<Pose>: drive::getPose)
    public void setPose(Pose pose) { follower.setPose(pose); } // Reubicar al robot (esquina conocida, camara)
    public Follower getFollower() { return follower; } // Para comandos de Pedro (FollowPathCommand, etc.)
}
package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables editables desde Panels
import com.pedropathing.follower.Follower; // Follower de Pedro (AQUI SOLO SE USA PARA LA POSE)
import com.pedropathing.math.Pose; // x, y (pulgadas), heading (radianes)
import com.qualcomm.robotcore.hardware.HardwareMap; // Para buscar los motores
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas
import com.seattlesolvers.solverslib.hardware.motors.Motor; // RunMode y ZeroPowerBehavior
import com.seattlesolvers.solverslib.hardware.motors.MotorEx; // Motor mejorado

// Chasis mecanum ROBOT-CENTRIC con MATEMATICAS PROPIAS. Pedro Pathing SOLO actualiza la pose (odometria):
// nunca le pedimos que maneje (no se llama follower.manual() ni se siguen rutas en TeleOp),
// asi que se queda sin mandar potencia y los motores los controlamos nosotros.
//
// Convencion (la de Pedro): adelante +, izquierda +, giro antihorario +.
//
// Cinematica mecanum (robot-centric):
//      frontLeft  = adelante - izquierda - giro
//      backLeft   = adelante + izquierda - giro
//      frontRight = adelante + izquierda + giro
//      backRight  = adelante - izquierda + giro
// Si alguna pasa de 1, todas se dividen entre la mayor (normalizacion) para no perder la direccion.
// Al soltar los sticks los motores frenan (BRAKE).
//
// IMPORTANTE: crear este subsistema ANTES que la torreta y el shooter, para que la pose este al dia
// cuando ellos la leen en el mismo ciclo.
@Configurable
public class DriveSub extends SubsystemBase {

    // Nombres de los motores en la configuracion del Driver Station (los mismos que usa Pedro)
    public static String FL_NAME = "frontLeft", BL_NAME = "backLeft", FR_NAME = "frontRight", BR_NAME = "backRight";
    public static boolean INVERT_LEFT = true;    // Normalmente el lado izquierdo va invertido
    public static boolean INVERT_RIGHT = false;

    public static double STRAFE_FACTOR = 1.1;    // Las mecanum avanzan menos de lado; esto lo compensa
    public static double MAX_POWER = 1.0;        // Limite de potencia del chasis

    private final Follower follower;             // Solo para la pose
    private final MotorEx fl, bl, fr, br;

    public DriveSub(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;
        fl = motor(hardwareMap, FL_NAME, INVERT_LEFT);
        bl = motor(hardwareMap, BL_NAME, INVERT_LEFT);
        fr = motor(hardwareMap, FR_NAME, INVERT_RIGHT);
        br = motor(hardwareMap, BR_NAME, INVERT_RIGHT);
    }

    private static MotorEx motor(HardwareMap hm, String name, boolean inverted) {
        MotorEx m = new MotorEx(hm, name);
        m.setRunMode(Motor.RunMode.RawPower);                  // Potencia directa
        m.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE); // Frena al soltar
        m.setInverted(inverted);
        m.setCachingTolerance(0.01);                           // Solo escribe si cambia mas de 0.01
        return m;
    }

    @Override
    public void periodic() {
        follower.update(); // SOLO odometria: como nunca le pedimos manejar, Pedro no manda potencia
    }

    // Robot-centric: adelante, izquierda y giro antihorario (de -1 a 1)
    public void driveRobotCentric(double forward, double lateral, double turn) {
        lateral *= STRAFE_FACTOR;
        double pFL = forward - lateral - turn;
        double pBL = forward + lateral - turn;
        double pFR = forward + lateral + turn;
        double pBR = forward - lateral + turn;

        // Normalizacion: si alguna potencia pasa de 1, todas se reducen en la misma proporcion
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(pFL), Math.abs(pBL)),
                Math.max(Math.abs(pFR), Math.abs(pBR))));
        double k = MAX_POWER / max;
        fl.set(pFL * k);
        bl.set(pBL * k);
        fr.set(pFR * k);
        br.set(pBR * k);
    }

    public void stop() { driveRobotCentric(0, 0, 0); }

    // ---------- Pose (de Pedro) ----------
    public Pose getPose() { return follower.pose(); }          // Se usa como Supplier<Pose>: drive::getPose
    public void setPose(Pose pose) { follower.setPose(pose); }
    public Follower getFollower() { return follower; }         // Para el autonomo (ahi Pedro SI maneja)
}
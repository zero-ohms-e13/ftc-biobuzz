package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.qualcomm.robotcore.hardware.HardwareMap; // Para buscar el servo
import com.qualcomm.robotcore.hardware.Servo; // Servo del hood (posicion de 0 a 1)
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas
import com.seattlesolvers.solverslib.util.InterpLUT; // Tabla con interpolacion
import com.seattlesolvers.solverslib.util.MathUtils; // clamp

// Hood (debajo de la pelota; el flywheel va arriba para que la pelota salga sin backspin).
// Solo sabe ponerse en un ANGULO DE SALIDA de la pelota; el angulo lo decide un COMANDO
// (HoodTrackCommand en TeleOp, o setLaunchAngleDeg() en el autonomo).
//
// Todo se maneja en "angulo de salida": el angulo (contra el piso) con el que sale la pelota.
// El servo no entiende grados, entiende posiciones de 0 a 1. La conversion es una recta:
//   posicionServo = SERVO_PER_DEG * angulo + SERVO_OFFSET
// SERVO_PER_DEG y SERVO_OFFSET se calibran con 2 mediciones (modo HOOD de TeleOpCalibracion):
//   SERVO_PER_DEG = (p2 - p1) / (a2 - a1)      SERVO_OFFSET = p1 - SERVO_PER_DEG * a1
//
// Tabla distancia (pulgadas) -> angulo de salida (grados): se llena con el modo TIRO de
// TeleOpCalibracion, junto con la tabla de velocidades del flywheel (LauncherSub).
@Configurable
public class HoodSub extends SubsystemBase {

    // Igual que en el codigo de DECODE: posicion (0 a 1) = pendiente * grados + offset.
    // Servo goBILDA Speed con el rango normal del Control Hub (0 a 1). Valores iniciales aproximados:
    // CALIBRAR en el modo HOOD de TeleOpCalibracion.
    public static double SERVO_PER_DEG = 0.0037; // Cuanto cambia la posicion del servo por grado (CALIBRAR)
    public static double SERVO_OFFSET = 0.33;    // Posicion del servo cuando el angulo seria 0 (CALIBRAR)
    public static double MIN_ANGLE_DEG = 30;     // Angulo de salida minimo fisico (MEDIR)
    public static double MAX_ANGLE_DEG = 60;     // Angulo de salida maximo fisico (MEDIR)
    public static double SERVO_MIN_POS = 0.0;    // Limites de seguridad del servo (para no forzarlo)
    public static double SERVO_MAX_POS = 1.0;
    public static boolean INVERTED = false;      // true si el servo esta montado al reves

    // Modos de prueba (los usa TeleOpCalibracion)
    public static boolean RAW_TEST_MODE = false; // true = ignora todo y manda RAW_POSITION al servo
    public static double RAW_POSITION = 0.5;     // Posicion cruda 0..1 para calibrar la recta

    private final Servo hoodServo;
    private double angleDeg = 45;                 // Angulo de salida pedido
    private double servoPosition = -1;            // Ultima posicion escrita (-1 = ninguna todavia)

    public HoodSub(HardwareMap hardwareMap, String servoName) {
        hoodServo = hardwareMap.get(Servo.class, servoName); // Posicion normal de 0 a 1
        hoodServo.setDirection(INVERTED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
    }

    @Override
    public void periodic() {
        double pos;
        if (RAW_TEST_MODE) {
            pos = RAW_POSITION; // Calibracion de la recta: posicion directa
        } else {
            double a = MathUtils.clamp(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
            pos = SERVO_PER_DEG * a + SERVO_OFFSET; // grados -> posicion del servo
        }
        pos = MathUtils.clamp(pos, SERVO_MIN_POS, SERVO_MAX_POS);
        if (Math.abs(pos - servoPosition) > 0.001) { // Solo escribe si cambio (ahorra tiempo de ciclo)
            hoodServo.setPosition(pos);
            servoPosition = pos;
        }
    }

    // ---------- Lo que pueden pedir los comandos ----------
    public void setLaunchAngleDeg(double deg) { angleDeg = deg; }
    public void setFromDistanceIn(double distanceIn) { angleDeg = launchAngleFor(distanceIn); }

    // ---------- Tabla distancia (pulgadas) -> angulo de salida (grados) ----------
    // VALORES DE EJEMPLO: reemplazar con mediciones (modo TIRO de TeleOpCalibracion).
    // Reglas: distancias de menor a mayor, sin repetir, minimo 2 puntos.
    private static final InterpLUT ANGLE_TABLE = new InterpLUT();
    static {
        ANGLE_TABLE.add(40, 55);   // pulgadas, grados
        ANGLE_TABLE.add(60, 50);
        ANGLE_TABLE.add(80, 46);
        ANGLE_TABLE.add(100, 43);
        ANGLE_TABLE.add(120, 41);
        ANGLE_TABLE.add(138, 39);
        ANGLE_TABLE.createLUT(); // Se llama UNA vez, despues de agregar todos los puntos
    }
    private static final double TABLE_MIN_IN = 40;  // Igual a la primera distancia de la tabla
    private static final double TABLE_MAX_IN = 138; // Igual a la ultima distancia de la tabla

    // static: tambien lo usa GoalSelectorSub para calcular el tiempo de vuelo
    public static double launchAngleFor(double distanceIn) {
        return ANGLE_TABLE.get(MathUtils.clamp(distanceIn, TABLE_MIN_IN, TABLE_MAX_IN));
    }

    // ---------- Telemetria ----------
    public double getLaunchAngleDeg() { return MathUtils.clamp(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG); }
    public double getServoPosition() { return servoPosition; }
}
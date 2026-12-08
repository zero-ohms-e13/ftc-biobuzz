package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.qualcomm.robotcore.hardware.HardwareMap; // Para buscar los motores
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas
import com.seattlesolvers.solverslib.controller.PIDFController; // Controlador PIDF de SolversLib
import com.seattlesolvers.solverslib.hardware.motors.Motor; // RunMode y ZeroPowerBehavior
import com.seattlesolvers.solverslib.hardware.motors.MotorEx; // Motor mejorado
import com.seattlesolvers.solverslib.hardware.motors.MotorGroup; // Dos motores como uno
import com.seattlesolvers.solverslib.util.InterpLUT; // Tabla con interpolacion
import com.seattlesolvers.solverslib.util.MathUtils; // clamp

// Shooter con dos motores. Solo sabe mantener una velocidad; la velocidad objetivo se la da
// un COMANDO (TrackGoalSpeedCommand en TeleOp, o setTargetVelocity() en el autonomo).
// El flywheel nunca se detiene: apagado = gira a velocidad minima (idlePower).
// Unidades: velocidad en ticks por segundo; distancia en cm.
//
// Que hace el PIDF aqui:
//   error = objetivo - medido
//   salida = kP*error + kI*(suma de errores) + kD*(cambio del error) + kF*objetivo
// Se crea como PIDFController(kP, 0, 0, 0), o sea kI = kD = kF = 0, asi que solo queda la parte P:
//   correccion = kP * (velocidadObjetivo - velocidadActual)   [ticks/s]
// Y no se usa sola: la potencia final es feedforward + correccion P:
//   potencia = kS*signo(objetivo) + kV*objetivo + kP*(objetivo - actual)
// El feedforward calcula de antemano la potencia que deberia hacer falta (kV: potencia por cada tick/s
// deseado; kS: potencia para vencer la friccion). La parte P corrige lo que el feedforward no acierta
// (bateria baja, friccion distinta, caida de velocidad despues de disparar).
// Ejemplo: objetivo 1000 ticks/s con kV = 0.000455 -> feedforward 0.455. Si la velocidad real es 950,
// el error es 50 y la correccion es 0.0085 * 50 = 0.425.
@Configurable
public class LauncherSub extends SubsystemBase {

    public static double kP = 0.0085; // Potencia extra por cada tick/s de error
    public static double kS = 0.0; // Potencia minima para vencer la friccion (suele ser 0 o muy pequena)
    public static double kV = 0.000455; // Potencia por cada tick/s deseado (1000 ticks/s -> 0.455)
    public static double readyToleranceTicksPerSec = 30.0; // Error maximo (ticks/s) para considerar el flywheel listo

    public static double idlePower = 0.31; // Potencia constante (0 a 1) cuando el shooter esta apagado: nunca se detiene

    public static double minTargetTicksPerSec = 300; // La velocidad objetivo nunca baja de esto
    public static double maxTargetTicksPerSec = 1600; // La velocidad objetivo nunca pasa de esto

    // MODO PRUEBA DE POTENCIA (solo para medir kS y kV): manda TEST_POWER fija, sin control.
    // No cambia tu PIDF; con TEST_OPEN_LOOP = false el shooter funciona exactamente igual que antes.
    public static boolean TEST_OPEN_LOOP = false;
    public static double TEST_POWER = 0.5;

    private final PIDFController flywheelController = new PIDFController(kP, 0, 0, 0); // PIDF usado solo como P
    private final MotorGroup flywheelMotors; // Los dos motores del flywheel juntos
    private final MotorEx motor1, motor2; // Cada motor por separado
    private VoltageSensor sensorVoltaje;

    private boolean shooterRunning = false; // true = controlando a la velocidad objetivo; false = velocidad minima
    private double motorPower = 0.0; // Ultima potencia calculada
    private double currentTicksPerSec = 0.0; // Velocidad real medida del flywheel
    private double targetTicksPerSec = 0.0; // Velocidad objetivo
    private double lastDistanceCm = 0.0; // Distancia al objetivo en cm (solo telemetria)
    private int Voltios_fijos = 12;
    private double Voltios_act = 0;

    public LauncherSub(HardwareMap hm, String shooterMotor1, String shooterMotor2) {
        motor1 = new MotorEx(hm, shooterMotor1); // Busca el motor 1 por nombre
        motor2 = new MotorEx(hm, shooterMotor2); // Busca el motor 2 por nombre
        sensorVoltaje = hardwareMap.voltageSensor.iterator().next();
        motor1.setCachingTolerance(0.01); // Solo escribe al motor si la potencia cambia mas de 0.01
        motor2.setCachingTolerance(0.01); // Igual para el motor 2
        motor1.setInverted(true); // Un motor esta montado al reves del otro

        flywheelMotors = new MotorGroup(motor1, motor2); // Agrupa los dos motores
        flywheelMotors.setRunMode(Motor.RunMode.RawPower); // Potencia directa (el control lo hacemos nosotros)
        flywheelMotors.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT); // Con potencia 0 giran libres
    }

    @Override
    public void periodic() {
            Voltios_act = sensorVoltaje.getVoltage();
        currentTicksPerSec = motor2.getCorrectedVelocity(); // Velocidad real (corregida por desbordamiento del encoder)

        if (TEST_OPEN_LOOP) { // Solo calibracion: potencia fija
            motorPower = MathUtils.clamp(TEST_POWER, 0.0, 1.0);
            flywheelMotors.set(motorPower);
            return;
        }

        if (!shooterRunning) { // Si el shooter esta apagado...
            flywheelMotors.set(idlePower); // ...los motores no se detienen: giran a la potencia minima
            motorPower = idlePower; // ...registra la potencia aplicada
            return; // ...y sale sin hacer el control
        }

        // Shooter encendido: feedforward + correccion P (TU CONTROL ORIGINAL)
        double feedForward = kS * Math.signum(targetTicksPerSec) + kV * targetTicksPerSec; // feedforward = kS*signo(objetivo) + kV*objetivo

        flywheelController.setP(kP); // Actualiza kP cada ciclo (ajustable en vivo)
        double feedback = flywheelController.calculate(currentTicksPerSec, targetTicksPerSec); // correccion = kP * (objetivo - velocidadActual)

        // Potencia final = feedforward + correccion, limitada entre idlePower y 1:
        // nunca baja de la velocidad minima y nunca invierte el giro del flywheel
        motorPower = MathUtils.clamp(feedForward + feedback, idlePower, 1.0);
        double Compesancion_Voltaje = (Voltios_fijos/Voltios_act);
        flywheelMotors.set((motorPower*Compesancion_Voltaje)); // Manda la potencia a los dos motores
    }

    // ---------- Lo que pueden pedir los comandos ----------

    // Velocidad fija (p. ej. un disparo conocido en el autonomo)
    public void setTargetVelocity(double ticksPerSec) {
        targetTicksPerSec = MathUtils.clamp(ticksPerSec, minTargetTicksPerSec, maxTargetTicksPerSec);
    }

    // Velocidad segun la distancia al objetivo, usando la tabla
    public void setTargetFromDistanceCm(double distanceCm) {
        lastDistanceCm = distanceCm;
        setTargetVelocity(flywheelSpeed(distanceCm));
    }

    // Modo calibracion: velocidad a mano, pero sigue registrando la distancia para la telemetria
    public void setManualTarget(double ticksPerSec, double distanceCm) {
        lastDistanceCm = distanceCm;
        setTargetVelocity(ticksPerSec);
    }

    public void startShooter() { // Enciende el control de velocidad
        shooterRunning = true;
        flywheelController.reset(); // Limpia el estado interno del controlador
    }

    public void stopShooter() { // Apaga el control: baja a la velocidad minima, no se detiene
        shooterRunning = false;
        flywheelController.reset();
    }

    public void toggleShooter() { if (shooterRunning) stopShooter(); else startShooter(); }

    public boolean isShooterRunning() { return shooterRunning; }

    public boolean isReady() { // true si esta encendido y el error es menor a la tolerancia
        return shooterRunning && Math.abs(getTicksPerSecError()) <= readyToleranceTicksPerSec;
    }

    // ---------- Tabla distancia -> velocidad (InterpLUT de SolversLib) ----------
    // Los valores de abajo salen de TU polinomio del robot anterior, evaluado en esas distancias,
    // asi que dentro de 100-350 cm se comporta casi igual. Reemplazalos con mediciones del robot nuevo.
    // Reglas: distancias de menor a mayor, sin repetir, minimo 2 puntos.
    private static final InterpLUT SPEED_TABLE = new InterpLUT();
    static {
        SPEED_TABLE.add(100, 1019);   // distancia cm, ticks/s
        SPEED_TABLE.add(150, 1141);
        SPEED_TABLE.add(200, 1319);
        SPEED_TABLE.add(250, 1469);
        SPEED_TABLE.add(300, 1506);
        SPEED_TABLE.add(350, 1348);
        SPEED_TABLE.createLUT(); // Se llama UNA vez, despues de agregar todos los puntos
    }
    private static final double TABLE_MIN_CM = 100; // Igual a la primera distancia de la tabla
    private static final double TABLE_MAX_CM = 350; // Igual a la ultima distancia de la tabla

    public static double flywheelSpeed(double goalDistCm) {
        return SPEED_TABLE.get(MathUtils.clamp(goalDistCm, TABLE_MIN_CM, TABLE_MAX_CM));
    }

    // ---------- Telemetria ----------
    public double getDistance() { return lastDistanceCm; }
    public double getTicksPerSec() { return currentTicksPerSec; }
    public double getTargetTicksPerSec() { return targetTicksPerSec; }
    public double getTicksPerSecError() { return targetTicksPerSec - currentTicksPerSec; }
    public double getAppliedPower() { return motorPower; }
}
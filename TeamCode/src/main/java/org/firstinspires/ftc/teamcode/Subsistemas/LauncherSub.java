package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.qualcomm.robotcore.hardware.HardwareMap; // Para buscar los motores
import com.qualcomm.robotcore.hardware.VoltageSensor; // Lee el voltaje de la pila
import com.qualcomm.robotcore.util.ElapsedTime; // Para leer el voltaje cada cierto tiempo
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
// Unidades: velocidad en ticks por segundo; distancia en PULGADAS (las mismas de Pedro).
//
// Que hace el PIDF aqui:
//   error = objetivo - medido
//   salida = kP*error + kI*(suma de errores) + kD*(cambio del error) + kF*objetivo
// Se crea como PIDFController(kP, 0, 0, 0), o sea kI = kD = kF = 0, asi que solo queda la parte P:
//   correccion = kP * (velocidadObjetivo - velocidadActual)   [ticks/s]
// Y no se usa sola: la potencia final es feedforward + correccion P:
//   potencia = kS*signo(objetivo) + kV*objetivo + kP*(objetivo - actual)
// Despues se multiplica por la compensacion de voltaje:
//   potencia = potencia * (VOLTAJE_REFERENCIA / voltajeActual)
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

    // ---------- Compensacion de voltaje ----------
    public static boolean VOLTAGE_COMP = true; // true = compensa la pila baja
    public static double VOLTAJE_REFERENCIA = 13.0; // Voltaje con el que calibraron kP, kV y la tabla
    public static double VOLTAGE_READ_MS = 500; // Lee el voltaje cada 0.5 s (leerlo cada ciclo hace lento el codigo)

    // MODO PRUEBA DE POTENCIA (solo para medir kS y kV): manda TEST_POWER fija, sin control.
    public static boolean TEST_OPEN_LOOP = false;
    public static double TEST_POWER = 0.5;

    private final PIDFController flywheelController = new PIDFController(kP, 0, 0, 0); // PIDF usado solo como P
    private final MotorGroup flywheelMotors; // Los dos motores del flywheel juntos
    private final MotorEx motor1, motor2; // Cada motor por separado
    private final VoltageSensor sensorVoltaje; // Sensor de voltaje del Control Hub
    private final ElapsedTime voltajeTimer = new ElapsedTime(); // Tiempo desde la ultima lectura

    private boolean shooterRunning = false; // true = controlando a la velocidad objetivo; false = velocidad minima
    private double motorPower = 0.0; // Ultima potencia mandada a los motores (ya compensada)
    private double currentTicksPerSec = 0.0; // Velocidad real medida del flywheel
    private double targetTicksPerSec = 0.0; // Velocidad objetivo
    private double lastDistanceIn = 0.0; // Distancia al objetivo en pulgadas (solo telemetria)
    private double voltajeActual = 13.0; // Ultimo voltaje leido de la pila

    public LauncherSub(HardwareMap hm, String shooterMotor1, String shooterMotor2) {
        motor1 = new MotorEx(hm, shooterMotor1); // Busca el motor 1 por nombre
        motor2 = new MotorEx(hm, shooterMotor2); // Busca el motor 2 por nombre
        motor1.setCachingTolerance(0.01); // Solo escribe al motor si la potencia cambia mas de 0.01
        motor2.setCachingTolerance(0.01); // Igual para el motor 2
        motor1.setInverted(true); // Un motor esta montado al reves del otro

        flywheelMotors = new MotorGroup(motor1, motor2); // Agrupa los dos motores
        flywheelMotors.setRunMode(Motor.RunMode.RawPower); // Potencia directa (el control lo hacemos nosotros)
        flywheelMotors.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT); // Con potencia 0 giran libres

        sensorVoltaje = hm.voltageSensor.iterator().next(); // OJO: hm (el del robot), no el de Blocks
        voltajeActual = sensorVoltaje.getVoltage(); // Primera lectura
        voltajeTimer.reset();
    }

    @Override
    public void periodic() {
        // Lee el voltaje solo cada VOLTAGE_READ_MS milisegundos
        if (voltajeTimer.milliseconds() > VOLTAGE_READ_MS) {
            voltajeActual = sensorVoltaje.getVoltage();
            voltajeTimer.reset();
        }

        currentTicksPerSec = motor2.getCorrectedVelocity(); // Velocidad real (corregida por desbordamiento del encoder)

        if (TEST_OPEN_LOOP) { // Solo calibracion: potencia fija, SIN compensar
            motorPower = MathUtils.clamp(TEST_POWER, 0.0, 1.0);
            flywheelMotors.set(motorPower);
            return;
        }

        double potencia;
        if (!shooterRunning) { // Shooter apagado: gira a la potencia minima
            potencia = idlePower;
        } else { // Shooter encendido: feedforward + correccion P (TU CONTROL ORIGINAL)
            double feedForward = kS * Math.signum(targetTicksPerSec) + kV * targetTicksPerSec;
            flywheelController.setP(kP); // Actualiza kP cada ciclo (ajustable en vivo)
            double feedback = flywheelController.calculate(currentTicksPerSec, targetTicksPerSec);
            potencia = feedForward + feedback;
        }

        // Compensacion de voltaje ANTES del limite, para que nunca pase de 1
        if (VOLTAGE_COMP && voltajeActual > 6.0) { // > 6 V evita dividir entre 0 si la lectura falla
            potencia *= VOLTAJE_REFERENCIA / voltajeActual;
        }

        double minimo = shooterRunning ? idlePower : 0.0;
        motorPower = MathUtils.clamp(potencia, minimo, 1.0);
        flywheelMotors.set(motorPower); // Manda la potencia a los dos motores
    }

    // ---------- Lo que pueden pedir los comandos ----------

    // Velocidad fija (p. ej. un disparo conocido en el autonomo)
    public void setTargetVelocity(double ticksPerSec) {
        targetTicksPerSec = MathUtils.clamp(ticksPerSec, minTargetTicksPerSec, maxTargetTicksPerSec);
    }

    // Velocidad segun la distancia al objetivo (en pulgadas de Pedro), usando la tabla
    public void setTargetFromDistanceIn(double distanceIn) {
        lastDistanceIn = distanceIn;
        setTargetVelocity(flywheelSpeed(distanceIn));
    }

    // Modo calibracion: velocidad a mano, pero sigue registrando la distancia para la telemetria
    public void setManualTarget(double ticksPerSec, double distanceIn) {
        lastDistanceIn = distanceIn;
        setTargetVelocity(ticksPerSec);
    }

    public void startShooter() { shooterRunning = true; flywheelController.reset(); }
    public void stopShooter() { shooterRunning = false; flywheelController.reset(); }
    public void toggleShooter() { if (shooterRunning) stopShooter(); else startShooter(); }
    public boolean isShooterRunning() { return shooterRunning; }

    public boolean isReady() { // true si esta encendido y el error es menor a la tolerancia
        return shooterRunning && Math.abs(getTicksPerSecError()) <= readyToleranceTicksPerSec;
    }

    // ---------- Tabla distancia (PULGADAS) -> velocidad (ticks/s) ----------
    // Valores sacados de su formula anterior, evaluada en pulgadas redondas.
    // Reemplacenlos con mediciones reales: tiren desde cada distancia y anoten la velocidad que entra.
    // Reglas: distancias de menor a mayor, sin repetir, minimo 2 puntos.
    private static final InterpLUT SPEED_TABLE = new InterpLUT();
    static {
        SPEED_TABLE.add(40, 1021);    // pulgadas, ticks/s
        SPEED_TABLE.add(60, 1149);
        SPEED_TABLE.add(80, 1330);
        SPEED_TABLE.add(100, 1477);
        SPEED_TABLE.add(120, 1501);
        SPEED_TABLE.add(138, 1345);   // OJO: mas lejos pide MENOS velocidad. Verifiquen este punto disparando.
        SPEED_TABLE.createLUT(); // Se llama UNA vez, despues de agregar todos los puntos
    }
    private static final double TABLE_MIN_IN = 40;  // Igual a la primera distancia de la tabla
    private static final double TABLE_MAX_IN = 138; // Igual a la ultima distancia de la tabla

    public static double flywheelSpeed(double goalDistIn) {
        return SPEED_TABLE.get(MathUtils.clamp(goalDistIn, TABLE_MIN_IN, TABLE_MAX_IN));
    }

    // ---------- Telemetria ----------
    public double getDistance() { return lastDistanceIn; } // En pulgadas
    public double getTicksPerSec() { return currentTicksPerSec; }
    public double getTargetTicksPerSec() { return targetTicksPerSec; }
    public double getTicksPerSecError() { return targetTicksPerSec - currentTicksPerSec; }
    public double getAppliedPower() { return motorPower; }
    public double getVoltaje() { return voltajeActual; }
}
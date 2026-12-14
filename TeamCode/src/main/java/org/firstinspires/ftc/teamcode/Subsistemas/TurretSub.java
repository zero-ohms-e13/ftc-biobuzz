package org.firstinspires.ftc.teamcode.Subsistemas; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.qualcomm.robotcore.hardware.HardwareMap; // Para buscar el motor en la configuracion
import com.seattlesolvers.solverslib.command.SubsystemBase; // Base de subsistemas
import com.seattlesolvers.solverslib.controller.PIDFController; // Controlador PIDF de SolversLib
import com.seattlesolvers.solverslib.hardware.motors.Motor; // RunMode y ZeroPowerBehavior
import com.seattlesolvers.solverslib.hardware.motors.MotorEx; // Motor mejorado
import com.seattlesolvers.solverslib.util.MathUtils; // clamp

// Torreta. Solo sabe moverse a un angulo; a donde apuntar lo decide un COMANDO
// (AimTurretCommand, centrar con B, o un angulo fijo en el autonomo).
// Angulo de la torreta: 0 = mirando al frente del robot cuando se reinicio el encoder.
//
// Que hace el PIDF aqui:
//   error = objetivo - medido
//   salida = kP*error + kI*(suma de errores) + kD*(cambio del error) + kF*objetivo
// Se crea como PIDFController(kP, 0, 0, 0), o sea kI = kD = kF = 0, asi que queda:
//   potencia = kP * (ticksObjetivo - ticksActuales) + kS * signo(error)
// kP: mientras mas lejos esta la torreta, mas potencia recibe.
// kS: empujon minimo para vencer la friccion cuando el error es chico
//     (sin el, la torreta se queda corta y el motor solo zumba).
// Ejemplo con kP = 0.015 y kS = 0.03: error de 10 ticks -> 0.15 + 0.03 = 0.18.
//
// COMO CALIBRAR (con TEST_MODE = true en Panels):
//   1) kS: kP = 0, kS = 0, TEST_ANGLE = 90. Subir kS de 0.01 en 0.01 hasta que la torreta
//      empiece a moverse lento. Dejar kS en ~80% de ese valor.
//   2) kP: con ese kS, empezar en 0.005 y cambiar TEST_ANGLE entre 0 y 90.
//      Lenta -> subir kP. Se pasa o tiembla -> bajar kP.
//   3) Al terminar: TEST_MODE = false y probar el autoapuntado manejando.
@Configurable
public class TurretSub extends SubsystemBase {

    public static double turretKP = 0.015; // kP: potencia por cada tick de error (sugerido con 312 RPM y 80/20: ~0.0098)
    public static double turretKS = 0.0;   // kS: potencia minima contra la friccion (empieza en 0 y sube de 0.01 en 0.01)

    // ---------- Modo de prueba para calibrar ----------
    public static boolean TEST_MODE = false; // true = ignora el autoapuntado y va a TEST_ANGLE
    public static double TEST_ANGLE = 0.0;   // Angulo de prueba en grados (cambiar entre 0 y 90 desde Panels)

    // ticksPorVueltaTorreta = ticksEncoder * reduccionCaja * reduccionExterna
    // goBILDA 312 RPM (19.2032) y engranes 80/20 (4.0): 28 * 19.2032 * 4.0 = 2150.8 ticks por vuelta (5.975 ticks por grado)
    public static double motorEncoderTicksPerRev = 28.0;
    public static double motorGearboxRatio = 19.2032;
    public static double turretExternalGearRatio = 4.0;

    public static double turretMaxPower = 0.8; // Potencia maxima permitida en cualquier direccion
    public static double turretToleranceTicks = 2.0; // Si el error es menor a esto, la potencia se pone en 0
    public static double turretMinAngle = -141; // Tope fisico negativo en grados
    public static double turretMaxAngle = 155; // Tope fisico positivo en grados

    public static boolean invertDirection = true; // true: niega el angulo. Se ajusta probando

    private final MotorEx turretMotor; // Motor que gira la torreta
    private final PIDFController turretController; // Controlador (usado solo como P)

    private boolean enabled = true; // Si es false la torreta no se mueve
    private double requestedAngle = 0.0; // Angulo pedido por el comando activo
    private double currentTicks = 0.0; // Posicion actual del encoder en ticks
    private double currentAngle = 0.0; // Posicion actual de la torreta en grados
    private double targetAngle = 0.0; // Angulo objetivo en grados (ya dentro de los limites)
    private double targetTicks = 0.0; // Angulo objetivo convertido a ticks
    private double errorTicks = 0.0; // targetTicks - currentTicks
    private double turretPower = 0.0; // Potencia que se manda al motor

    public TurretSub(HardwareMap hardwareMap, String turretMotorName) {
        turretMotor = new MotorEx(hardwareMap, turretMotorName); // Busca el motor por su nombre
        turretMotor.setCachingTolerance(0.01); // Solo manda potencia nueva si cambia mas de 0.01
        turretMotor.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE); // Con potencia 0 mantiene la posicion
        turretMotor.stopAndResetEncoder(); // La posicion actual pasa a ser el angulo 0
        turretMotor.setRunMode(Motor.RunMode.RawPower); // Potencia directa (el control lo hacemos con el PIDF)

        turretController = new PIDFController(turretKP, 0, 0, 0); // PIDF con kI = kD = kF = 0 -> solo proporcional
    }

    @Override
    public void periodic() {
        currentTicks = turretMotor.getCurrentPosition(); // Lee los ticks actuales del encoder
        currentAngle = ticksToDegrees(currentTicks); // grados = ticks * 360 / ticksPorVuelta

        if (!enabled) { // Si esta desactivada...
            stopMotor(); // ...detiene el motor
            return;
        }

        if (TEST_MODE) requestedAngle = TEST_ANGLE; // Modo calibracion: ignora el comando y usa el angulo de prueba

        // Elegir la vuelta valida mas cercana (angulo, angulo+360 o angulo-360)
        targetAngle = findBestTurretTarget(requestedAngle, currentAngle);
        targetTicks = degreesToTicks(targetAngle); // ticks = grados * ticksPorVuelta / 360

        errorTicks = targetTicks - currentTicks; // Error actual en ticks

        // Control proporcional con el PIDF (TU CONTROL ORIGINAL)
        turretController.setP(turretKP); // Actualiza kP cada ciclo (ajustable en vivo)
        turretPower = turretController.calculate(currentTicks, targetTicks); // potencia = kP * (targetTicks - currentTicks)

        if (Math.abs(errorTicks) <= turretToleranceTicks) { // Si el error es muy pequeno...
            turretPower = 0.0; // ...no se mueve (evita vibrar alrededor del objetivo)
        } else {
            turretPower += turretKS * Math.signum(errorTicks); // kS: empujon hacia el objetivo contra la friccion
        }

        turretPower = MathUtils.clamp(turretPower, -turretMaxPower, turretMaxPower); // Limita la potencia

        // Limites de software
        if (currentAngle <= turretMinAngle && turretPower < 0) turretPower = 0.0; // Tope negativo
        if (currentAngle >= turretMaxAngle && turretPower > 0) turretPower = 0.0; // Tope positivo

        turretMotor.set(turretPower); // Manda la potencia final al motor
    }

    // ---------- Lo que pueden pedir los comandos ----------

    // Angulo directo de la torreta (0 = al frente). Ej.: centrar, o un angulo fijo en el auto.
    public void setTargetAngle(double turretDegrees) { requestedAngle = turretDegrees; }

    // Angulo relativo al frente del robot (convencion de Pedro, antihorario positivo).
    // Aqui se aplica invertDirection (tu Paso 3 original).
    public void aimRobotRelative(double robotRelativeDegrees) {
        requestedAngle = invertDirection ? -robotRelativeDegrees : robotRelativeDegrees;
    }

    public boolean isAtTarget() { return enabled && Math.abs(errorTicks) <= turretToleranceTicks; } // Ya apunto

    public void enable() { turretController.reset(); enabled = true; } // Activa y limpia el controlador
    public void disable() { enabled = false; turretController.reset(); stopMotor(); } // Desactiva y detiene

    public void stopMotor() { // Detiene el motor
        turretMotor.stopMotor();
        turretPower = 0.0;
    }

    // ---------- Conversiones y seleccion de vuelta ----------

    private double ticksPerTurretRev() { // Se calcula cada vez para que el panel aplique en vivo
        return motorEncoderTicksPerRev * motorGearboxRatio * turretExternalGearRatio;
    }

    private double degreesToTicks(double degrees) { return degrees * ticksPerTurretRev() / 360.0; }
    private double ticksToDegrees(double ticks) { return ticks * 360.0 / ticksPerTurretRev(); }

    // Prueba desiredAngle - 360, desiredAngle y desiredAngle + 360. Descarta los que se salen de
    // los limites y se queda con el mas cercano a la posicion actual. Si ninguno cabe, recorta al limite.
    private double findBestTurretTarget(double desiredAngle, double currentAngle) {
        double bestAngle = desiredAngle;
        double bestDistance = Double.MAX_VALUE;
        boolean foundValidTarget = false;

        for (int rotation = -1; rotation <= 1; rotation++) {
            double candidate = desiredAngle + 360.0 * rotation;
            if (candidate < turretMinAngle || candidate > turretMaxAngle) continue;

            double distance = Math.abs(candidate - currentAngle);
            if (distance < bestDistance) {
                bestDistance = distance;
                bestAngle = candidate;
                foundValidTarget = true;
            }
        }

        return foundValidTarget ? bestAngle : MathUtils.clamp(desiredAngle, turretMinAngle, turretMaxAngle);
    }

    // ---------- Telemetria ----------
    public double getCurrentAngle() { return currentAngle; }
    public double getTargetAngle() { return targetAngle; }
    public double getErrorTicks() { return errorTicks; }
    public double getAppliedPower() { return turretPower; }
}
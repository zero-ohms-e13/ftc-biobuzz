package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables editables desde Panels
import com.bylazar.telemetry.PanelsTelemetry; // Telemetria de Panels
import com.bylazar.telemetry.TelemetryManager; // Manda losdatos a Panels y al Driver Station
import com.pedropathing.follower.Follower; // Follower de Pedro
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.hardware.lynx.LynxModule; // Bulk caching
import com.qualcomm.robotcore.eventloop.opmode.TeleOp; // Para que aparezca en el Driver Station
import com.qualcomm.robotcore.util.ElapsedTime; // Cronometro (recuperacion del flywheel)
import com.seattlesolvers.solverslib.command.CommandOpMode; // OpMode con scheduler
import com.seattlesolvers.solverslib.command.InstantCommand; // Accion de una sola vez
import com.seattlesolvers.solverslib.command.RunCommand; // Accion que corre cada ciclo
import com.seattlesolvers.solverslib.gamepad.GamepadEx; // Gamepad mejorado
import com.seattlesolvers.solverslib.gamepad.GamepadKeys; // Nombres de botones
import com.seattlesolvers.solverslib.util.MathUtils; // clamp y normalizeDegrees

import org.firstinspires.ftc.teamcode.Comandos.AimTurretCommand;
import org.firstinspires.ftc.teamcode.Comandos.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.Subsistemas.DriveSub;
import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub;
import org.firstinspires.ftc.teamcode.Subsistemas.HoodSub;
import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub;
import org.firstinspires.ftc.teamcode.Subsistemas.TurretSub;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale; // Para que los decimales salgan con punto (45.5, no 45,5)

// ======================= TELEOP DE CALIBRACION (con PANELS) =======================
// Los VALORES se cambian en Panels (en el navegador conectado al robot), en vivo, mientras corre el OpMode.
// Las mediciones salen en Panels y en el Driver Station.
//
// En Panels, pestaña Configurables:
//   TeleOpCalibracion  -> MODO (1 a 7), VELOCIDAD_MANUAL, ANGULO_HOOD_MANUAL, posicion de inicio
//   TurretSub          -> turretKP, turretKS, turretMaxPower, TEST_ANGLE, invertDirection, topes
//   LauncherSub        -> kP, kV, kS, idlePower, TEST_POWER, readyToleranceTicksPerSec, VOLTAJE_REFERENCIA
//   HoodSub            -> RAW_POSITION, SERVO_PER_DEG, SERVO_OFFSET, SERVO_MIN_POS, SERVO_MAX_POS
//   AimTurretCommand   -> manualAimOffsetDegrees
//   HoodTrackCommand   -> angleOffsetDeg
//   GoalSelectorSub    -> coordenadas de los objetivos, TOF_SCALE, LATENCY_SEC, VELOCITY_FILTER, alturas
//   DriveSub           -> INVERT_LEFT, INVERT_RIGHT, STRAFE_FACTOR, MAX_POWER
//
// Gamepad 1:  Sticks = manejar (robot-centric) | A = shooter on/off | X = accion del modo
//             Y / B = modo siguiente / anterior | Bumper der. = regresa la pose a la posicion de inicio
//
// MODOS (orden recomendado):
//  1 TORRETA   Va a TurretSub.TEST_ANGLE. Ajusta turretKS y turretKP.            X: TEST_ANGLE = 0
//  2 AUTOAIM   Autoapuntado real, sin SOTM. Ajusta offset e invertDirection.      X: invierte invertDirection
//  3 FLYWHEEL  Velocidad = VELOCIDAD_MANUAL. Ajusta kV y kP; mide recuperacion.   X: lazo abierto (mide kV)
//  4 HOOD      Servo en HoodSub.RAW_POSITION. Mide el angulo en 2 posiciones.
//  5 TIRO      VELOCIDAD_MANUAL + ANGULO_HOOD_MANUAL para llenar las tablas.     X: guarda el punto
//  6 TABLA     Robot QUIETO usando las tablas. Correccion fina con angleOffsetDeg.
//  7 SOTM      Disparo en movimiento. Ajusta TOF_SCALE y LATENCY_SEC.              X: SOTM on/off
//
// Lo que cambias en Panels se pierde al reiniciar el robot: COPIA los valores finales al codigo.
@Configurable
@TeleOp(name = "Calibracion Zero-Ohms", group = "Zero-Ohms")
public class TeleOpCalibracion extends CommandOpMode {

    // ---------- Editables en Panels ----------
    public static int MODO = 1;                        // 1 TORRETA, 2 AUTOAIM, 3 FLYWHEEL, 4 HOOD, 5 TIRO, 6 TABLA, 7 SOTM
    public static double VELOCIDAD_MANUAL = 1000;      // ticks/s (modos FLYWHEEL y TIRO)
    public static double ANGULO_HOOD_MANUAL = 45;      // grados de salida (modo TIRO)
    public static boolean ALIANZA_ROJA = true;         // false = azul (se lee al dar INIT)
    public static double START_X = 97.022;             // Donde colocas el robot al dar INIT (pulgadas de Pedro)
    public static double START_Y = 76.308;
    public static double START_HEADING_DEG = 0;

    private static final String[] NOMBRES = {"", "TORRETA", "AUTOAIM", "FLYWHEEL", "HOOD", "TIRO", "TABLA", "SOTM"};
    private static final int TOTAL_MODOS = 7;
    private int modoAplicado = -1;                     // Para detectar cuando cambias MODO en Panels

    private DriveSub drive;
    private GoalSelectorSub goals;
    private TurretSub turret;
    private LauncherSub launcher;
    private HoodSub hood;
    private GamepadEx driver;
    private TelemetryManager panels;

    private final List<String> puntosGuardados = new ArrayList<>();
    private boolean sotmOriginal;                      // Para dejarlo como estaba al salir

    // Recuperacion del flywheel despues de un tiro (KPI del portafolio)
    private final ElapsedTime recuperacionTimer = new ElapsedTime();
    private boolean recuperando = false, estabaListo = false;
    private double ultimaRecuperacionMs = 0, mejorRecuperacionMs = 0;

    @Override
    public void initialize() {
        super.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO); // Lee todos los sensores de una vez
        }
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        // Subsistemas en el mismo orden que TeleOpBase (primero el chasis para que la pose este al dia)
        Follower follower = Constants.createFollower(hardwareMap);
        drive = new DriveSub(hardwareMap, follower);
        drive.setPose(poseInicio());
        goals = new GoalSelectorSub(drive::getPose,
                ALIANZA_ROJA ? GoalSelectorSub.Alliance.RED : GoalSelectorSub.Alliance.BLUE);
        turret = new TurretSub(hardwareMap, "TurretMotor");
        launcher = new LauncherSub(hardwareMap, "shooter", "shooter2");
        hood = new HoodSub(hardwareMap, "hood");

        driver = new GamepadEx(gamepad1);

        // ---------- Comandos que corren siempre ----------
        drive.setDefaultCommand(new RunCommand(() -> drive.driveRobotCentric(
                driver.getLeftY(), -driver.getLeftX(), -driver.getRightX()), drive));
        turret.setDefaultCommand(new RunCommand(this::apuntarTorreta, turret));
        launcher.setDefaultCommand(new RunCommand(this::velocidadShooter, launcher));
        hood.setDefaultCommand(new RunCommand(this::anguloHood, hood));

        // ---------- Botones ----------
        boton(GamepadKeys.Button.Y, () -> MODO = (MODO % TOTAL_MODOS) + 1);                       // Siguiente
        boton(GamepadKeys.Button.B, () -> MODO = ((MODO + TOTAL_MODOS - 2) % TOTAL_MODOS) + 1);   // Anterior
        boton(GamepadKeys.Button.X, this::botonX);
        boton(GamepadKeys.Button.A, launcher::toggleShooter);
        boton(GamepadKeys.Button.RIGHT_BUMPER, () -> drive.setPose(poseInicio()));

        sotmOriginal = GoalSelectorSub.SOTM_ENABLED;
    }

    @Override
    public void run() {
        MODO = (int) MathUtils.clamp(MODO, 1, TOTAL_MODOS);
        if (MODO != modoAplicado) aplicarModo(); // Cambiaste el modo en Panels o con Y/B
        super.run(); // Corre el scheduler (subsistemas, comandos y botones)
        medirRecuperacion();
        mostrarTelemetria();
    }

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            super.runOpMode();
        } finally { // Pase lo que pase, al salir se apagan los modos de prueba
            TurretSub.TEST_MODE = false;
            HoodSub.RAW_TEST_MODE = false;
            LauncherSub.TEST_OPEN_LOOP = false;
            GoalSelectorSub.SOTM_ENABLED = sotmOriginal;
        }
    }

    // ===================== Logica de cada modo =====================

    private void aplicarModo() {
        TurretSub.TEST_MODE = (MODO == 1);            // Solo en TORRETA se ignora el autoapuntado
        HoodSub.RAW_TEST_MODE = (MODO == 4);          // Solo en HOOD se manda la posicion cruda
        GoalSelectorSub.SOTM_ENABLED = (MODO == 7);   // Solo en SOTM se compensa el movimiento
        if (MODO != 3) LauncherSub.TEST_OPEN_LOOP = false; // El lazo abierto solo vive en FLYWHEEL
        modoAplicado = MODO;
        gamepad1.rumble(150);                         // Aviso de cambio de modo
    }

    private void apuntarTorreta() { // Igual que AimTurretCommand (en modo TORRETA, TurretSub usa TEST_ANGLE)
        if (!goals.hasGoal()) return;
        double headingDeg = Math.toDegrees(drive.getPose().heading());
        double relativo = MathUtils.normalizeDegrees(
                goals.getFieldAngleDegrees() - headingDeg + AimTurretCommand.manualAimOffsetDegrees, false);
        turret.aimRobotRelative(relativo);
    }

    private void velocidadShooter() { // Velocidad manual en FLYWHEEL y TIRO; de la tabla en los demas
        if (!goals.hasGoal()) return;
        double d = goals.getDistanceInches();
        if (MODO == 3 || MODO == 5) launcher.setManualTarget(VELOCIDAD_MANUAL, d);
        else launcher.setTargetFromDistanceIn(d);
    }

    private void anguloHood() { // Angulo manual en TIRO; de la tabla (con correccion) en los demas
        if (MODO == 5) { hood.setLaunchAngleDeg(ANGULO_HOOD_MANUAL); return; }
        if (!goals.hasGoal()) return;
        hood.setLaunchAngleDeg(HoodSub.launchAngleFor(goals.getDistanceInches()) + HoodTrackCommand.angleOffsetDeg);
    }

    private void botonX() {
        switch (MODO) {
            case 1: TurretSub.TEST_ANGLE = 0; break;
            case 2: TurretSub.invertDirection = !TurretSub.invertDirection; break;
            case 3: LauncherSub.TEST_OPEN_LOOP = !LauncherSub.TEST_OPEN_LOOP; break;
            case 5:
                double d = goals.getRealDistanceInches();
                puntosGuardados.add(String.format(Locale.US, "SPEED_TABLE.add(%.0f, %.0f);  ANGLE_TABLE.add(%.0f, %.1f);",
                        d, VELOCIDAD_MANUAL, d, ANGULO_HOOD_MANUAL));
                gamepad1.rumble(300);
                break;
            case 7: GoalSelectorSub.SOTM_ENABLED = !GoalSelectorSub.SOTM_ENABLED; break;
            default: break;
        }
    }

    // Tiempo desde que el flywheel pierde velocidad (tiro) hasta que vuelve a estar LISTO
    private void medirRecuperacion() {
        boolean listo = launcher.isReady();
        if (estabaListo && !listo && launcher.isShooterRunning()) { // Acaba de perder velocidad
            recuperando = true;
            recuperacionTimer.reset();
        }
        if (recuperando && listo) { // Ya recupero
            recuperando = false;
            ultimaRecuperacionMs = recuperacionTimer.milliseconds();
            if (mejorRecuperacionMs == 0 || ultimaRecuperacionMs < mejorRecuperacionMs) mejorRecuperacionMs = ultimaRecuperacionMs;
        }
        if (listo && !estabaListo) gamepad1.rumble(200); // Aviso de LISTO
        estabaListo = listo;
    }

    // ===================== Telemetria (Panels + Driver Station) =====================

    private void dato(String nombre, String formato, Object... valores) {
        panels.debug(nombre + ": " + String.format(Locale.US, formato, valores));
    }

    private void mostrarTelemetria() {
        Pose p = drive.getPose();
        panels.debug(String.format(Locale.US, "MODO %d/%d: %s   (cambialo en Panels o con Y / B)", MODO, TOTAL_MODOS, NOMBRES[MODO]));
        dato("Shooter", "%s", launcher.isShooterRunning() ? (launcher.isReady() ? "LISTO" : "ACELERANDO") : "APAGADO (A)");
        dato("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        dato("Objetivo", "%d  dist real %.1f in", goals.getCurrentGoal(), goals.getRealDistanceInches());

        switch (MODO) {
            case 1: // TORRETA
                panels.debug("Panels > TurretSub: TEST_ANGLE, turretKS, turretKP, turretMaxPower | X: angulo 0");
                dato("Angulo pedido / real", "%.1f° / %.1f°", TurretSub.TEST_ANGLE, turret.getCurrentAngle());
                dato("Error", "%.1f ticks", turret.getErrorTicks());
                dato("Potencia", "%.3f", turret.getAppliedPower());
                dato("kP / kS", "%.4f / %.3f", TurretSub.turretKP, TurretSub.turretKS);
                break;
            case 2: // AUTOAIM
                panels.debug("Panels > AimTurretCommand: manualAimOffsetDegrees | X: invertir direccion");
                dato("invertDirection", "%s", TurretSub.invertDirection);
                dato("Angulo al objetivo (campo)", "%.1f°", goals.getRealFieldAngleDegrees());
                dato("Torreta pedido / real", "%.1f° / %.1f°", turret.getTargetAngle(), turret.getCurrentAngle());
                dato("Offset", "%.2f°", AimTurretCommand.manualAimOffsetDegrees);
                dato("Objetivo (x, y)", "%.1f, %.1f", goals.getGoalX(), goals.getGoalY());
                break;
            case 3: // FLYWHEEL
                panels.debug("Panels > TeleOpCalibracion: VELOCIDAD_MANUAL | LauncherSub: kV, kP, idlePower, TEST_POWER");
                panels.debug("X: lazo abierto on/off | A: shooter | dispara y mira la recuperacion");
                dato("Lazo abierto", "%s", LauncherSub.TEST_OPEN_LOOP ? "SI (potencia fija)" : "no (PIDF)");
                dato("Velocidad pedida / real", "%.0f / %.0f ticks/s", launcher.getTargetTicksPerSec(), launcher.getTicksPerSec());
                dato("Error", "%.0f ticks/s", launcher.getTicksPerSecError());
                dato("Potencia / Voltaje", "%.3f / %.2f V", launcher.getAppliedPower(), launcher.getVoltaje());
                if (LauncherSub.TEST_OPEN_LOOP && launcher.getTicksPerSec() > 50) {
                    dato("kV sugerido (potencia / velocidad)", "%.6f", LauncherSub.TEST_POWER / launcher.getTicksPerSec());
                }
                dato("Recuperacion ultima / mejor", "%.0f / %.0f ms", ultimaRecuperacionMs, mejorRecuperacionMs);
                break;
            case 4: // HOOD
                panels.debug("Panels > HoodSub: RAW_POSITION, SERVO_MIN_POS, SERVO_MAX_POS");
                panels.debug("Mide el angulo de salida en 2 posiciones: SERVO_PER_DEG = (p2-p1)/(a2-a1), SERVO_OFFSET = p1 - SERVO_PER_DEG*a1");
                dato("Posicion servo", "%.3f", hood.getServoPosition());
                dato("Recta actual", "pos = %.4f * grados + %.4f", HoodSub.SERVO_PER_DEG, HoodSub.SERVO_OFFSET);
                break;
            case 5: // TIRO
                panels.debug("Panels > TeleOpCalibracion: VELOCIDAD_MANUAL, ANGULO_HOOD_MANUAL | X: guardar | A: shooter");
                dato("Velocidad pedida / real", "%.0f / %.0f ticks/s", VELOCIDAD_MANUAL, launcher.getTicksPerSec());
                dato("Hood", "%.1f°  (servo %.3f)", ANGULO_HOOD_MANUAL, hood.getServoPosition());
                panels.debug("--- Puntos guardados (copiar a LauncherSub y HoodSub) ---");
                for (String s : puntosGuardados) panels.debug(s);
                break;
            case 6: // TABLA
                panels.debug("Robot QUIETO. Panels > HoodTrackCommand: angleOffsetDeg");
                dato("Velocidad tabla / real", "%.0f / %.0f ticks/s", launcher.getTargetTicksPerSec(), launcher.getTicksPerSec());
                dato("Hood", "%.1f°", hood.getLaunchAngleDeg());
                dato("Voltaje", "%.2f V", launcher.getVoltaje());
                break;
            case 7: // SOTM
                panels.debug("Panels > GoalSelectorSub: TOF_SCALE, LATENCY_SEC, VELOCITY_FILTER | X: SOTM on/off");
                panels.debug("Cae ATRAS de hacia donde vas -> sube TOF_SCALE; cae ADELANTE -> bajalo");
                dato("SOTM", "%s", GoalSelectorSub.SOTM_ENABLED ? "ACTIVADO" : "apagado");
                dato("Velocidad robot", "%.1f in/s (vx %.1f, vy %.1f)", goals.getSpeed(), goals.getVx(), goals.getVy());
                dato("Tiempo de vuelo", "%.3f s", goals.getTimeOfFlightSec());
                dato("Distancia real -> virtual", "%.1f -> %.1f in", goals.getRealDistanceInches(), goals.getDistanceInches());
                dato("Adelanto de torreta", "%.1f°", goals.getLeadAngleDegrees());
                dato("Velocidad / hood", "%.0f ticks/s / %.1f°", launcher.getTargetTicksPerSec(), hood.getLaunchAngleDeg());
                break;
            default:
                break;
        }
        panels.update(telemetry); // Manda todo a Panels y al Driver Station
    }

    // ===================== Ayudas =====================

    private Pose poseInicio() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)); // Igual que en TeleOpRojo/Azul
    }

    private void boton(GamepadKeys.Button b, Runnable accion) {
        driver.getGamepadButton(b).whenPressed(new InstantCommand(accion));
    }
}
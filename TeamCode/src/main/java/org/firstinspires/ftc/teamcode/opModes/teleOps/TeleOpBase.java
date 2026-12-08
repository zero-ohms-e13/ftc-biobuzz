package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.follower.Follower; // Follower de Pedro
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.hardware.lynx.LynxModule; // Hubs (bulk caching)
import com.seattlesolvers.solverslib.command.CommandOpMode; // OpMode con scheduler de SolversLib
import com.seattlesolvers.solverslib.command.InstantCommand; // Accion de una sola vez
import com.seattlesolvers.solverslib.command.RunCommand; // Accion repetida cada ciclo
import com.seattlesolvers.solverslib.gamepad.GamepadEx; // Gamepad mejorado
import com.seattlesolvers.solverslib.gamepad.GamepadKeys; // Nombres de botones

import org.firstinspires.ftc.teamcode.Comandos.AimTurretCommand;
import org.firstinspires.ftc.teamcode.Comandos.LauncherCommands;
import org.firstinspires.ftc.teamcode.Comandos.TeleOpDriveCommand;
import org.firstinspires.ftc.teamcode.Comandos.TrackGoalSpeedCommand;
import org.firstinspires.ftc.teamcode.Subsistemas.DriveSub;
import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub;
import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub;
import org.firstinspires.ftc.teamcode.Subsistemas.TurretSub;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants; // Ajusta el paquete si tu Constants esta en otro lado

// TeleOp comun para las dos alianzas. NO lleva @TeleOp: los que aparecen en la Driver Station
// son TeleOpRojo y TeleOpAzul, que solo dicen su alianza y su pose inicial.
//
// Controles:
//   Gamepad 1: sticks = conducir
//   Gamepad 2: A             = encender / apagar el shooter
//              B (mantener)  = centrar la torreta; al soltar vuelve a apuntar sola
//              D-pad izq/der = correccion de punteria -1 / +1 grado
//
// Orden de periodic() cada ciclo (orden de creacion):
//   DriveSub (actualiza pose) -> GoalSelectorSub (elige punto) -> TurretSub -> LauncherSub
// Despues corren los comandos, que ya leen el punto elegido en este mismo ciclo.
@Configurable
public abstract class TeleOpBase extends CommandOpMode {

    public static boolean FIELD_CENTRIC = false; // true = field-centric; false = robot-centric

    protected DriveSub drive;
    protected GoalSelectorSub goals;
    protected TurretSub turret;
    protected LauncherSub launcher;
    protected GamepadEx driver, operator;

    protected abstract GoalSelectorSub.Alliance getAlliance(); // Cada TeleOp dice su alianza
    protected abstract Pose getStartPose(); // Y donde empieza el robot

    @Override
    public void initialize() { // Corre una vez al presionar INIT
        super.reset(); // Scheduler limpio ANTES de crear subsistemas

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) { // Bulk caching
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // ---------- Subsistemas (EL ORDEN IMPORTA) ----------
        Follower follower = Constants.createFollower(hardwareMap); // Usa el nombre que tenga tu Constants
        follower.setPose(getStartPose());
        follower.update();

        drive = new DriveSub(follower); // 1) Pose
        goals = new GoalSelectorSub(drive::getPose, getAlliance()); // 2) Punto a apuntar
        turret = new TurretSub(hardwareMap, "TurretMotor"); // 3) Torreta
        launcher = new LauncherSub(hardwareMap, "shooter", "shooter2"); // 4) Shooter

        // ---------- Gamepads ----------
        driver = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);

        // ---------- Default commands: lo que hace cada subsistema cuando nadie mas lo usa ----------
        drive.setDefaultCommand(new TeleOpDriveCommand(
                drive,
                driver::getLeftY,              // Adelante / atras (GamepadEx ya lo invierte)
                () -> -driver.getLeftX(),      // Izquierda / derecha (Pedro: +izquierda)
                () -> -driver.getRightX(),     // Giro (Pedro: +antihorario)
                () -> FIELD_CENTRIC));         // Se lee en vivo: se puede cambiar desde el panel

        turret.setDefaultCommand(new AimTurretCommand(turret, goals, drive::getPose));
        launcher.setDefaultCommand(new TrackGoalSpeedCommand(launcher, goals));

        // ---------- Botones ----------
        operator.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(LauncherCommands.toggle(launcher));

        // whenHeld: corre mientras se mantiene y se cancela al soltar. Pide TurretSub, asi que
        // interrumpe a AimTurretCommand; al soltar, el scheduler vuelve a poner el default command.
        operator.getGamepadButton(GamepadKeys.Button.B)
                .whenHeld(new RunCommand(() -> turret.setTargetAngle(0), turret));

        operator.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> AimTurretCommand.manualAimOffsetDegrees -= 1));
        operator.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> AimTurretCommand.manualAimOffsetDegrees += 1));
    }

    @Override
    public void run() { // Corre en loop despues de PLAY
        super.run(); // Scheduler: periodic + botones + comandos

        Pose pose = drive.getPose();
        telemetry.addData("Alianza", goals.getAlliance());
        telemetry.addData("Punto activo", goals.getCurrentGoal());
        telemetry.addData("Punto (x, y)", "%.1f, %.1f", goals.getGoalX(), goals.getGoalY());
        telemetry.addData("Distancia al punto (in)", goals.getDistanceInches());
        telemetry.addData("Pose X (in)", pose.x());
        telemetry.addData("Pose Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addData("Torreta angulo", turret.getCurrentAngle());
        telemetry.addData("Torreta objetivo", turret.getTargetAngle());
        telemetry.addData("Torreta lista", turret.isAtTarget());
        telemetry.addData("Offset punteria", AimTurretCommand.manualAimOffsetDegrees);
        telemetry.addData("Shooter activo", launcher.isShooterRunning());
        telemetry.addData("Vel objetivo", launcher.getTargetTicksPerSec());
        telemetry.addData("Vel actual", launcher.getTicksPerSec());
        telemetry.addData("Error vel", launcher.getTicksPerSecError());
        telemetry.addData("Potencia shooter", launcher.getAppliedPower());
        telemetry.addData("Shooter listo", launcher.isReady());
        telemetry.update();
    }
}
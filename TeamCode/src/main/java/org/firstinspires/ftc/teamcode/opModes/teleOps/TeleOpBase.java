package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.follower.Follower; // Follower de Pedro
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.hardware.lynx.LynxModule; // Bulk caching
import com.seattlesolvers.solverslib.command.CommandOpMode; // OpMode con scheduler
import com.seattlesolvers.solverslib.command.InstantCommand; // Accion de una sola vez
import com.seattlesolvers.solverslib.command.RunCommand; // Accion que corre cada ciclo
import com.seattlesolvers.solverslib.command.button.Trigger; // Evento cuando algo cambia de false a true
import com.seattlesolvers.solverslib.gamepad.GamepadEx; // Gamepad mejorado
import com.seattlesolvers.solverslib.gamepad.GamepadKeys; // Nombres de botones

import org.firstinspires.ftc.teamcode.Comandos.AimTurretCommand;
import org.firstinspires.ftc.teamcode.Comandos.HoodTrackCommand;
import org.firstinspires.ftc.teamcode.Comandos.LauncherCommands;
import org.firstinspires.ftc.teamcode.Comandos.TeleOpDriveCommand;
import org.firstinspires.ftc.teamcode.Comandos.TrackGoalSpeedCommand;
import org.firstinspires.ftc.teamcode.Subsistemas.DriveSub;
import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub;
import org.firstinspires.ftc.teamcode.Subsistemas.HoodSub;
import org.firstinspires.ftc.teamcode.Subsistemas.LauncherSub;
import org.firstinspires.ftc.teamcode.Subsistemas.TurretSub;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

import java.util.Locale;

// Base de los TeleOps. TeleOpRojo y TeleOpAzul solo dicen su alianza y su posicion de inicio.
//
// DRIVER 1 (gamepad1) - chasis:
//   Stick izq: avanzar / lado     Stick der (X): girar     (ROBOT-CENTRIC, matematicas propias)
//   Al soltar los sticks el robot frena. Pedro SOLO actualiza la pose.
// DRIVER 2 (gamepad2) - mecanismos:
//   A            : prende / apaga el shooter
//   B (mantener) : centra la torreta (0 grados)
//   D-pad izq/der: corrige la punteria -1 / +1 grado
// Lo automatico: torreta apunta sola, velocidad y hood segun la distancia, objetivo mas cercano,
// disparo en movimiento (si GoalSelectorSub.SOTM_ENABLED = true) y aviso cuando el shooter esta LISTO.
@Configurable
public abstract class TeleOpBase extends CommandOpMode {

    protected DriveSub drive;
    protected GoalSelectorSub goals;
    protected TurretSub turret;
    protected LauncherSub launcher;
    protected HoodSub hood;
    protected GamepadEx driver1, driver2;

    protected abstract Pose getStartPose();                    // Donde empieza el robot
    protected abstract GoalSelectorSub.Alliance getAlliance(); // RED o BLUE

    @Override
    public void initialize() {
        super.reset();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO); // Lee todos los sensores de una vez
        }

        // ---------- Subsistemas (EN ESTE ORDEN: primero el chasis para que la pose este al dia) ----------
        Follower follower = Constants.createFollower(hardwareMap);
        drive = new DriveSub(hardwareMap, follower);
        drive.setPose(getStartPose());
        goals = new GoalSelectorSub(drive::getPose, getAlliance());
        turret = new TurretSub(hardwareMap, "TurretMotor");
        launcher = new LauncherSub(hardwareMap, "shooter", "shooter2");
        hood = new HoodSub(hardwareMap, "hood");

        driver1 = new GamepadEx(gamepad1);
        driver2 = new GamepadEx(gamepad2);

        // ---------- Comandos automaticos (corren siempre) ----------
        drive.setDefaultCommand(new TeleOpDriveCommand(drive,
                () -> driver1.getLeftY(), () -> -driver1.getLeftX(), () -> -driver1.getRightX()));
        turret.setDefaultCommand(new AimTurretCommand(turret, goals, drive::getPose));
        launcher.setDefaultCommand(new TrackGoalSpeedCommand(launcher, goals));
        hood.setDefaultCommand(new HoodTrackCommand(hood, goals));

        // ---------- Botones del driver 2 ----------
        driver2.getGamepadButton(GamepadKeys.Button.A)
                .whenPressed(LauncherCommands.toggle(launcher));
        driver2.getGamepadButton(GamepadKeys.Button.B)
                .whenHeld(new RunCommand(() -> turret.setTargetAngle(0), turret)); // Al soltar vuelve el autoapuntado
        driver2.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
                .whenPressed(new InstantCommand(() -> AimTurretCommand.manualAimOffsetDegrees -= 1));
        driver2.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
                .whenPressed(new InstantCommand(() -> AimTurretCommand.manualAimOffsetDegrees += 1));

        // ---------- Aviso: el shooter paso a LISTO -> los dos controles vibran ----------
        new Trigger(launcher::isReady)
                .whenActive(new InstantCommand(() -> {
                    gamepad1.rumble(250);
                    gamepad2.rumble(250);
                }));
    }

    @Override
    public void run() {
        super.run(); // Corre el scheduler (subsistemas, comandos y botones)

        Pose p = drive.getPose();
        telemetry.addData("Alianza", getAlliance());
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Objetivo", "%d  distancia %.1f in", goals.getCurrentGoal(), goals.getDistanceInches());
        telemetry.addData("SOTM", GoalSelectorSub.SOTM_ENABLED
                ? String.format(Locale.US, "ON  adelanto %.1f°", goals.getLeadAngleDegrees()) : "off");
        telemetry.addData("Torreta", "%.1f° -> %.1f°  (offset %.0f°)",
                turret.getCurrentAngle(), turret.getTargetAngle(), AimTurretCommand.manualAimOffsetDegrees);
        telemetry.addData("Shooter", launcher.isShooterRunning()
                ? (launcher.isReady() ? "LISTO" : "ACELERANDO") : "APAGADO");
        telemetry.addData("Velocidad", "%.0f / %.0f ticks/s", launcher.getTicksPerSec(), launcher.getTargetTicksPerSec());
        telemetry.addData("Hood", "%.1f°", hood.getLaunchAngleDeg());
        telemetry.addData("Voltaje", "%.2f V", launcher.getVoltaje());
        telemetry.update();
    }
}
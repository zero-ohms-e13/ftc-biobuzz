package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.robotcore.eventloop.opmode.TeleOp; // Anotacion de TeleOp

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Para la alianza

@Configurable
@TeleOp(name = "TeleOp ROJO", group = "Zero-Ohms")
public class TeleOpRojo extends TeleOpBase {

    // Pose inicial en ROJO (pulgadas y grados, sistema de Pedro). Espejo de la azul: confirmala en el campo.
    public static double START_X = 97.022, START_Y = 76.308, START_HEADING_DEG = 0;

    @Override
    protected GoalSelectorSub.Alliance getAlliance() { return GoalSelectorSub.Alliance.RED; }

    @Override
    protected Pose getStartPose() { return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)); }
}
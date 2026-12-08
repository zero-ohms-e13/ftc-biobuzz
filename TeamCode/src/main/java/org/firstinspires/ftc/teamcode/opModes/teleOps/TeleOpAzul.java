package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.robotcore.eventloop.opmode.TeleOp; // Anotacion de TeleOp

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub; // Para la alianza

@Configurable
@TeleOp(name = "TeleOp AZUL", group = "Zero-Ohms")
public class TeleOpAzul extends TeleOpBase {

    // Pose inicial en AZUL (pulgadas y grados, sistema de Pedro). Es la que ya tenias.
    public static double START_X = 44.478, START_Y = 76.308, START_HEADING_DEG = 180;

    @Override
    protected GoalSelectorSub.Alliance getAlliance() { return GoalSelectorSub.Alliance.BLUE; }

    @Override
    protected Pose getStartPose() { return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)); }
}
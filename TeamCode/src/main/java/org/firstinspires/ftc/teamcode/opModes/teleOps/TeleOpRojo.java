package org.firstinspires.ftc.teamcode.opModes.teleOps; // Carpeta donde vive este archivo

import com.bylazar.configurables.annotations.Configurable; // Variables static editables desde el panel
import com.pedropathing.math.Pose; // x, y, heading
import com.qualcomm.robotcore.eventloop.opmode.TeleOp; // Para que aparezca en el Driver Station

import org.firstinspires.ftc.teamcode.Subsistemas.GoalSelectorSub;

// TeleOp de la alianza ROJA: todo lo hace TeleOpBase; aqui solo va la alianza y la posicion de inicio.
@Configurable
@TeleOp(name = "TeleOp Rojo", group = "Zero-Ohms")
public class TeleOpRojo extends TeleOpBase {

    public static double START_X = 97.022, START_Y = 76.308, START_HEADING_DEG = 0; // Pulgadas y grados de Pedro

    @Override
    protected Pose getStartPose() { return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)); }

    @Override
    protected GoalSelectorSub.Alliance getAlliance() { return GoalSelectorSub.Alliance.RED; }
}
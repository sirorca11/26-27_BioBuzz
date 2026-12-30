package org.firstinspires.ftc.teamcode.BioBuzz;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Blue Driver Controlled", group = "BioBuzz")
public class BlueDriverControlled extends TurretDriverControlled {
    // Blue alliance starting position (x, y in inches, heading in degrees)
    public static double START_X = 124.0;
    public static double START_Y = 20.0;
    public static double hi = 0.0;
    public static double START_HEADING_DEG = 180.0;

    @Override
    protected Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    @Override
    protected double aimX() {
        return 84.0;
    }
}

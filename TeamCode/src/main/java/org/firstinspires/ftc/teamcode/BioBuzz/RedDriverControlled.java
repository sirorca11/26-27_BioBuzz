package org.firstinspires.ftc.teamcode.BioBuzz;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Red Driver Controlled", group = "BioBuzz")
public class RedDriverControlled extends TurretDriverControlled {
    // Red alliance starting position (x, y in inches, heading in degrees)
    public static double START_X = 20.0;
    public static double START_Y = 20.0;
    public static double START_HEADING_DEG = 0.0;

    @Override
    protected Pose startPose() {
        return new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    @Override
    protected double aimX() {
        return 57.5;
    }
}

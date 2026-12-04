package org.firstinspires.ftc.teamcode.Limelight;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.hardware.Robot;

/**
 * Shows what the Limelight relocalizer sees and does. Drive with gamepad1 (robot-centric) and point
 * the camera at tags.
 *
 * First-time check of the coordinate conversion: place the robot at a known spot (e.g. a field
 * corner tile), set LimelightConfig.ENABLED = false, and compare "vision pose" with where the robot
 * really is in Pedro coordinates. If it is rotated by a quarter turn, adjust
 * LimelightConfig.FIELD_TO_PEDRO_ROTATION_DEG. Then re-enable and watch the corrections.
 */
@TeleOp(name = "Limelight Relocalization Debug", group = "Debug")
public class LimelightRelocalizationDebug extends OpMode {
    @Override
    public void init() {
        Robot.INSTANCE.init(hardwareMap, telemetry, gamepad1, gamepad2);
    }

    @Override
    public void loop() {
        for (LynxModule hub : Robot.INSTANCE.getHubs()) hub.clearBulkCache();

        Robot.INSTANCE.getFollower().manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
                -gamepad1.right_stick_x);
        Robot.INSTANCE.read(); // follower.update() + Limelight relocalization

        LimelightRelocalizer relocalizer = Robot.INSTANCE.getRelocalizer();
        Pose pose = Robot.INSTANCE.getFollower().pose();

        telemetry.addData("Pedro pose", "x %.1f  y %.1f  h %.1f°",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("status", relocalizer.getStatus());
        LimelightPoseEstimate estimate = relocalizer.getLastEstimate();
        telemetry.addData("vision pose", estimate == null ? "none yet" : estimate.toString());
        telemetry.addData("vision heading used", estimate != null && estimate.headingFromVision);
        telemetry.addData("corrections applied", relocalizer.getAppliedCount());
        telemetry.addData("last correction", "%.2f in, %.2f°",
                relocalizer.getLastCorrectionInches(), relocalizer.getLastCorrectionDegrees());
        telemetry.update();
    }
}

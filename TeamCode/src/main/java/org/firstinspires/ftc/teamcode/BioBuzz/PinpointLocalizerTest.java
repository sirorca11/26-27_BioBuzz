package org.firstinspires.ftc.teamcode.BioBuzz;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/**
 * Simply testing the performance capability of qwen-3-coder-next at q4. Don't mind this.
 * Simple test opmode for the Pinpoint localizer.
 * Use this to verify your Pinpoint is working and tracking correctly.
 *
 * Press A to reset position to (0,0,0)
 * Press B to recalibrate IMU
 */
@TeleOp(name = "Pinpoint Localizer Test", group = "Test")
public class PinpointLocalizerTest extends OpMode {

    private GoBildaPinpointDriver pinpoint;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void init() {
        // Get the Pinpoint from hardware map - change "pinpoint" to match your config
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Configure the sensor - this matches what the tuner does
        // If you're using custom pods, uncomment and set your scalar:
        // pinpoint.setEncoderResolution(13.26291192f, DistanceUnit.INCH);

        // Set initial position (start at origin)
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));

        telemetry.addData("Status", "Pinpoint initialized");
        telemetry.addData("Hardware Name", pinpoint.getDeviceName());
        telemetry.update();
    }

    @Override
    public void init_loop() {
        // Wait for init to complete
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {
        // Update the pinpoint
        pinpoint.update();

        // Get current position
        Pose2D pose = pinpoint.getPosition();

        // Display telemetry
        telemetry.addData("Status", "Running");
        telemetry.addData("Time", String.format("%.2f", timer.seconds()));
        telemetry.addData("X (in)", String.format("%.2f", pose.getX(DistanceUnit.INCH)));
        telemetry.addData("Y (in)", String.format("%.2f", pose.getY(DistanceUnit.INCH)));
        telemetry.addData("Heading (deg)", String.format("%.2f", pose.getHeading(AngleUnit.DEGREES)));

        // Show velocity info (optional)
        telemetry.addData("Vel X (in/s)", String.format("%.2f", pinpoint.getVelX(DistanceUnit.INCH)));
        telemetry.addData("Vel Y (in/s)", String.format("%.2f", pinpoint.getVelY(DistanceUnit.INCH)));
        telemetry.addData("Vel Heading (deg/s)", String.format("%.2f", Math.toDegrees(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS))));

        telemetry.addData("\nControls:", "");
        telemetry.addData("  A", "Reset position to (0,0,0)");
        telemetry.addData("  B", "Recalibrate IMU");

        // Handle gamepad inputs
        if (gamepad1.a) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, 0, 0, AngleUnit.DEGREES, 0));
            telemetry.addData("Action", "Position reset");
        }

        if (gamepad1.b) {
            pinpoint.recalibrateIMU();
            telemetry.addData("Action", "IMU recalibrating...");
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        // Nothing special needed on stop
    }
}
package org.firstinspires.ftc.teamcode.BioBuzz;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Flywheel Tuner OpMode
 * Automatically tunes PIDF coefficients by measuring recovery time after a disturbance.
 *
 * How it works:
 * 1. Sets the flywheel to a target velocity
 * 2. Applies a brief reverse "kick" to slow it down
 * 3. Measures how long it takes to recover to within tolerance of target velocity
 * 4. Adjusts PIDF values using a local search approach to minimize recovery time
 * 5. Repeats until convergence or max iterations reached
 */
@TeleOp(name = "Flywheel Tuner", group = "Tuning")
public class AutomaticFlywheelTuner extends LinearOpMode {

    // Configuration - adjust these for your flywheel
    private static final String MOTOR_NAME = "flywheel";  // Hardware map name of your flywheel motor
    private static final double TARGET_VELOCITY = 5000;   // Target velocity in encoder ticks per second
    private static final double KICK_POWER = -0.2;        // Power to apply for disturbance (negative to slow down)
    private static final double KICK_DURATION_MS = 100;   // Duration of disturbance in milliseconds
    private static final double RECOVERY_TIMEOUT_MS = 2000; // Max time to wait for recovery
    private static final double TOLERANCE = 100;          // Velocity tolerance in ticks/sec for "recovered"
    private static final int MAX_ITERATIONS = 20;         // Max tuning iterations
    private static final double LEARNING_RATE = 0.15;     // How much to adjust coefficients each iteration

    // Hardware
    private DcMotorEx flywheel;
    private ElapsedTime timer;

    // Tuning state
    private int iteration = 0;
    private double bestRecoveryTime = Double.MAX_VALUE;
    private boolean tuningComplete = false;

    // Current best values (will be tuned)
    private double bestKp = 0.0001;
    private double bestKi = 0;
    private double bestKd = 0.00001;
    private double bestKf = 0.0001;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize hardware
        flywheel = (DcMotorEx) hardwareMap.get(DcMotor.class, MOTOR_NAME);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        timer = new ElapsedTime();

        telemetry.addData("Status", "Initialized. Press PLAY to start tuning.");
        telemetry.addData("Target Velocity", String.format("%.0f ticks/s", TARGET_VELOCITY));
        telemetry.addData("Max Iterations", MAX_ITERATIONS);
        telemetry.update();

        // Wait for start
        waitForStart();

        // Reset tuning state
        iteration = 0;
        bestRecoveryTime = Double.MAX_VALUE;
        tuningComplete = false;
        bestKp = 0.0001;
        bestKi = 0;
        bestKd = 0.00001;
        bestKf = 0.0001;

        applyCoefficients(bestKp, bestKi, bestKd, bestKf);

        // Main tuning loop
        while (opModeIsActive() && !tuningComplete) {
            telemetry.addData("Iteration", iteration + 1 + " / " + MAX_ITERATIONS);

            // Test current coefficients
            double recoveryTime = testRecovery();

            telemetry.addData("Recovery Time", String.format("%.1f ms", recoveryTime));

            if (recoveryTime < bestRecoveryTime) {
                bestRecoveryTime = recoveryTime;
                telemetry.addData("Status", "NEW BEST! Saving coefficients...");
            } else {
                telemetry.addData("Status", "Adjusting coefficients...");
                // Use local search to adjust coefficients
                adjustCoefficients(recoveryTime);
            }

            applyCoefficients(bestKp, bestKi, bestKd, bestKf);

            iteration++;

            if (iteration >= MAX_ITERATIONS) {
                tuningComplete = true;
                telemetry.addData("Status", "Tuning Complete!");
            }

            telemetry.addData("Current Kp", String.format("%.6f", bestKp));
            telemetry.addData("Current Ki", String.format("%.6f", bestKi));
            telemetry.addData("Current Kd", String.format("%.6f", bestKd));
            telemetry.addData("Current Kf", String.format("%.6f", bestKf));
            telemetry.addData("Best Recovery Time", String.format("%.1f ms", bestRecoveryTime));
            telemetry.update();

            // Small delay to allow telemetry to update
            sleep(50);
        }

        // Show results
        showResults();

        // Keep showing results until stop
        while (opModeIsActive()) {
            sleep(100);
        }
    }

    /**
     * Tests recovery time by applying a disturbance and measuring recovery.
     * Returns recovery time in milliseconds, or RECOVERY_TIMEOUT_MS if timeout.
     */
    private double testRecovery() {
        // Reset motor and set target velocity
        flywheel.setVelocity(TARGET_VELOCITY);

        // Wait for motor to reach target velocity
        timer.reset();
        while (Math.abs(flywheel.getVelocity() - TARGET_VELOCITY) > TOLERANCE * 2 && timer.milliseconds() < 500) {
            if (isStopRequested()) return 0;
            telemetry.addData("Spinning up...", String.format("Velocity: %.0f", flywheel.getVelocity()));
            telemetry.update();
        }

        // Apply disturbance (reverse kick)
        flywheel.setPower(KICK_POWER);
        timer.reset();
        while (timer.milliseconds() < KICK_DURATION_MS) {
            if (isStopRequested()) return 0;
        }

        // Turn off kick and measure recovery
        flywheel.setVelocity(TARGET_VELOCITY);
        timer.reset();

        while (timer.milliseconds() < RECOVERY_TIMEOUT_MS) {
            double velocity = flywheel.getVelocity();
            double error = Math.abs(velocity - TARGET_VELOCITY);

            telemetry.addData("Recovery...", String.format("Velocity: %.0f, Error: %.1f", velocity, error));
            telemetry.update();

            if (error <= TOLERANCE) {
                return timer.milliseconds();
            }

            if (isStopRequested()) return 0;
        }

        // Timeout - return max time
        return RECOVERY_TIMEOUT_MS;
    }

    /**
     * Adjusts coefficients using a simple local search.
     * Tries perturbing each coefficient and keeps the direction that improves recovery time.
     */
    private void adjustCoefficients(double currentRecoveryTime) {
        // Try different Kp values
        double[] kPValues = {bestKp * (1 - LEARNING_RATE), bestKp, bestKp * (1 + LEARNING_RATE)};
        double bestScore = currentRecoveryTime;
        double bestKp = this.bestKp;

        for (double kp : kPValues) {
            if (kp <= 0) continue;
            double time = testRecoveryWithCoefficients(kp, bestKi, bestKd, bestKf);
            if (time < bestScore) {
                bestScore = time;
                bestKp = kp;
            }
        }

        // Try different Kd values
        double[] kDValues = {bestKd * (1 - LEARNING_RATE), bestKd, bestKd * (1 + LEARNING_RATE)};
        double bestKd = this.bestKd;

        for (double kd : kDValues) {
            if (kd <= 0) continue;
            double time = testRecoveryWithCoefficients(bestKp, bestKi, kd, bestKf);
            if (time < bestScore) {
                bestScore = time;
                bestKd = kd;
            }
        }

        // Try different Kf values
        double[] kFValues = {bestKf * (1 - LEARNING_RATE), bestKf, bestKf * (1 + LEARNING_RATE)};
        double bestKf = this.bestKf;

        for (double kf : kFValues) {
            if (kf <= 0) continue;
            double time = testRecoveryWithCoefficients(bestKp, bestKi, bestKd, kf);
            if (time < bestScore) {
                bestScore = time;
                bestKf = kf;
            }
        }

        this.bestKp = bestKp;
        this.bestKd = bestKd;
        this.bestKf = bestKf;
    }

    /**
     * Helper to test recovery with specific coefficients without saving them.
     */
    private double testRecoveryWithCoefficients(double kp, double ki, double kd, double kf) {
        applyCoefficients(kp, ki, kd, kf);
        double result = testRecovery();
        // Restore best coefficients after testing
        applyCoefficients(bestKp, bestKi, bestKd, bestKf);
        return result;
    }

    /**
     * Applies PIDF coefficients to the flywheel motor.
     */
    private void applyCoefficients(double kp, double ki, double kd, double kf) {
        // For RUN_USING_ENCODER mode, we use velocity PIDF
        flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(kp, ki, kd, kf));
    }

    /**
     * Displays the final tuning results.
     */
    private void showResults() {
        telemetry.clear();
        telemetry.addData("=== TUNING COMPLETE ===", "");
        telemetry.addData("Best Kp", String.format("%.6f", bestKp));
        telemetry.addData("Best Ki", String.format("%.6f", bestKi));
        telemetry.addData("Best Kd", String.format("%.6f", bestKd));
        telemetry.addData("Best Kf", String.format("%.6f", bestKf));
        telemetry.addData("Best Recovery Time", String.format("%.1f ms", bestRecoveryTime));
        telemetry.addData("Iterations", iteration);
        telemetry.addData("", "Press STOP to exit");
        telemetry.update();
    }
}

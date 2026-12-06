package org.firstinspires.ftc.teamcode.opmode.debug

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.DcMotor.RunMode
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior
import com.qualcomm.robotcore.hardware.DcMotorEx
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction
import com.qualcomm.robotcore.util.Range
import org.firstinspires.ftc.teamcode.hardware.Names
import kotlin.math.abs

/**
 * Standalone shooter bench: exercise the two launcher motors in isolation, with
 * nothing else plugged in. Direct hardwareMap access -- no [org.firstinspires.ftc.teamcode.hardware.Robot],
 * no subsystems, no drivetrain, no PID -- so it only needs the `sl` and `sr` devices in the
 * config. Everything is open-loop: dpad steps a single shared power to both motors and you read back
 * each motor's velocity.
 *
 * Controls (gamepad1):
 *  - dpad up / down     : shared flywheel power +/- 0.05 (never negative -- use the bumpers to reverse)
 *  - A (cross)          : immediate shooter stop (power -> 0)
 *  - left / right bumper : toggle LEFT / RIGHT motor direction (same commanded power)
 *  - B (circle)         : toggle BRAKE / FLOAT zero-power behavior (both motors)
 */
@TeleOp(name = "Shooter Bench", group = "Debug")
class ShooterBench : OpMode() {
    private val left by lazy { hardwareMap.get(DcMotorEx::class.java, Names.Motors.Launcher.leftMotor) }
    private val right by lazy { hardwareMap.get(DcMotorEx::class.java, Names.Motors.Launcher.rightMotor) }

    private var sharedPower = 0.0

    // Start matching the Launcher subsystem's directions so "no toggles" == real robot behavior.
    private var leftForward = true
    private var rightForward = false
    private var brakeMode = true

    private var lastUp = false
    private var lastDown = false
    private var lastLb = false
    private var lastRb = false
    private var lastA = false
    private var lastB = false

    override fun init() {
        listOf(left, right).forEach {
            it.mode = RunMode.STOP_AND_RESET_ENCODER
            it.mode = RunMode.RUN_WITHOUT_ENCODER
            it.power = 0.0
        }
        applyMotorDirections()
        applyBrakeMode()
    }

    override fun loop() {
        // --- shared flywheel power (rising-edge stepping so a held dpad doesn't ramp away) ---
        if (gamepad1.dpad_up && !lastUp) sharedPower += POWER_STEP
        if (gamepad1.dpad_down && !lastDown) sharedPower -= POWER_STEP
        if (gamepad1.a && !lastA) sharedPower = 0.0 // immediate stop
        sharedPower = Range.clip(sharedPower, 0.0, 1.0)

        // --- per-motor direction toggles (commanded power stays the same) ---
        if (gamepad1.left_bumper && !lastLb) { leftForward = !leftForward; applyMotorDirections() }
        if (gamepad1.right_bumper && !lastRb) { rightForward = !rightForward; applyMotorDirections() }

        // --- brake / float toggle ---
        if (gamepad1.b && !lastB) { brakeMode = !brakeMode; applyBrakeMode() }

        // --- write hardware ---
        left.power = sharedPower
        right.power = sharedPower

        // --- telemetry ---
        telemetry.addData("shared power", "%.2f", sharedPower)
        telemetry.addData("left  dir / vel(tps)", "%s / %.0f", dirLabel(leftForward), left.velocity)
        telemetry.addData("right dir / vel(tps)", "%s / %.0f", dirLabel(rightForward), right.velocity)
        telemetry.addData("avg |vel| (tps)", "%.0f", (abs(left.velocity) + abs(right.velocity)) / 2.0)
        telemetry.addData("zero-power", if (brakeMode) "BRAKE" else "FLOAT")
        telemetry.addLine()
        telemetry.addLine("dpad U/D: power | A: stop | LB/RB: rev L/R motor | B: brake/float")

        lastUp = gamepad1.dpad_up
        lastDown = gamepad1.dpad_down
        lastLb = gamepad1.left_bumper
        lastRb = gamepad1.right_bumper
        lastA = gamepad1.a
        lastB = gamepad1.b
    }

    override fun stop() {
        left.power = 0.0
        right.power = 0.0
    }

    private fun applyMotorDirections() {
        left.direction = if (leftForward) Direction.FORWARD else Direction.REVERSE
        right.direction = if (rightForward) Direction.FORWARD else Direction.REVERSE
    }

    private fun applyBrakeMode() {
        val behavior = if (brakeMode) ZeroPowerBehavior.BRAKE else ZeroPowerBehavior.FLOAT
        left.zeroPowerBehavior = behavior
        right.zeroPowerBehavior = behavior
    }

    private fun dirLabel(forward: Boolean) = if (forward) "FWD" else "REV"

    companion object {
        private const val POWER_STEP = 0.05
    }
}

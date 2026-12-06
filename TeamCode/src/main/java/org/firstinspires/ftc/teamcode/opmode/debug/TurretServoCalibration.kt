package org.firstinspires.ftc.teamcode.opmode.debug

import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.Range
import org.firstinspires.ftc.teamcode.hardware.Names
import org.firstinspires.ftc.teamcode.hardware.subsystem.Turret

/**
 * Calibrate the two-servo turret. Both servos are always driven together (exactly as the [Turret]
 * subsystem drives them, through [Turret.rightServoPosition]), so they never fight each other. Only
 * needs the `turretL` and `turretR` servos in the config.
 *
 * Calibration steps:
 *  1. Check the right servo's direction: nudge the position a little. If the servos fight (buzz,
 *     stall, get hot) toggle RIGHT_SERVO_REVERSED with X.
 *  2. Trim: at rest, adjust the right servo trim (dpad left/right) until the pair is quiet.
 *  3. Zero: move the turret until it points straight forward and press A -- that position becomes
 *     SERVO_POSITION_AT_ZERO.
 *  4. Scale: press Y to jump to +90 deg on the current calibration. If the turret is not 90 deg left
 *     of forward, adjust TURRET_DEG_PER_SERVO_POSITION (bumpers) until it is. If it went right
 *     instead, set ANGLE_SIGN = -1 on the dashboard.
 *  5. Copy the numbers shown on the screen into Turret's companion object.
 *
 * Controls (gamepad1):
 *  - left stick X        : move turret (coarse)
 *  - dpad up / down      : move turret (fine, +/- 0.002)
 *  - dpad right / left   : right servo trim +/- 0.002
 *  - X                   : toggle RIGHT_SERVO_REVERSED
 *  - A                   : set the current position as SERVO_POSITION_AT_ZERO
 *  - Y / B               : go to +90 deg / 0 deg using the current calibration
 *  - right / left bumper : TURRET_DEG_PER_SERVO_POSITION +/- 5
 */
@TeleOp(name = "Turret Servo Calibration", group = "Debug")
class TurretServoCalibration : OpMode() {
    private val left by lazy { hardwareMap.get(Servo::class.java, Names.Servos.Turret.leftServo) }
    private val right by lazy { hardwareMap.get(Servo::class.java, Names.Servos.Turret.rightServo) }

    private var position = Turret.SERVO_POSITION_AT_ZERO

    private var lastDpadLeft = false
    private var lastDpadRight = false
    private var lastX = false
    private var lastA = false
    private var lastY = false
    private var lastB = false
    private var lastLb = false
    private var lastRb = false

    override fun init() {
        left.direction = Servo.Direction.FORWARD
        right.direction = Servo.Direction.FORWARD
        telemetry.addLine("Turret will move to SERVO_POSITION_AT_ZERO on start. Keep clear.")
    }

    override fun loop() {
        position -= gamepad1.left_stick_x * COARSE_RATE
        if (gamepad1.dpad_up) position += FINE_STEP
        if (gamepad1.dpad_down) position -= FINE_STEP

        if (gamepad1.dpad_right && !lastDpadRight) Turret.RIGHT_SERVO_TRIM += FINE_STEP
        if (gamepad1.dpad_left && !lastDpadLeft) Turret.RIGHT_SERVO_TRIM -= FINE_STEP
        if (gamepad1.x && !lastX) Turret.RIGHT_SERVO_REVERSED = !Turret.RIGHT_SERVO_REVERSED
        if (gamepad1.a && !lastA) Turret.SERVO_POSITION_AT_ZERO = position
        if (gamepad1.y && !lastY) position = Turret.angleToServoPosition(90.0)
        if (gamepad1.b && !lastB) position = Turret.angleToServoPosition(0.0)
        if (gamepad1.right_bumper && !lastRb) Turret.TURRET_DEG_PER_SERVO_POSITION += SCALE_STEP
        if (gamepad1.left_bumper && !lastLb) Turret.TURRET_DEG_PER_SERVO_POSITION -= SCALE_STEP

        position = Range.clip(position, 0.0, 1.0)
        val rightPosition = Turret.rightServoPosition(position)
        left.position = position
        right.position = rightPosition

        val angle = Turret.ANGLE_SIGN * (position - Turret.SERVO_POSITION_AT_ZERO) *
            Turret.TURRET_DEG_PER_SERVO_POSITION

        telemetry.addData("left / right position", "%.3f / %.3f", position, rightPosition)
        telemetry.addData("turret angle (current calibration)", "%.1f deg", angle)
        telemetry.addLine()
        telemetry.addData("SERVO_POSITION_AT_ZERO", "%.3f", Turret.SERVO_POSITION_AT_ZERO)
        telemetry.addData("TURRET_DEG_PER_SERVO_POSITION", "%.1f", Turret.TURRET_DEG_PER_SERVO_POSITION)
        telemetry.addData("RIGHT_SERVO_REVERSED", Turret.RIGHT_SERVO_REVERSED)
        telemetry.addData("RIGHT_SERVO_TRIM", "%.3f", Turret.RIGHT_SERVO_TRIM)
        telemetry.addData("ANGLE_SIGN", Turret.ANGLE_SIGN)
        telemetry.addLine()
        telemetry.addLine("stick/dpad U-D: move | dpad L-R: trim | X: reverse right | A: set zero")
        telemetry.addLine("Y: go +90 | B: go 0 | bumpers: deg per position")

        lastDpadLeft = gamepad1.dpad_left
        lastDpadRight = gamepad1.dpad_right
        lastX = gamepad1.x
        lastA = gamepad1.a
        lastY = gamepad1.y
        lastB = gamepad1.b
        lastLb = gamepad1.left_bumper
        lastRb = gamepad1.right_bumper
    }

    companion object {
        private const val COARSE_RATE = 0.005
        private const val FINE_STEP = 0.002
        private const val SCALE_STEP = 5.0
    }
}

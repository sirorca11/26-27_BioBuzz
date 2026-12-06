package org.firstinspires.ftc.teamcode.opmode.debug

import com.qualcomm.hardware.lynx.LynxModule
import com.qualcomm.robotcore.eventloop.opmode.OpMode
import com.qualcomm.robotcore.eventloop.opmode.TeleOp
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.CRServo
import org.firstinspires.ftc.teamcode.hardware.Globals
import org.firstinspires.ftc.teamcode.hardware.Names
import org.firstinspires.ftc.teamcode.hardware.subsystem.Turret
import kotlin.math.max
import kotlin.math.min

/**
 * Calibrate and test the two-CR-servo turret. Needs only `turretL`, `turretR` (CR servos) and
 * `turretEnc` (the Axon analog feedback) in the config -- no drivetrain, no Robot.init().
 *
 * Both servos always get the same power (right one flipped per RIGHT_SERVO_REVERSED), so they never
 * fight. Settings changed here are live but NOT saved: copy them into Turret's companion object.
 *
 * Steps:
 *  1. Direction: push the left stick a little. If the servos fight (buzz, stall, get hot) or the
 *     turret barely moves, press X to toggle RIGHT_SERVO_REVERSED.
 *  2. Feedback range: turn the servo through a few full turns and read "min / max V seen". Set
 *     FEEDBACK_MAX_VOLTAGE (dashboard) to the max.
 *  3. Sign: push the stick RIGHT (positive power). The turret angle must INCREASE; if it decreases,
 *     set ANGLE_SIGN = -1 (dashboard).
 *  4. Gear ratio: set SERVO_TURNS_PER_TURRET_TURN (dashboard) from your gear teeth. Check by turning
 *     the turret 90 deg by hand-ish (stick) and confirming the angle reads ~90.
 *  5. Zero: point the turret straight forward and press A (sets SERVO_ZERO_OFFSET_DEG).
 *  6. Closed loop: RIGHT BUMPER toggles the real controller. dpad up = 0, dpad left = +90,
 *     dpad right = -90. Tune kP/kV/kStatic on the dashboard until it moves cleanly and holds.
 *
 * Controls (gamepad1):
 *  - left stick X : open-loop power (max 0.5) -- only when closed loop is OFF
 *  - X            : toggle RIGHT_SERVO_REVERSED
 *  - A            : set current position as straight forward (SERVO_ZERO_OFFSET_DEG)
 *  - right bumper : toggle closed-loop control
 *  - dpad up / left / right : closed-loop target 0 / +90 / -90 deg
 *  - B            : stop (closed loop off, power 0)
 */
@TeleOp(name = "Turret Servo Calibration", group = "Debug")
class TurretServoCalibration : OpMode() {
    private val hubs by lazy { hardwareMap.getAll(LynxModule::class.java) }
    private val left by lazy { hardwareMap.get(CRServo::class.java, Names.Servos.Turret.leftServo) }
    private val right by lazy { hardwareMap.get(CRServo::class.java, Names.Servos.Turret.rightServo) }
    private val feedback by lazy { hardwareMap.get(AnalogInput::class.java, Names.AnalogDevices.Turret.feedback) }

    private lateinit var turret: Turret

    private var closedLoop = false
    private var minVoltage = Double.MAX_VALUE
    private var maxVoltage = 0.0

    private var lastX = false
    private var lastA = false
    private var lastRb = false

    override fun init() {
        // No Robot.init() here, so Robot.telemetry doesn't exist; keep the turret's debug lines off.
        Globals.DEBUG_TELEMETRY = false
        hubs.forEach { it.bulkCachingMode = LynxModule.BulkCachingMode.MANUAL }

        turret = Turret(left, right, feedback)
        turret.reset()
        telemetry.addLine("Turret will move when you push the stick or enable closed loop. Keep clear.")
    }

    override fun loop() {
        hubs.forEach { it.clearBulkCache() }
        turret.read()

        if (gamepad1.x && !lastX) Turret.RIGHT_SERVO_REVERSED = !Turret.RIGHT_SERVO_REVERSED
        if (gamepad1.a && !lastA) {
            Turret.SERVO_ZERO_OFFSET_DEG = Turret.feedbackToServoDegrees(turret.feedbackVoltage)
            turret.reset() // re-acquire the angle around the new zero
        }
        if (gamepad1.right_bumper && !lastRb) {
            closedLoop = !closedLoop
            if (closedLoop) turret.setTargetAngle(turret.currentAngle)
        }
        if (gamepad1.b) closedLoop = false

        if (gamepad1.dpad_up) turret.setTargetAngle(0.0)
        if (gamepad1.dpad_left) turret.setTargetAngle(90.0)
        if (gamepad1.dpad_right) turret.setTargetAngle(-90.0)

        // update() unwraps + filters the angle and computes the closed-loop power.
        turret.update()

        // Written directly (not turret.write()) so switching between open and closed loop never
        // skips a write because of the subsystem's change-threshold.
        val power = when {
            closedLoop -> turret.power
            gamepad1.b -> 0.0
            else -> gamepad1.left_stick_x * OPEN_LOOP_MAX_POWER
        }
        left.power = power
        right.power = if (Turret.RIGHT_SERVO_REVERSED) -power else power

        val v = turret.feedbackVoltage
        minVoltage = min(minVoltage, v)
        maxVoltage = max(maxVoltage, v)

        telemetry.addLine(if (closedLoop) "CLOSED LOOP: ON" else "CLOSED LOOP: off (stick = open-loop power)")
        telemetry.addData("turret angle (deg)", "%.1f", turret.currentAngle)
        telemetry.addData("target (deg)", "%.1f", turret.targetAngle)
        telemetry.addData("closed-loop power", "%.2f", turret.power)
        telemetry.addLine()
        telemetry.addData("feedback (V)", "%.3f", v)
        telemetry.addData("min / max V seen", "%.3f / %.3f", minVoltage, maxVoltage)
        telemetry.addData("servo horn angle (deg)", "%.1f", Turret.feedbackToServoDegrees(v))
        telemetry.addLine()
        telemetry.addData("SERVO_ZERO_OFFSET_DEG", "%.1f", Turret.SERVO_ZERO_OFFSET_DEG)
        telemetry.addData("FEEDBACK_MAX_VOLTAGE", "%.3f", Turret.FEEDBACK_MAX_VOLTAGE)
        telemetry.addData("SERVO_TURNS_PER_TURRET_TURN", "%.3f", Turret.SERVO_TURNS_PER_TURRET_TURN)
        telemetry.addData("ANGLE_SIGN", Turret.ANGLE_SIGN)
        telemetry.addData("RIGHT_SERVO_REVERSED", Turret.RIGHT_SERVO_REVERSED)
        telemetry.addLine()
        telemetry.addLine("stick: power | X: reverse right | A: set zero | RB: closed loop | B: stop")
        telemetry.addLine("closed loop targets -- dpad up: 0 | left: +90 | right: -90")

        lastX = gamepad1.x
        lastA = gamepad1.a
        lastRb = gamepad1.right_bumper
    }

    override fun stop() {
        left.power = 0.0
        right.power = 0.0
    }

    companion object {
        private const val OPEN_LOOP_MAX_POWER = 0.5
    }
}

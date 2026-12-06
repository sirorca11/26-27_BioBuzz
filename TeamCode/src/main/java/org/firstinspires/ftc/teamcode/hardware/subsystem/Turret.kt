package org.firstinspires.ftc.teamcode.hardware.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.qualcomm.robotcore.hardware.Servo
import com.qualcomm.robotcore.util.Range
import org.firstinspires.ftc.teamcode.control.ShooterModel
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.hardware.Globals
import org.firstinspires.ftc.teamcode.hardware.ISubsystem
import org.firstinspires.ftc.teamcode.hardware.Robot
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot

/**
 * Two-servo turret. Two positional servos drive the turret gear together, so both are always
 * commanded to the same turret angle. The servos do their own closed-loop position control, so
 * there is no encoder, no PID, and no motion profile here: a turret angle maps linearly to a servo
 * position ([angleToServoPosition]) and that position is written to both servos.
 *
 * The servos are usually mounted facing each other on the turret gear, so one of them spins the
 * opposite way for the same turret motion. [RIGHT_SERVO_REVERSED] mirrors the right servo's position
 * (`1 - p`) to handle that, and [RIGHT_SERVO_TRIM] removes any small mismatch between the two horns so
 * they don't fight each other (a buzzing, hot servo pair means the trim is off).
 *
 * Servos give no position feedback, so [currentAngle] is an *estimate*: it moves toward
 * [targetAngle] at [SERVO_SPEED_DEG_S]. That is only used for [isAtTarget] and telemetry.
 *
 * When aiming at the goal, [face] leads a moving target using the real chassis velocity and the
 * shooter's own computed ball speed for time-of-flight, so aim and shot share one physics model.
 *
 * Calibrate on the robot with "Turret Servo Calibration" (opmode/debug): find the servo position
 * that points the turret straight forward ([SERVO_POSITION_AT_ZERO]), set the right servo's trim and
 * direction, and confirm [TURRET_DEG_PER_SERVO_POSITION] and [ANGLE_SIGN].
 */
@Configurable
class Turret(
    val leftServo: Servo,
    val rightServo: Servo,
    private val timeSource: TimeSource = TimeSource.SYSTEM,
) : ISubsystem {
    /** Estimated turret angle (deg). The servos can't report position, see the class doc. */
    var currentAngle: Double = 0.0
        private set
    var targetAngle: Double = 0.0
        private set

    /** Servo position commanded this loop (left servo; the right one is derived from it). */
    var servoPosition: Double = SERVO_POSITION_AT_ZERO
        private set

    private var lastWrittenPosition: Double = Double.NaN
    private var lastTime: Double = 0.0
    private var initialized: Boolean = false

    var aimAtGoal = false
    var offset = 0.0

    override fun reset() {
        aimAtGoal = false
        offset = 0.0

        leftServo.direction = Servo.Direction.FORWARD
        rightServo.direction = Servo.Direction.FORWARD

        targetAngle = 0.0
        currentAngle = 0.0
        servoPosition = angleToServoPosition(0.0)
        lastWrittenPosition = Double.NaN
        lastTime = timeSource.seconds()
        initialized = false
    }

    // Servos have no feedback to read.
    override fun read() {}

    override fun update() {
        if (aimAtGoal) {
            val goalPose = if (Globals.isRed ?: true) Globals.RED_GOAL_POSE else Globals.BLUE_GOAL_POSE
            face(goalPose, Robot.follower.pose(), Robot.follower.velocity().toVector2D())
        }

        val now = timeSource.seconds()
        if (!initialized) lastTime = now
        var dt = now - lastTime
        lastTime = now
        if (dt < 0.0 || dt > MAX_DT) dt = 0.0
        initialized = true

        // Estimate where the servos are: they slew toward the target at roughly SERVO_SPEED_DEG_S.
        val maxStep = SERVO_SPEED_DEG_S * dt
        currentAngle += (targetAngle - currentAngle).coerceIn(-maxStep, maxStep)

        servoPosition = angleToServoPosition(targetAngle)

        if (Globals.DEBUG_TELEMETRY) {
            Robot.telemetry.addData("Turret target (deg)", targetAngle)
            Robot.telemetry.addData("Turret estimated (deg)", currentAngle)
            Robot.telemetry.addData("Turret servo L / R", "%.3f / %.3f", servoPosition, rightServoPosition(servoPosition))
        }
    }

    override fun write() {
        if (lastWrittenPosition.isNaN() || abs(servoPosition - lastWrittenPosition) > POSITION_UPDATE_THRESHOLD) {
            leftServo.position = servoPosition
            rightServo.position = rightServoPosition(servoPosition)
            lastWrittenPosition = servoPosition
        }
    }

    fun setTargetAngle(degrees: Double) {
        targetAngle = Range.clip(degrees, MIN_ANGLE, MAX_ANGLE)
    }

    fun getAngle(): Double = currentAngle

    fun isAtTarget(): Boolean = abs(targetAngle - currentAngle) < ANGLE_TOLERANCE_DEGREES

    fun distance(targetPose: Vector2D, robotPose: Pose): Double {
        return hypot(targetPose.x() - robotPose.x(), targetPose.y() - robotPose.y())
    }

    /**
     * Aim the turret at [targetPose], leading a moving target (shoot-on-the-move). The lead uses
     * the field-frame chassis velocity and the ball's horizontal exit speed from [ShooterModel]
     * (the same physics the launcher uses) for time-of-flight. With zero [robotVelocity] this
     * reduces to a straight aim at the goal.
     */
    fun face(targetPose: Vector2D, robotPose: Pose, robotVelocity: Vector2D) {
        val distance = distance(targetPose, robotPose)
        val ballSpeed = ShooterModel.horizontalExitSpeedInchesPerSec(distance)
        val timeOfFlight = if (ballSpeed > 1e-6) distance / ballSpeed else 0.0

        val virtualGoalX = targetPose.x() - (robotVelocity.x() * timeOfFlight)
        val virtualGoalY = targetPose.y() - (robotVelocity.y() * timeOfFlight)

        val angleToTargetFromCenter = atan2(
            virtualGoalY - robotPose.y(),
            virtualGoalX - robotPose.x()
        )

        val globalTargetDegrees = Math.toDegrees(angleToTargetFromCenter)
        val robotHeadingDegrees = Math.toDegrees(robotPose.heading())

        val robotAngleDiff = normalizeAngle(globalTargetDegrees - robotHeadingDegrees + offset)

        setTargetAngle(robotAngleDiff)

        Robot.debug("robot heading (deg)", robotHeadingDegrees)
        Robot.debug("Corrected Global Target (deg)", globalTargetDegrees)
        Robot.debug("Final Turret Target (deg)", robotAngleDiff)
    }

    private fun normalizeAngle(degrees: Double): Double {
        var angle = degrees
        while (angle > 180) angle -= 360
        while (angle <= -180) angle += 360
        return angle
    }

    companion object {
        // --- Servo <-> turret calibration (on-robot tunables) ---

        /** Servo position (left servo) that points the turret straight forward (0 deg). */
        var SERVO_POSITION_AT_ZERO = 0.5

        /**
         * Turret degrees covered by the full 0..1 servo travel: (servo travel in deg) x (servo-to-turret
         * gear ratio). E.g. a 300 deg servo driving the turret 1:1 = 300. Measure: command two positions,
         * measure the turret angle change, and divide by the position change.
         */
        var TURRET_DEG_PER_SERVO_POSITION = 300.0

        /** +1 or -1: flip if a positive turret angle (counter-clockwise from above) moves the wrong way. */
        var ANGLE_SIGN = 1.0

        /** Mirror the right servo (1 - p) because it faces the opposite way on the turret gear. */
        var RIGHT_SERVO_REVERSED = true

        /** Small position offset added to the right servo so the two horns line up and don't fight. */
        var RIGHT_SERVO_TRIM = 0.0

        // Turret travel limits (deg). Keep these inside what the servo travel actually reaches.
        var MAX_ANGLE = 140.0
        var MIN_ANGLE = -140.0

        /** Approximate turret slew speed (deg/s) used only to estimate [currentAngle]. */
        var SERVO_SPEED_DEG_S = 400.0

        var ANGLE_TOLERANCE_DEGREES = 1.0

        // Skip a servo write when the position barely changed (saves hub transactions).
        var POSITION_UPDATE_THRESHOLD = 0.001

        private const val MAX_DT = 0.1

        /** Left-servo position for a turret [angleDeg], clamped to 0..1. */
        fun angleToServoPosition(angleDeg: Double): Double =
            (SERVO_POSITION_AT_ZERO + ANGLE_SIGN * angleDeg / TURRET_DEG_PER_SERVO_POSITION)
                .coerceIn(0.0, 1.0)

        /** Right-servo position for a given left-servo [position]. */
        fun rightServoPosition(position: Double): Double =
            ((if (RIGHT_SERVO_REVERSED) 1.0 - position else position) + RIGHT_SERVO_TRIM)
                .coerceIn(0.0, 1.0)
    }
}

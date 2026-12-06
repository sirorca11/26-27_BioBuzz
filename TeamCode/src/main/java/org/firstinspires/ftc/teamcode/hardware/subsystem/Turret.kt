package org.firstinspires.ftc.teamcode.hardware.subsystem

import com.bylazar.configurables.annotations.Configurable
import com.pedropathing.math.Pose
import com.pedropathing.math.Vector2D
import com.qualcomm.robotcore.hardware.AnalogInput
import com.qualcomm.robotcore.hardware.CRServo
import com.qualcomm.robotcore.hardware.DcMotorSimple
import com.qualcomm.robotcore.util.Range
import org.firstinspires.ftc.teamcode.control.FadingMemoryFilter
import org.firstinspires.ftc.teamcode.control.ShooterModel
import org.firstinspires.ftc.teamcode.control.TimeSource
import org.firstinspires.ftc.teamcode.control.TrapezoidalProfile
import org.firstinspires.ftc.teamcode.hardware.Globals
import org.firstinspires.ftc.teamcode.hardware.ISubsystem
import org.firstinspires.ftc.teamcode.hardware.Robot
import kotlin.math.abs
import kotlin.math.atan2
import kotlin.math.hypot
import kotlin.math.sign

/**
 * Two-servo turret: two continuous-rotation Axon servos drive the turret gear together, and the
 * turret angle comes from one Axon's analog feedback wire.
 *
 * Position sensing: the Axon feedback is 0..[FEEDBACK_MAX_VOLTAGE] over one 360 deg servo-horn turn,
 * and it wraps every turn. The servo may turn more than once per turret turn
 * ([SERVO_TURNS_PER_TURRET_TURN]), so the angle is *unwrapped* by continuity: each loop the servo
 * angle change is taken as the shortest way round (+/-180 servo deg) and added to a running total.
 * At startup the reading is taken as the one within +/-180 servo deg of [SERVO_ZERO_OFFSET_DEG], so
 * **the turret must start (roughly) pointing straight forward** whenever the gear ratio is above 1.
 * A [FadingMemoryFilter] smooths the result and gives a velocity for the kD term.
 *
 * Control is a trapezoidal-profiled feedforward + PID law, the same as the old motor turret: a
 * [TrapezoidalProfile] advances a smooth setpoint toward [targetAngle] under velocity/acceleration
 * limits, and servo power comes from velocity/acceleration feedforward plus position feedback, with a
 * static-friction term, a hold deadband and soft stops. The same power goes to both servos;
 * [RIGHT_SERVO_REVERSED] flips the right one because the pair usually faces each other on the gear.
 *
 * When aiming at the goal, [face] leads a moving target using the real chassis velocity and the
 * shooter's own computed ball speed for time-of-flight.
 *
 * Calibrate with "Turret Servo Calibration" (opmode/debug) before running closed-loop.
 */
@Configurable
class Turret(
    val leftServo: CRServo,
    val rightServo: CRServo,
    val feedback: AnalogInput,
    private val timeSource: TimeSource = TimeSource.SYSTEM,
) : ISubsystem {
    var currentAngle: Double = 0.0
        private set
    var targetAngle: Double = 0.0
        private set
    var power: Double = 0.0
        private set

    var profiledPosition: Double = 0.0
        private set
    var profiledVelocity: Double = 0.0
        private set

    /** Raw feedback voltage, latched in read(). */
    var feedbackVoltage: Double = 0.0
        private set

    /** Unfiltered turret angle (deg) from the unwrapped feedback. Diagnostic. */
    var measuredAngle: Double = 0.0
        private set
    var measuredVelocity: Double = 0.0
        private set

    // Running (unwrapped) servo-horn angle relative to zero, in servo degrees.
    private var unwrappedServoDeg: Double = 0.0
    private var lastRawServoDeg: Double = 0.0

    var locked: Boolean = false
        private set

    private val angleFilter = FadingMemoryFilter()
    private var lastWritePower: Double = Double.NaN
    private var lastTime: Double = 0.0
    private var profileInitialized: Boolean = false

    private var cachedProfile: TrapezoidalProfile? = null
    private var cachedMaxVelocity: Double = Double.NaN
    private var cachedMaxAcceleration: Double = Double.NaN

    var aimAtGoal = false
    var offset = 0.0

    override fun reset() {
        aimAtGoal = false
        offset = 0.0

        leftServo.direction = DcMotorSimple.Direction.FORWARD
        rightServo.direction = DcMotorSimple.Direction.FORWARD

        targetAngle = 0.0
        currentAngle = 0.0
        power = 0.0
        lastWritePower = Double.NaN

        profiledPosition = 0.0
        profiledVelocity = 0.0
        measuredVelocity = 0.0
        lastTime = timeSource.seconds()
        profileInitialized = false
        locked = false

        cachedProfile = null
    }

    private fun profile(): TrapezoidalProfile {
        val maxV = MAX_VELOCITY
        val maxA = MAX_ACCELERATION
        var p = cachedProfile
        if (p == null || maxV != cachedMaxVelocity || maxA != cachedMaxAcceleration) {
            p = TrapezoidalProfile(maxV, maxA)
            cachedProfile = p
            cachedMaxVelocity = maxV
            cachedMaxAcceleration = maxA
        }
        return p
    }

    override fun read() {
        feedbackVoltage = feedback.voltage
    }

    override fun update() {
        if (aimAtGoal) {
            val goalPose = if (Globals.isRed ?: true) Globals.RED_GOAL_POSE else Globals.BLUE_GOAL_POSE
            face(goalPose, Robot.follower.pose(), Robot.follower.velocity().toVector2D())
        }

        val now = timeSource.seconds()
        if (!profileInitialized) lastTime = now
        var dt = now - lastTime
        lastTime = now
        if (dt <= 0.0 || dt > MAX_DT) dt = 0.0

        updateAngle(dt)

        if (!profileInitialized) {
            profiledPosition = currentAngle
            profiledVelocity = 0.0
            profileInitialized = true
        }

        var profileAccel = 0.0
        if (dt > 0.0) {
            val next = profile().calculate(
                dt,
                TrapezoidalProfile.State(profiledPosition, profiledVelocity),
                TrapezoidalProfile.State(targetAngle, 0.0),
            )
            profileAccel = (next.velocity - profiledVelocity) / dt
            profiledPosition = next.position
            profiledVelocity = next.velocity
        }

        val posError = profiledPosition - currentAngle
        val raw = kV * profiledVelocity +
            kA * profileAccel +
            kP * posError +
            kD * (profiledVelocity - measuredVelocity)
        val staticFF = if (abs(raw) > 1e-6) kStatic * sign(raw) else 0.0

        // Hold deadband: once settled and close enough, cut power so the static-friction term can't
        // buzz back and forth across the target.
        val holding = abs(profiledVelocity) < HOLD_VELOCITY_DEG_S
        power = if (holding && abs(posError) < HOLD_DEADBAND_DEG) {
            0.0
        } else {
            Range.clip(raw + staticFF, -MAX_POWER, MAX_POWER)
        }

        // Soft stop: never keep driving past the travel limits (driving back inward is allowed).
        // +power must increase currentAngle -- confirm in "Turret Servo Calibration" (ANGLE_SIGN).
        if (currentAngle > MAX_ANGLE + SOFT_STOP_MARGIN && power > 0.0) power = 0.0
        if (currentAngle < MIN_ANGLE - SOFT_STOP_MARGIN && power < 0.0) power = 0.0

        if (Globals.DEBUG_TELEMETRY) {
            Robot.telemetry.addData("Turret target (deg)", targetAngle)
            Robot.telemetry.addData("Turret angle (deg)", currentAngle)
            Robot.telemetry.addData("Turret power", power)
            Robot.telemetry.addData("Turret feedback (V)", feedbackVoltage)
        }
    }

    /**
     * Unwrap the Axon feedback into a continuous turret angle. First reading after a reset picks the
     * servo turn nearest [SERVO_ZERO_OFFSET_DEG]; after that, each loop adds the shortest-way-round
     * change. A long loop stall doesn't re-acquire (that would lose the turn count); it just keeps
     * unwrapping, which is fine as long as the servo turned less than half a turn during the stall.
     */
    private fun updateAngle(dt: Double) {
        val rawServoDeg = feedbackToServoDegrees(feedbackVoltage)
        if (!locked) {
            unwrappedServoDeg = wrapSigned(rawServoDeg - SERVO_ZERO_OFFSET_DEG)
            lastRawServoDeg = rawServoDeg
            measuredAngle = servoToTurretDegrees(unwrappedServoDeg)
            angleFilter.reset(measuredAngle)
            locked = true
        } else {
            unwrappedServoDeg += wrapSigned(rawServoDeg - lastRawServoDeg)
            lastRawServoDeg = rawServoDeg
            measuredAngle = servoToTurretDegrees(unwrappedServoDeg)
            if (dt > 0.0) {
                angleFilter.update(dt, measuredAngle, ANGLE_FILTER_TAU, ANGLE_FILTER_SPIKE_GATE)
            } else {
                angleFilter.reset(measuredAngle)
            }
        }
        currentAngle = angleFilter.position
        measuredVelocity = angleFilter.velocity
    }

    override fun write() {
        if (lastWritePower.isNaN() || abs(power - lastWritePower) > POWER_UPDATE_THRESHOLD) {
            leftServo.power = power
            rightServo.power = if (RIGHT_SERVO_REVERSED) -power else power
            lastWritePower = power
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

        val robotAngleDiff = wrapSigned(globalTargetDegrees - robotHeadingDegrees + offset)

        setTargetAngle(robotAngleDiff)

        Robot.debug("robot heading (deg)", robotHeadingDegrees)
        Robot.debug("Corrected Global Target (deg)", globalTargetDegrees)
        Robot.debug("Final Turret Target (deg)", robotAngleDiff)
    }

    companion object {
        // --- Axon analog feedback (calibrate in "Turret Servo Calibration") ---

        /** Feedback voltage at the end of one servo turn (Axon: ~3.3 V). Check the max you actually see. */
        var FEEDBACK_MAX_VOLTAGE = 3.3

        /** Servo-horn angle (deg, 0..360) read when the turret points straight forward. */
        var SERVO_ZERO_OFFSET_DEG = 0.0

        /** Servo turns per turret turn (servo gear teeth : turret gear teeth). E.g. 40t servo gear -> 120t turret = 3.0. */
        var SERVO_TURNS_PER_TURRET_TURN = 1.0

        /** +1 or -1: set so positive servo power makes the turret angle INCREASE. */
        var ANGLE_SIGN = 1.0

        /** Reverse the right servo's power because it faces the opposite way on the turret gear. */
        var RIGHT_SERVO_REVERSED = true

        // Angle smoothing (FadingMemoryFilter): time constant (s) and noise-spike rejection (deg).
        var ANGLE_FILTER_TAU = 0.02
        var ANGLE_FILTER_SPIKE_GATE = 10.0

        // Turret travel limits (deg), and the soft-stop margin past them.
        var MAX_ANGLE = 150.0
        var MIN_ANGLE = -150.0
        var SOFT_STOP_MARGIN = 10.0

        // Motion-profile limits. Keep MAX_VELOCITY below the turret's real top speed at full power.
        var MAX_VELOCITY = 200.0      // deg/s
        var MAX_ACCELERATION = 2000.0 // deg/s^2

        // Profiled feedforward + feedback gains. Conservative starting points -- TUNE ON ROBOT.
        var kP = 0.01        // power per deg of position error
        var kV = 0.003       // power per deg/s of profiled velocity (~1 / turret top speed at full power)
        var kA = 0.0         // power per deg/s^2 of profiled acceleration
        var kD = 0.0         // power per deg/s of velocity error
        var kStatic = 0.05   // power to overcome friction

        var MAX_POWER = 1.0

        var ANGLE_TOLERANCE_DEGREES = 1.0
        var POWER_UPDATE_THRESHOLD = 0.01

        // Hold deadband: within this of a settled setpoint, power is cut so it doesn't buzz.
        var HOLD_DEADBAND_DEG = 1.0
        var HOLD_VELOCITY_DEG_S = 8.0

        private const val MAX_DT = 0.1

        /** Raw servo-horn angle (deg, 0..360) from the feedback voltage. */
        fun feedbackToServoDegrees(voltage: Double): Double =
            (voltage / FEEDBACK_MAX_VOLTAGE * 360.0).coerceIn(0.0, 360.0)

        /** Turret angle (deg) from an unwrapped servo angle relative to zero. */
        fun servoToTurretDegrees(servoDeg: Double): Double =
            ANGLE_SIGN * servoDeg / SERVO_TURNS_PER_TURRET_TURN

        /** Wrap to (-180, 180]. */
        fun wrapSigned(degrees: Double): Double {
            var angle = degrees % 360.0
            if (angle > 180.0) angle -= 360.0
            if (angle <= -180.0) angle += 360.0
            return angle
        }
    }
}

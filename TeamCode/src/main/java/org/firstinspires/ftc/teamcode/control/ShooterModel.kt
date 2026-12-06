package org.firstinspires.ftc.teamcode.control

import com.bylazar.configurables.annotations.Configurable

/**
 * Kinematic shooter model for a fixed-hood UNDERSHOOTER: turns a field distance into a flywheel
 * speed from physical measurements and projectile physics.
 *
 * The ball rides over the top of the flywheel and is pinched against a fixed (non-adjustable) hood,
 * so every shot leaves at the same launch angle, [LAUNCH_ANGLE_DEG]. Distance is controlled with
 * flywheel speed alone.
 *
 * Chain of reasoning:
 *  1. The launch angle is fixed by the hood geometry ([LAUNCH_ANGLE_DEG]).
 *  2. Solve the exit speed that passes a projectile through the goal at that angle
 *     ([ProjectileSolver]).
 *  3. Convert exit speed to flywheel ticks/sec through the flywheel geometry.
 *
 * The exit-speed conversion is derived, not fitted. A ball rolling between a spinning flywheel and a
 * stationary hood leaves at about half the flywheel's surface speed (its contact with the hood is
 * at rest, its contact with the wheel moves at surface speed, so its centre moves at the mean).
 * Everything downstream of flywheel angular speed is linear, so a single [SLIP_EFFICIENCY] folds in
 * all compression/slip losses.
 *
 * Every field below is a live-tunable (FTC Dashboard via @Configurable). The ones marked
 * CALIBRATE/CONFIRM must be set from the robot.
 */
@Configurable
object ShooterModel {
    const val INCHES_TO_METERS = 0.0254

    // --- Flywheel geometry (physical measurements) ---
    var FLYWHEEL_DIAMETER_MM = 72.0

    /** Flywheel-motor encoder counts per revolution. Bare motor default -- CONFIRM against datasheet. */
    var LAUNCHER_TICKS_PER_REV = 28.0

    // --- Energy transfer: one tunable folding all compression/slip losses. CALIBRATE on robot. ---
    var SLIP_EFFICIENCY = 0.85

    // --- Target geometry: goal-center height above the launch point (metres). CONFIRM/measure. ---
    var TARGET_HEIGHT_DELTA_M = 0.5

    // --- Fixed hood: the angle (above horizontal) the ball leaves at. MEASURE on robot. ---
    var LAUNCH_ANGLE_DEG = 50.0

    /** Flywheel ceiling in ticks/sec; the required speed is clamped to this. */
    var MAX_TPS = 1230.0

    private fun flywheelRadiusM() = FLYWHEEL_DIAMETER_MM / 2.0 / 1000.0

    /**
     * Ball exit speed produced per unit of flywheel ticks/sec (m/s per tick/s). Linear:
     * `v_ball = SLIP_EFFICIENCY * 0.5 * omega_f * r_flywheel`, with `omega_f = TPS * 2pi / TICKS_PER_REV`.
     */
    fun exitSpeedPerTps(): Double {
        val omegaPerTps = 2.0 * Math.PI / LAUNCHER_TICKS_PER_REV
        return SLIP_EFFICIENCY * 0.5 * omegaPerTps * flywheelRadiusM()
    }

    /** Ball exit speed (m/s) for a given flywheel speed in ticks/sec. */
    fun exitSpeedFromTps(tps: Double): Double = exitSpeedPerTps() * tps

    /** Flywheel speed (ticks/sec) needed to launch the ball at [v] m/s. */
    fun tpsForExitSpeed(v: Double): Double = v / exitSpeedPerTps()

    /** Launch angle (rad). Fixed by the hood, so it is the same at every distance. */
    @Suppress("UNUSED_PARAMETER")
    fun launchAngleForDistance(distanceInches: Double): Double = Math.toRadians(LAUNCH_ANGLE_DEG)

    /**
     * A complete shooting solution for a given distance.
     *
     * @param targetTps flywheel target, ticks/sec, clamped to [MAX_TPS].
     * @param launchAngleRad the (fixed) launch angle used.
     * @param reachable true only if the geometry admits a solution AND the required speed is within
     *   [MAX_TPS]. When false, [targetTps] is the best (clamped) effort but the shot will fall short.
     */
    data class AimingSolution(
        val targetTps: Double,
        val launchAngleRad: Double,
        val reachable: Boolean,
    )

    /**
     * The clamp/unreachable rule in ONE place (shared by [aim] and [horizontalExitSpeedInchesPerSec]
     * so they can't drift): turn a required exit speed (m/s; NaN when the geometry has no solution)
     * into a flywheel target in [0, MAX_TPS]. NaN -> MAX_TPS (best clamped effort). [perTps] is passed
     * in so the caller computes [exitSpeedPerTps] only once.
     */
    private fun targetTpsFromRequiredSpeed(requiredSpeed: Double, perTps: Double): Double {
        val requiredTps = if (requiredSpeed.isNaN()) Double.NaN else requiredSpeed / perTps
        return if (requiredTps.isNaN()) MAX_TPS else requiredTps.coerceIn(0.0, MAX_TPS)
    }

    /** Solve the shooting solution for a target at [distanceInches] downrange. */
    fun aim(distanceInches: Double): AimingSolution {
        val d = distanceInches * INCHES_TO_METERS
        val theta = launchAngleForDistance(distanceInches)
        val perTps = exitSpeedPerTps()
        val requiredSpeed = ProjectileSolver.solveExitSpeed(d, TARGET_HEIGHT_DELTA_M, theta)

        // Pre-clamp required TPS only for the reachable flag; the clamped target comes from the shared rule.
        val requiredTps = if (requiredSpeed.isNaN()) Double.NaN else requiredSpeed / perTps
        val reachable = !requiredTps.isNaN() && requiredTps <= MAX_TPS

        return AimingSolution(
            targetTpsFromRequiredSpeed(requiredSpeed, perTps),
            theta,
            reachable,
        )
    }

    /**
     * Horizontal component of the ball's exit velocity for a shot at [distanceInches], in inches/sec
     * (matching the field's inch units so the turret can compute time-of-flight directly as
     * `distance / horizontalExitSpeed`). Reflects the *achievable* (clamped) flywheel speed.
     */
    fun horizontalExitSpeedInchesPerSec(distanceInches: Double): Double {
        // Hot path (turret goal-lock, every loop): compute directly so we don't allocate an
        // AimingSolution and don't evaluate exitSpeedPerTps() twice. Bit-identical to
        // exitSpeedFromTps(aim(distanceInches).targetTps) with the same launch angle.
        val d = distanceInches * INCHES_TO_METERS
        val theta = launchAngleForDistance(distanceInches)
        val perTps = exitSpeedPerTps()
        val requiredSpeed = ProjectileSolver.solveExitSpeed(d, TARGET_HEIGHT_DELTA_M, theta)
        val v = perTps * targetTpsFromRequiredSpeed(requiredSpeed, perTps) // = exitSpeedFromTps(targetTps)
        return ProjectileSolver.horizontalSpeed(v, theta) / INCHES_TO_METERS
    }
}

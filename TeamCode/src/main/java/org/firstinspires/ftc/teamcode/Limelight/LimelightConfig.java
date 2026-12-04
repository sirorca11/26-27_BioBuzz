package org.firstinspires.ftc.teamcode.Limelight;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tunables for {@link LimelightRelocalizer}. Editable live from Panels / FTC Dashboard.
 *
 * The Limelight is mounted on the chassis, so its offset from the robot's center is NOT set here:
 * enter it in the Limelight web UI ("Robot-space camera pose") so botpose is reported for the robot
 * center. The pipeline must be an AprilTag (fiducial) pipeline with the season's field map uploaded.
 */
@Configurable
public class LimelightConfig {
    /** Master switch. When false the relocalizer only reports status and never moves the pose. */
    public static boolean ENABLED = true;
    /** Also correct during autonomous (Globals.AUTO). */
    public static boolean APPLY_IN_AUTO = true;

    /** AprilTag pipeline index on the Limelight. */
    public static int PIPELINE = 0;
    /** How often the SDK polls the Limelight for results. */
    public static int POLL_RATE_HZ = 100;

    /**
     * MegaTag2 fuses the robot's (odometry) heading into the solve: much steadier x/y than MegaTag1,
     * especially with a single tag. Heading itself is then only corrected from MegaTag1 when
     * {@link #MIN_TAGS_FOR_HEADING} or more tags are visible.
     */
    public static boolean USE_MEGATAG2 = true;

    // ---- Coordinate conversion (Limelight FTC field space -> Pedro) ----
    /**
     * Rotation from the FTC field frame (origin at field center) to the Pedro frame (origin at a field
     * corner). -90 is Pedro's standard FTC conversion. If corrected poses come out rotated a quarter
     * turn on the field, check this with the debug OpMode ("Limelight Relocalization Debug").
     */
    public static double FIELD_TO_PEDRO_ROTATION_DEG = -90.0;

    // ---- Quality gates: a frame failing any of these is ignored ----
    /** Reject results that reached the Control Hub longer ago than this. */
    public static double MAX_STALENESS_MS = 100.0;
    public static int MIN_TAGS = 1;
    public static int MIN_TAGS_FOR_HEADING = 2;
    /** Average camera-to-tag distance limit; tag pose error grows quickly with range. */
    public static double MAX_TAG_DISTANCE_IN = 110.0;
    /** Motion blur and latency make fast-moving frames unreliable even with compensation. */
    public static double MAX_LINEAR_SPEED_IN_PER_S = 40.0;
    public static double MAX_ANGULAR_SPEED_DEG_PER_S = 120.0;
    /** How far outside the 144" field an estimate may land before it is treated as garbage. */
    public static double FIELD_MARGIN_IN = 6.0;

    // ---- Outlier handling ----
    /** Estimates farther than this from the current pose are treated as suspicious... */
    public static double MAX_JUMP_IN = 18.0;
    /** ...and only accepted (as an immediate snap) after this many consecutive frames agree. */
    public static int JUMP_CONFIRM_FRAMES = 5;
    /** "Agree" = each suspicious frame lands within this distance of the previous one. */
    public static double JUMP_AGREEMENT_IN = 3.0;

    // ---- Applying corrections ----
    /** Fraction of the position error removed per applied correction (1 = snap). */
    public static double POSITION_GAIN = 0.35;
    /** Fraction of the heading error removed per applied correction (1 = snap). */
    public static double HEADING_GAIN = 0.2;
    /** Pinpoint setPose is an I2C write: don't issue one more often than this. */
    public static double MIN_APPLY_INTERVAL_MS = 100.0;
    /** Skip corrections smaller than this (not worth an I2C write). */
    public static double MIN_POSITION_CORRECTION_IN = 0.25;
    public static double MIN_HEADING_CORRECTION_DEG = 0.5;
}

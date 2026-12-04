package org.firstinspires.ftc.teamcode.Limelight;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/**
 * Converts between the Limelight's FTC field space (meters, origin at the field center) and Pedro's
 * field frame (inches, origin at a field corner, 144" x 144").
 *
 * Pedro = R(theta) * FTC + (72, 72), heading_pedro = heading_ftc + theta, where theta is
 * {@link LimelightConfig#FIELD_TO_PEDRO_ROTATION_DEG} (-90 deg is Pedro's standard conversion).
 */
public final class LimelightFieldCoordinates {
    public static final double HALF_FIELD_IN = 72.0;
    public static final double FIELD_SIZE_IN = 144.0;

    private LimelightFieldCoordinates() {}

    /** Limelight botpose (FTC field space) to a Pedro pose. */
    public static Pose toPedro(Pose3D ftcPose) {
        Position p = ftcPose.getPosition().toUnit(DistanceUnit.INCH);
        return toPedro(p.x, p.y, ftcPose.getOrientation().getYaw(AngleUnit.RADIANS));
    }

    /** FTC field-space coordinates (inches, radians) to a Pedro pose. */
    public static Pose toPedro(double ftcXIn, double ftcYIn, double ftcHeadingRad) {
        double theta = Math.toRadians(LimelightConfig.FIELD_TO_PEDRO_ROTATION_DEG);
        double cos = Math.cos(theta), sin = Math.sin(theta);
        return new Pose(
                ftcXIn * cos - ftcYIn * sin + HALF_FIELD_IN,
                ftcXIn * sin + ftcYIn * cos + HALF_FIELD_IN,
                normalizeSigned(ftcHeadingRad + theta)
        );
    }

    /** Pedro heading to the yaw (degrees, FTC field space) that MegaTag2 expects. */
    public static double pedroHeadingToFtcYawDegrees(double pedroHeadingRad) {
        double theta = Math.toRadians(LimelightConfig.FIELD_TO_PEDRO_ROTATION_DEG);
        return Math.toDegrees(normalizeSigned(pedroHeadingRad - theta));
    }

    /** True when the pose lies on the field, allowing {@code margin} inches beyond each wall. */
    public static boolean isOnField(Pose pose, double margin) {
        return pose.x() >= -margin && pose.x() <= FIELD_SIZE_IN + margin
                && pose.y() >= -margin && pose.y() <= FIELD_SIZE_IN + margin;
    }

    /** Wraps an angle to (-pi, pi]. */
    public static double normalizeSigned(double angle) {
        double a = angle % (2 * Math.PI);
        if (a <= -Math.PI) a += 2 * Math.PI;
        if (a > Math.PI) a -= 2 * Math.PI;
        return a;
    }
}

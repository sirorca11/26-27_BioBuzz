package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 robot configuration.
 *
 * v3 does NOT reuse v2's FollowerConstants / MecanumConstants / PinpointConstants / PathConstraints:
 * the drivetrain, localizer and path-following algorithm (Foresight) each have their own config and
 * the Foresight gains are a different model from v2's PIDFs, so the robot must be re-tuned.
 *
 * Run the tuners from the Pedro AutoTune web page (registered in {@link Tuning}), in this order,
 * and paste each generated block over the matching {@code null} below:
 *   1. "Mecanum Tuner"   -> drivetrainConfig
 *   2. "Pinpoint Tuner"  -> localizerConfig
 *   3. "Foresight Tuner" -> foresightConfig
 *   4. "Tests"           -> verify line / curve / hold
 */
public class Constants {
    // TODO(pedro v3): paste "Mecanum Tuner" output. Motor names come from hardware/Names.kt
    //  (fl / fr / bl / br); the tuner determines the directions.
    public static MecanumConfig drivetrainConfig = null;

    // TODO(pedro v3): paste "Pinpoint Tuner" output (pod offsets, directions, pod type).
    public static PinpointConfig localizerConfig = null;

    // TODO(pedro v3): paste "Foresight Tuner" output.
    public static ForesightConfig foresightConfig = null;

    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, require(drivetrainConfig, "drivetrainConfig", "Mecanum Tuner"));
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, require(localizerConfig, "localizerConfig", "Pinpoint Tuner"));
    }

    public static Algorithm algorithm() {
        return new Foresight(require(foresightConfig, "foresightConfig", "Foresight Tuner"));
    }

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), algorithm());
    }

    private static <T> T require(T config, String field, String tuner) {
        if (config == null)
            throw new IllegalStateException("Pedro v3: Constants." + field + " is not set. Run the \""
                    + tuner + "\" in Pedro AutoTune and paste its output into pedro/Constants.java.");
        return config;
    }

    // Unused-import guard: these are the types the tuner-generated blocks reference, kept imported
    // so pasted output compiles without editing imports.
    @SuppressWarnings("unused")
    private static final Class<?>[] TUNER_OUTPUT_TYPES = {
            Controller.class, Matrix.class, Vector2D.class, DcMotorSimple.Direction.class,
            GoBildaPinpointDriver.class, DistanceUnit.class
    };
}

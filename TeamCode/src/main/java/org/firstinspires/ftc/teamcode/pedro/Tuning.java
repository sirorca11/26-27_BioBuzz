package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/** Registers the Pedro v3 AutoTune procedures this robot (mecanum + Pinpoint) needs. */
public class Tuning {
    @Tuner(name = "Mecanum Tuner")
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner(name = "Pinpoint Tuner")
    public static Procedure pinpoint() {
        return new PinpointTuner();
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    @Tuner(name = "Tests")
    public static Procedure tests() {
        // Tests disables the follower-based tests when a supplier is null, so they become available
        // as each config gets filled in.
        return new Tests(
                Constants.drivetrainConfig == null ? null : Constants::drivetrain,
                Constants.localizerConfig == null ? null : Constants::localizer,
                Constants.foresightConfig == null ? null : Constants::algorithm
        );
    }
}

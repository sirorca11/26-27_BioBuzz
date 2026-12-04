package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

public class BlueClose12OldPaths {
    public Path ScorePreloads;
    public Path IntakeSpike1;
    public Path ScoreSpike1;
    public Path AlignSpike2;
    public Path IntakeSpike2;
    public Path ScoreSpike2;
    public Path PrepAlignSpike3;
    public Path IntakeSpike3;
    public Path ScoreSpike3Part1;
    public Path ScoreSpike3Part2;
    public Path Leave;

    // Red shotAngle was 38 (51-13).
    // Mirrored for Blue: 180 - 38 = 142 degrees.
    double shotAngle = 180 - (51 - 13);

    public BlueClose12OldPaths() {
        ScorePreloads = curve(
                new Pose(32.000, 136.500),
                new Pose(32.000, 107.000),
                new Pose(42.000, 104.000),
                new Pose(55.000, 88.000)
        ).reverseTangent()
        .with(Constants.foresightConfig.headingConstraint.at(0.1));

        IntakeSpike1 = curve(
                new Pose(55.000, 88.000),
                new Pose(55.000, 84.000),
                new Pose(14.000, 85.000)
        ).constant(Math.toRadians(180));

        ScoreSpike1 = curve(
                new Pose(14.000, 85.000),
                new Pose(55.000, 84.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(180), Math.toRadians(shotAngle - 5))
        .with(Constants.foresightConfig.headingConstraint.at(0.1));

        AlignSpike2 = line(
                new Pose(55.000, 88.000),
                new Pose(55.000, 61.000)
        ).linear(Math.toRadians(shotAngle), Math.toRadians(180));

        IntakeSpike2 = line(
                new Pose(55.000, 61.000),
                new Pose(7.500, 61.000)
        ).tangent();

        ScoreSpike2 = curve(
                new Pose(7.500, 61.000),
                new Pose(31.000, 52.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(180), Math.toRadians(shotAngle))
        .with(Constants.foresightConfig.headingConstraint.at(0.1));

        PrepAlignSpike3 = line(
                new Pose(55.000, 88.000),
                new Pose(55.000, 82.000)
        ).linear(Math.toRadians(shotAngle + 2), Math.toRadians(270));

        IntakeSpike3 = curve(
                new Pose(55.000, 82.000),
                new Pose(67.000, 29.000),
                new Pose(44.000, 35.000),
                new Pose(7.000, 38.000)
        ).tangent();

        ScoreSpike3Part1 = line(
                new Pose(7.000, 38.000),
                new Pose(50.000, 81.000)
        ).constant(Math.toRadians(235)); // Mirrored from -55

        ScoreSpike3Part2 = line(
                new Pose(50.000, 81.000),
                new Pose(55.000, 88.000)
        ).linear(Math.toRadians(235), Math.toRadians(shotAngle + 2))
        .with(Constants.foresightConfig.headingConstraint.at(0.008));

        Leave = line(
                new Pose(55.000, 88.000),
                new Pose(55.000, 68.000)
        ).linear(Math.toRadians(shotAngle + 2), Math.toRadians(180));
    }
}
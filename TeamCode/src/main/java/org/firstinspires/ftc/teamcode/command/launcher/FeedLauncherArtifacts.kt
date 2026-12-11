package org.firstinspires.ftc.teamcode.command.launcher

import com.arcrobotics.ftclib.command.SequentialCommandGroup
import org.firstinspires.ftc.teamcode.command.intake.IntakeIn

/** Feeds staged artifacts into the launcher by running the intake (there is no gate anymore). */
class FeedLauncherArtifacts : SequentialCommandGroup(IntakeIn())
package org.firstinspires.ftc.teamcode.hardware

object Names {
	object Motors {
		object Intake {
			const val motor = "intake"
		}

		object Launcher {
			const val leftMotor = "sl"
			const val rightMotor = "sr"
		}

		object Drivetrain {
			const val frontRight = "fr"
			const val frontLeft = "fl"
			const val backRight = "br"
			const val backLeft = "bl"
		}
	}

    object Servos {
        object Intake {
            const val servo = "gate"
        }

        object Turret {
            const val leftServo = "turretL"
            const val rightServo = "turretR"
        }
    }

    object AnalogDevices {
        object Turret {
            // Analog feedback wire from the left turret Axon.
            const val feedback = "turretEnc"
        }
    }

    object Cameras {
        const val limelight = "limelight"
    }
}
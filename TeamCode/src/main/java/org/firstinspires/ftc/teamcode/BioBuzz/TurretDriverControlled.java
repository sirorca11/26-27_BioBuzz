package org.firstinspires.ftc.teamcode.BioBuzz;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Shared driver-controlled code for the dual continuous-servo turret robot.
 * Red/Blue subclasses only change the aim X coordinate.
 *
 * Aim rule: robot y < 70  -> aim at (aimX, 60)
 *           robot y >= 70 -> aim at (aimX, 90)
 */
public abstract class TurretDriverControlled extends OpMode {
    // ---- Start pose (Pedro coordinates, inches) ----
    public static double START_X = 20.0;
    public static double START_Y = 20.0;
    public static double START_HEADING_DEG = 0.0;

    // ---- Aim targets ----
    public static double Y_SPLIT = 70.0;
    public static double LOW_TARGET_Y = 60.0;
    public static double HIGH_TARGET_Y = 90.0;

    // ---- Hardware names (change to match your config) ----
    public static String TURRET_SERVO_LEFT = "turretL";
    public static String TURRET_SERVO_RIGHT = "turretR";
    public static String TURRET_ENCODER = "turretEncoder"; // analog feedback wire of one servo (e.g. Axon)
    public static String INTAKE = "intake";

    // ---- Turret tuning ----
    /** Turret degrees per 1 degree of the servo shaft the encoder is on (e.g. 0.25 for a 4:1 reduction). */
    public static double TURRET_DEG_PER_SERVO_DEG = 1.0;
    /** Flip if the turret angle reads backwards (CCW should be positive). */
    public static boolean ENCODER_REVERSED = false;
    /** Turret angle limits relative to robot forward (degrees) so the wires don't wrap up. */
    public static double TURRET_MIN_DEG = -170.0;
    public static double TURRET_MAX_DEG = 170.0;
    public static double kP = 0.02;          // power per degree of error
    public static double kS = 0.04;          // minimum power to overcome friction
    public static double TOLERANCE_DEG = 1.0;
    public static double MAX_POWER = 1.0;

    private Follower follower;
    private CRServo turretLeft, turretRight;
    private AnalogInput turretEncoder;
    private DcMotor intake;

    // Encoder unwrapping (the analog sensor wraps every 360 servo-degrees)
    private double lastRawServoDeg;
    private double servoTurns;
    private double zeroServoDeg;

    private boolean aimEnabled = true;
    private boolean lastToggle = false;

    /** X coordinate of the goal for this alliance. */
    protected abstract double aimX();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        turretLeft = hardwareMap.crservo.get(TURRET_SERVO_LEFT);
        turretRight = hardwareMap.crservo.get(TURRET_SERVO_RIGHT);
        // Both servos drive the same gear; flip one if they fight each other.
        turretLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        turretRight.setDirection(DcMotorSimple.Direction.FORWARD);
        turretEncoder = hardwareMap.get(AnalogInput.class, TURRET_ENCODER);

        intake = hardwareMap.dcMotor.get(INTAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Turret must be pointing straight forward at init: this becomes 0 degrees.
        lastRawServoDeg = readRawServoDeg();
        zeroServoDeg = lastRawServoDeg;
        servoTurns = 0;

        telemetry.addData("Status", "Initialized - turret must face forward");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        updateTurretAngle(); // keep tracking wraps if it gets bumped before start
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();

        // ---- Drive (field-centric) ----
        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                pose.heading()
        ));

        // ---- Intake ----
        if (gamepad1.left_bumper) {
            intake.setPower(1);
        } else if (gamepad1.right_bumper) {
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }

        // ---- Toggle aim with A ----
        if (gamepad1.a && !lastToggle) aimEnabled = !aimEnabled;
        lastToggle = gamepad1.a;

        // ---- Turret aim ----
        double targetX = aimX();
        double targetY = pose.y() < Y_SPLIT ? LOW_TARGET_Y : HIGH_TARGET_Y;

        double fieldAngle = Math.atan2(targetY - pose.y(), targetX - pose.x());
        double robotRelativeDeg = Math.toDegrees(AngleUnit.normalizeRadians(fieldAngle - pose.heading()));
        double turretTargetDeg = Range.clip(robotRelativeDeg, TURRET_MIN_DEG, TURRET_MAX_DEG);

        double turretDeg = updateTurretAngle();
        double error = turretTargetDeg - turretDeg;

        double power = 0;
        if (aimEnabled && Math.abs(error) > TOLERANCE_DEG) {
            power = kP * error + Math.signum(error) * kS;
            power = Range.clip(power, -MAX_POWER, MAX_POWER);
        }
        turretLeft.setPower(power);
        turretRight.setPower(power);

        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Aim target", "(%.1f, %.1f)", targetX, targetY);
        telemetry.addData("Aim enabled (A)", aimEnabled);
        telemetry.addData("Turret", "angle %.1f°  target %.1f°  power %.2f", turretDeg, turretTargetDeg, power);
        telemetry.update();
    }

    @Override
    public void stop() {
        turretLeft.setPower(0);
        turretRight.setPower(0);
    }

    /** Raw servo shaft angle from the analog feedback, 0..360. */
    private double readRawServoDeg() {
        double deg = turretEncoder.getVoltage() / turretEncoder.getMaxVoltage() * 360.0;
        return ENCODER_REVERSED ? 360.0 - deg : deg;
    }

    /** Turret angle in degrees relative to robot forward, with multi-turn unwrapping. */
    private double updateTurretAngle() {
        double raw = readRawServoDeg();
        double delta = raw - lastRawServoDeg;
        if (delta > 180) servoTurns--;
        else if (delta < -180) servoTurns++;
        lastRawServoDeg = raw;

        double servoDeg = servoTurns * 360.0 + raw - zeroServoDeg;
        return servoDeg * TURRET_DEG_PER_SERVO_DEG;
    }
}

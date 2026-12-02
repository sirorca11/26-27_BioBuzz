package org.firstinspires.ftc.teamcode.Limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@TeleOp
public class ShohomLimelight extends LinearOpMode {
    private Limelight3A limelight;
    private long time;

    @Override
    public void runOpMode() throws InterruptedException {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");

        telemetry.setMsTransmissionInterval(11);

        limelight.pipelineSwitch(0);

        /*
         * Starts polling for data.
         */
        limelight.start();


        waitForStart();

        while (opModeIsActive()) {
            time = System.currentTimeMillis();

            LLResult result = limelight.getLatestResult();

            if (result != null) {
                if (result.isValid()) {
                    List<LLResultTypes.FiducialResult> detections = result.getFiducialResults();

                    if (detections.isEmpty()) {
                        telemetry.addData("No tags found", "Please try to get in range");
                    }

                    for (LLResultTypes.FiducialResult detection : detections) {
                        int tagID = detection.getFiducialId();

                        Pose3D tagPose = detection.getTargetPoseCameraSpace();
                        Position tagPosition = tagPose.getPosition().toUnit(DistanceUnit.INCH);

                        YawPitchRollAngles tagOrientation = tagPose.getOrientation();

                        double height = 21.5;

                        double hyp = 1.61951*(tagPosition.z+6.0)-7.36813;

                        telemetry.addData("id", tagID);

                        telemetry.addData("tx", tagPosition.x);
                        telemetry.addData("ty", tagPosition.y);
                        telemetry.addData("Diagonal distance", hyp);

                        telemetry.addData("Floor distance", Math.sqrt(Math.pow(hyp, 2) - Math.pow(height, 2)));

                        //telemetry.addData("time elapsed", System.currentTimeMillis() - time);
                    }
                }
            }

            telemetry.update();
        }
    }
}
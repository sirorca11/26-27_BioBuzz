package org.firstinspires.ftc.teamcode.Limelight;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

public class LimelightColor extends OpMode {
    private Limelight3A limelight;
    @Override
    public void init(){
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
    }
    @Override
    public void start(){
        super.start();
    }
    @Override
    public void loop() {
        LLResult llResult = limelight.getLatestResult();
        if (llResult != null && llResult.isValid()) {
            telemetry.addData("X offset", llResult.getTx());
            telemetry.addData("Y offset", llResult.getTy());
            telemetry.addData("Target area offset", llResult.getTa());
        }
    }
}

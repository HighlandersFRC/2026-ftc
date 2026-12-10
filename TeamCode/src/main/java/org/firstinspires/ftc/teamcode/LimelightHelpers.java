package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Tools.SubsystemBase;


/** Limelight access for the AprilTag and object-detection pipelines. */
public class LimelightHelpers extends SubsystemBase {
    private Limelight3A limelight;

    public LimelightHelpers(String name) {
        super(name);
    }

    public void init(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class,
                Constants.InitInfo.Shooter.LIMELIGHT_NAME_TAG_DETECTION);
        limelight.start();
        useAprilTagPipeline();
    }

    public void useAprilTagPipeline() {
        if (limelight != null) limelight.pipelineSwitch(Constants.Drive.LIMELIGHT_APRILTAG_PIPELINE);
    }

    public LLResult getResult() {
        if (limelight == null) return null;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid() ? result : null;
    }

    public double getTx() {
        LLResult result = getResult();
        return result == null ? Double.NaN : result.getTx();
    }

}

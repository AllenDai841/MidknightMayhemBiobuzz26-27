package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.ArrayList;
import java.util.List;

public class Limelight {
    private final Limelight3A limelight;
    private LLResult result;
    private List<LLResultTypes.DetectorResult> detectedList = new ArrayList<>();
    private List<LLResultTypes.FiducialResult> detectedAprilTags = new ArrayList<>();

    public Limelight(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public LLResult getResult() {
        result = limelight.getLatestResult();
        return result;
    }
    public List<LLResultTypes.FiducialResult> getAprilTag() {
        if (result == null || !result.isValid()) {
            detectedAprilTags = new ArrayList<>();
        } else {
            detectedAprilTags = result.getFiducialResults();
        }
        return detectedAprilTags;
    }
    public List<LLResultTypes.DetectorResult> getDetected() {
        if (result == null || !result.isValid()) {
            detectedList = new ArrayList<>();
        } else {
            detectedList = result.getDetectorResults();
        }
        return detectedList;
    }

    public void setPipeline(int pipeline) {
        limelight.pipelineSwitch(pipeline);
    }

    public void start() {
        limelight.start();
    }

    public void stop() {
        limelight.stop();
    }
}
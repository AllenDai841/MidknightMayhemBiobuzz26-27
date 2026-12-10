package org.firstinspires.ftc.teamcode.tests;


import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Limelight;
@TeleOp
public class LimelightTest extends OpMode {
    Limelight limelight;
    @Override
    public void init() {
        limelight = new Limelight(hardwareMap.get(Limelight3A.class, "limelight"));
        limelight.start();
        limelight.setPipeline(0);
    }

    @Override
    public void loop() {
        limelight.getResult();
        limelight.getDetected();
        limelight.getAprilTag();
        telemetry.addLine("Detected: "+ limelight.getDetected());
    }
}

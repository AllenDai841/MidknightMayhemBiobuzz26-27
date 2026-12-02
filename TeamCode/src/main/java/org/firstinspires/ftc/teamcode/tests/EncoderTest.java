package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
@TeleOp(name = "Encoder Test")
public class EncoderTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        DcMotorEx xPod = hardwareMap.get(DcMotorEx.class, "bl");
        DcMotorEx yPod = hardwareMap.get(DcMotorEx.class, "br");

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("X Encoder", xPod.getCurrentPosition());
            telemetry.addData("Y Encoder", yPod.getCurrentPosition());
            telemetry.update();
        }
    }
}

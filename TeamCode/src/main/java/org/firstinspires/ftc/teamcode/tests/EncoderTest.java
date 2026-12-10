package org.firstinspires.ftc.teamcode.tests;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "Encoder Test")
public class EncoderTest extends OpMode {
    DcMotorEx xPod;
    DcMotorEx yPod;
    IMU imu;

    @Override
    public void init() {
        xPod = hardwareMap.get(DcMotorEx.class, "bl");
        yPod = hardwareMap.get(DcMotorEx.class, "br");
        xPod.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        yPod.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        xPod.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        yPod.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));
        imu.resetYaw();
    }

    @Override
    public void loop(){
        double heading = imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.RADIANS);

        telemetry.addData("Heading (Radians)", heading);
        telemetry.addData("Heading (Degrees)", Math.toDegrees(heading));

        telemetry.addData("X Encoder", xPod.getCurrentPosition());
        telemetry.addData("Y Encoder", yPod.getCurrentPosition());
        telemetry.update();

    }
}

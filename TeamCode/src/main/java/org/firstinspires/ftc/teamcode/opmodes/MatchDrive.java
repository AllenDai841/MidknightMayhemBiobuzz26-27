package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.subsystems.Drive;
import org.firstinspires.ftc.teamcode.subsystems.Motor;
import org.firstinspires.ftc.teamcode.subsystems.robot.Intake;
import org.firstinspires.ftc.teamcode.subsystems.robot.RobotManager;
import org.firstinspires.ftc.teamcode.subsystems.robot.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.robot.ShooterManager;
import org.firstinspires.ftc.teamcode.subsystems.robot.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.robot.TransferManager;


@TeleOp (name = "Match Drive(use this)", group = "1 - Match")
public class MatchDrive extends OpMode {

    Drive drive;
    RobotManager manager;

    @Override
    public void init() {
        drive = new Drive(hardwareMap);
        manager = new RobotManager(new TransferManager(new Transfer(new Motor(hardwareMap.get(DcMotorEx.class, "transfer"), 28, 1), hardwareMap.get(CRServo.class, "blocker"))), new ShooterManager(new Shooter(new Motor(hardwareMap.get(DcMotorEx.class, "shooter"), 28, 1))), new Intake(new Motor(hardwareMap.get(DcMotorEx.class, "intake"), 28, 1)), telemetry);
        manager.setState(0);
    }

    @Override
    public void loop() {
        if(gamepad1.right_bumper) {
            drive.drive(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    0.5
            );
            telemetry.addData("slow", 1);
        }
        else{
            drive.drive(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    1
            );
            telemetry.addData("fast", 1);
        }
        if(gamepad1.aWasPressed()){//stop
            manager.setState(0);
        }
        if(gamepad1.bWasPressed()){//intake
            manager.setState(1);
        }
        if(gamepad1.yWasPressed()){//spin up/prep shoot
            manager.setState(2);
        }
        if(gamepad1.x){//hold to shoot
            manager.setState(3);
        }
        if(gamepad1.xWasReleased()){
            manager.setState(2);
        }
        if(gamepad1.leftBumperWasPressed()){
            manager.setState(4);
        }
        manager.run();
    }
}
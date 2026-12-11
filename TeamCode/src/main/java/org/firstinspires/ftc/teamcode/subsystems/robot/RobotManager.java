package org.firstinspires.ftc.teamcode.subsystems.robot;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class RobotManager {
    TransferManager transferManager;
    ShooterManager shooterManager;
    Intake intake;
    Telemetry telemetry;
    //0: nothing
    //1: intaking
    //2: spin up
    //3: shoot
    //4: reverse
    int state = 0;
    public void setState(int state){
        this.state = state;
    }
    public RobotManager(TransferManager transferManager,ShooterManager shooterManager, Intake intake, Telemetry telemetry){
        this.transferManager = transferManager;
        this.shooterManager = shooterManager;
        this.intake = intake;
        intake.setTargetRPM(1000);
        this.telemetry = telemetry;
    }
    public void nothing(){
        if(state == 0) {
            transferManager.setState(0);
            shooterManager.setState(0);
            intake.stopIntake();
            runSub();
            telemetry.addData("State: ", "nothing");
        }
    }
    public void intaking(){
        if(state == 1){
            transferManager.setState(0);
            shooterManager.setState(0);
            intake.startIntake();
            runSub();
            telemetry.addData("State: ", "intake");
        }
    }
    public void spinUp(){
        if(state == 2){
            transferManager.setState(1);
            shooterManager.setState(1);
            intake.stopIntake();
            runSub();
            telemetry.addData("State: ", "spin up");
        }
    }
    public void shoot(){
        if(state == 3){
            if(shooterManager.enoughPower()) {
                transferManager.setState(2);
                shooterManager.setState(1);
                intake.stopIntake();
                runSub();
            }
            else{
                state = 2;
                runSub();
            }
            telemetry.addData("State: ", "shooting");
        }
    }
    public void reverse(){
        if(state == 4){
            transferManager.setState(3);
            shooterManager.setState(0);
            intake.reverseIntake();
            runSub();
            telemetry.addData("State: ", "reverse");
        }
    }
    public void run(){
        nothing();
        intaking();
        spinUp();
        shoot();
        reverse();
    }
    public void runSub(){
        transferManager.run();
        shooterManager.run();
    }

}

package org.firstinspires.ftc.teamcode.subsystems.robot;

public class RobotManager {
    TransferManager transferManager;
    ShooterManager shooterManager;
    Intake intake;
    //0: nothing
    //1: intaking
    //2: spin up
    //3: shoot
    //4: reverse
    int state = 0;
    public void setState(int state){
        this.state = state;
    }
    public RobotManager(TransferManager transferManager,ShooterManager shooterManager, Intake intake){
        this.transferManager = transferManager;
        this.shooterManager = shooterManager;
        this.intake = intake;
        intake.setTargetRPM(1000);
    }
    public void nothing(){
        if(state == 0) {
            transferManager.setState(0);
            shooterManager.setState(0);
            intake.stopIntake();
            runSub();
        }
    }
    public void intaking(){
        if(state == 1){
            transferManager.setState(0);
            shooterManager.setState(0);
            intake.startIntake();
            runSub();
        }
    }
    public void spinUp(){
        if(state == 2){
            transferManager.setState(1);
            shooterManager.setState(1);
            intake.stopIntake();
            runSub();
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
        }
    }
    public void reverse(){
        if(state == 4){
            transferManager.setState(3);
            shooterManager.setState(0);
            intake.reverseIntake();
            runSub();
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

package org.firstinspires.ftc.teamcode.subsystems.robot;

public class ShooterManager {
    Shooter shooter;
    //0: rest
    //1: spin up
    int state;
    double rpm;
    final double requiredRPM = 3000;
    public ShooterManager(Shooter shooter){
        this.shooter = shooter;
        state = 0;
    }
    public void setShooterRPM(double rpm){
        this.rpm = rpm;
    }

    public void rest(){
        if(state == 0){
            setShooterRPM(0);
            shooter.stopShooter();
        }
    }
    public void spinUp(){
        if(state == 1){
            setShooterRPM(calculateRPM());
            runShooter();
        }
    }
    public boolean enoughPower(){
        return shooter.getRPM() > requiredRPM;
    }


    public double calculateRPM(){//change this later for distance calculation
        return 3500;
    }
    public void runShooter(){
        shooter.startShooter();
    }
    public void run(){
        rest();
        spinUp();
    }
    public void setState(int state){
        this.state = state;
    }

}

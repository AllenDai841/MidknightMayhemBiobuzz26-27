package org.firstinspires.ftc.teamcode.subsystems.robot;

public class ShooterManager {
    Shooter shooter;
    //0: rest
    //1: spin up
    //2: shoot
    int state;
    double rpm;
    public ShooterManager(Shooter shooter){
        this.shooter = shooter;
        state = 0;
    }
    public void setShooterRPM(double rpm){
        this.rpm = rpm;
    }

    public void rest(int state){
        if(state == 0){
            setShooterRPM(0);
        }
    }
    public void spinUp(int state){
        if(state == 1){
            setShooterRPM(calculateRPM());
            runShooter();
        }
    }

    public double calculateRPM(){//change this later for distance calculation
        return 3500;
    }
    public void runShooter(){
        shooter.startShooter();
    }

}

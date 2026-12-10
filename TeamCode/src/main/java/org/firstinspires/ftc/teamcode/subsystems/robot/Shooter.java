package org.firstinspires.ftc.teamcode.subsystems.robot;

import org.firstinspires.ftc.teamcode.subsystems.Motor;

public class Shooter{
    Motor shotMotor;
    double rpm;
    public Shooter(Motor shotMotor){
        this.shotMotor = shotMotor;
        rpm = 0;
        this.shotMotor.stop();
    }
    public void setTargetRPM(double rpm){
        this.rpm = rpm;
    }
    public void startShooter(){
        shotMotor.setRPM(rpm);
    }
    public void stopShooter(){
        shotMotor.stop();
    }
    public double getRPM(){
        return shotMotor.getRPM();
    }

}

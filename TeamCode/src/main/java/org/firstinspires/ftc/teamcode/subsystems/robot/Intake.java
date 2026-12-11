package org.firstinspires.ftc.teamcode.subsystems.robot;


import org.firstinspires.ftc.teamcode.subsystems.Motor;

public class Intake{
    Motor intakeMotor;
    double rpm;
    public Intake(Motor intakeMotor){
        this.intakeMotor = intakeMotor;
        rpm = 0;
        this.intakeMotor.stop();
    }
    public void setTargetRPM(double rpm){
        this.rpm = rpm;
    }
    public void startIntake(){
        intakeMotor.setRPM(rpm);
    }
    public void reverseIntake(){
        intakeMotor.setRPM(-rpm);
    }
    public void stopIntake(){
        intakeMotor.stop();
    }
    public double getRPM(){
        return intakeMotor.getRPM();
    }

}

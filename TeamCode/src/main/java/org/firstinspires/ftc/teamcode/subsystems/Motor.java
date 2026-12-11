package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Motor{
    DcMotorEx motor;
    double ticksPerRevolution;
    double gearRatio;
    public Motor(DcMotorEx motor, double ticksPerRevolution, double gearRatio){
        this.motor = motor;
        this.ticksPerRevolution = ticksPerRevolution;
        this.gearRatio = gearRatio; // 1 : gearRatio
    }
    public Motor(DcMotorEx motor, double ticksPerRevolution){
        this.motor = motor;
        this.ticksPerRevolution = ticksPerRevolution;
        this.gearRatio = 1; // 1 : gearRatio
    }

    public void setRPM(double rpm){
        motor.setVelocity(ticksPerRevolution * rpm / 60 * gearRatio);
    }
    public void setPower(double power){
        motor.setPower(power);
    }
    public void setMode(DcMotorEx.RunMode mode){
        motor.setMode(mode);
    }
    public double getVelocity(){
        return motor.getVelocity();
    }
    public double getRPM(){
        return motor.getVelocity() * 60 / ticksPerRevolution;
    }

    public void stop(){
        motor.setPower(0);
    }

}

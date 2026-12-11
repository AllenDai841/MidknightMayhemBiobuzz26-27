package org.firstinspires.ftc.teamcode.subsystems.robot;

import com.qualcomm.robotcore.hardware.CRServo;

import org.firstinspires.ftc.teamcode.subsystems.Motor;

public class Transfer{
    Motor transferMotor;
    double rpm;
    CRServo blocker;
    double blockerPower;
    public Transfer(Motor transferMotor, CRServo blocker){
        this.transferMotor = transferMotor;
        rpm = 0;
        this.transferMotor.stop();
        this.blocker = blocker;
        blockerPower = 0.5;
    }
    public void setTargetRPM(double rpm){
        this.rpm = rpm;
    }
    public void startTransfer(){
        transferMotor.setRPM(rpm);
    }
    public void stopTransfer(){
        transferMotor.stop();
    }
    public double getRPM(){
        return transferMotor.getRPM();
    }
    public void runBlocker(){
        blocker.setPower(1);
    }
    public void stopBlocker(){
        blocker.setPower(0);
    }
    public void startBlocker(){
        blocker.setPower(blockerPower);
    }
    public void setBlockerPower(double power){
        blockerPower = power;
    }

}

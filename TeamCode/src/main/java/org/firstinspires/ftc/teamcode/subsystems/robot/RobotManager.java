package org.firstinspires.ftc.teamcode.subsystems.robot;

public class RobotManager {
    TransferManager transferManager;
    ShooterManager shooterManager;
    public RobotManager(TransferManager transferManager,ShooterManager shooterManager){
        this.transferManager = transferManager;
        this.shooterManager = shooterManager;
    }
}

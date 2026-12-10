package org.firstinspires.ftc.teamcode.subsystems.robot;

public class TransferManager {
    Transfer transfer;
    public TransferManager(Transfer transfer){
        this.transfer = transfer;
        transfer.setTargetRPM(3500);
    }
    public void startTransfer(){
        transfer.startTransfer();
    }
    public void stopTransfer(){
        transfer.stopTransfer();
    }
}

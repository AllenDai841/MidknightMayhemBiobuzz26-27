package org.firstinspires.ftc.teamcode.subsystems.robot;

public class TransferManager {
    Transfer transfer;
    //0: both rest
    //1: run + block
    //2: run + no block
    int state = 0;
    public void setState(int state){
        this.state = state;
    }
    public TransferManager(Transfer transfer){
        this.transfer = transfer;
        transfer.setTargetRPM(3500);
    }
    public void bothRest(){
        if(state == 0){
            transfer.stopTransfer();
            transfer.stopBlocker();
        }
    }
    public void runBlock(){
        if(state == 1){
            transfer.startTransfer();
            transfer.stopBlocker();
        }
    }
    public void runShot(){
        if(state == 2){
            transfer.startTransfer();
            transfer.startBlocker();
        }
    }
    public void run(){
        bothRest();
        runBlock();
        runShot();
    }
}

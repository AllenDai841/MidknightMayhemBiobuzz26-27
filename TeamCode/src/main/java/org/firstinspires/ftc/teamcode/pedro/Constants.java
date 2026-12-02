package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {
    public static Follower create(HardwareMap h) {
        // return new Follower(Drivetrain, Localizer, Foresight);
        return null;
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("fl");
        c.frontRightName.set("fr");
        c.backLeftName.set("bl");
        c.backRightName.set("br");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.manualBrakeMode.set(true);

    });
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");//0.468+1.503
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(5.283);
        c.yPodOffset.set(-1.971);
        c.forwardTicksToInches.set(0.001979);
        c.strafeTicksToInches.set(0.001979);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });
    /*
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(-9.518357240559263);
        c.yPodOffset.set(0.5783755044871288);
        c.forwardTicksToInches.set(0.0037098990699534996);
        c.strafeTicksToInches.set(0.0018755032242930914);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });

     */
    /*
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(4585.830129413884);
        c.yPodOffset.set(51.150586171082566);
        c.forwardTicksToInches.set(1.7948635046585502);
        c.strafeTicksToInches.set(0.028862721598187133);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });

     */
    /*
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(-5.170070158086627);
        c.yPodOffset.set(8.036815801843275);
        c.forwardTicksToInches.set(0.0019683213251265553);
        c.strafeTicksToInches.set(0.003068173537745354);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });

     */
    /*
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(5.787411663801413);
        c.yPodOffset.set(-2.1011238863920436);
        c.forwardTicksToInches.set(0.0025892165821499334);
        c.strafeTicksToInches.set(0.003094112630767069);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });
    */

    /*
    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("bl");
        c.yPodName.set("br");
        c.imuName.set("imu");
        c.xPodOffset.set(19.415168179538256);
        c.yPodOffset.set(-1.7000856531006647);
        c.forwardTicksToInches.set(0.0019792987295659905);
        c.strafeTicksToInches.set(0.13839444607527854);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
    });
*/

}
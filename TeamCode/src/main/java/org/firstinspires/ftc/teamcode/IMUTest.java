package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

@TeleOp(name = "IMU Test")
public class IMUTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        IMU imu = hardwareMap.get(IMU.class, "imu");

        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));

        waitForStart();

        imu.resetYaw();

        while (opModeIsActive()) {

            telemetry.addData("Yaw",
                    imu.getRobotYawPitchRollAngles()
                            .getYaw(AngleUnit.DEGREES));

            telemetry.addData("Pitch",
                    imu.getRobotYawPitchRollAngles()
                            .getPitch(AngleUnit.DEGREES));

            telemetry.addData("Roll",
                    imu.getRobotYawPitchRollAngles()
                            .getRoll(AngleUnit.DEGREES));

            telemetry.update();
        }
    }
}
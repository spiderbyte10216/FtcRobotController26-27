
package org.firstinspires.ftc.teamcode.Mechanisms;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "flywheelAndIntake", group = "Mecanum")
public class flywheelAndIntake extends LinearOpMode {

    private DcMotorEx flywheel;

    private DcMotorEx intake;
    private Servo servo;
    private Servo servo1;

    // Target speed in encoder ticks per second
    private static final double TARGET_VELOCITY = -1500.0;

    @Override
    public void runOpMode() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        servo = hardwareMap.get(Servo.class, "servo");
        servo1 = hardwareMap.get(Servo.class, "servo1");

        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);

        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Hold A to spin at a constant target speed
            if (gamepad1.a) {
                flywheel.setVelocity(TARGET_VELOCITY);
            } else {
                flywheel.setVelocity(0);
            }

            // Original servo controls
            //originally 0.6
            if (gamepad1.x) {
                servo.setPosition(0.55);
            }

            //originally 0.3
            if (gamepad1.b) {
                servo.setPosition(0.3);
            }

            if (gamepad1.dpad_right) {
                servo1.setPosition(0.85);
            }

            if (gamepad1.dpad_left) {
                servo1.setPosition(0.4);
            }

            if (gamepad1.y) {
                intake.setPower(0.5);
            } else {
                intake.setPower(0);
            }

            telemetry.addData(
                    "Target Velocity",
                    gamepad1.a ? TARGET_VELOCITY : 0
            );

            telemetry.addData(
                    "Actual Velocity",
                    flywheel.getVelocity()
            );

            telemetry.addData(
                    "Encoder Ticks",
                    flywheel.getCurrentPosition()
            );

            telemetry.update();
        }

        flywheel.setVelocity(0);
    }
}

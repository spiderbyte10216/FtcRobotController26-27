
package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Turret Servo Direction Test")
public class TurretServoTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        CRServo servo1 = hardwareMap.get(
                CRServo.class, "turretServo1");

        CRServo servo2 = hardwareMap.get(
                CRServo.class, "turretServo2");

        DcMotorEx encoder = hardwareMap.get(
                DcMotorEx.class, "turretEncoder");

        servo1.setDirection(CRServo.Direction.FORWARD);
        servo2.setDirection(CRServo.Direction.FORWARD);

        servo1.setPower(0);
        servo2.setPower(0);

        telemetry.addLine("Hold right bumper for +0.08");
        telemetry.addLine("Hold left bumper for -0.08");
        telemetry.addLine("Release to stop");
        telemetry.update();

        waitForStart();

        int zeroTicks = encoder.getCurrentPosition();

        try {
            while (opModeIsActive()) {

                double power = 0;

                if (gamepad1.right_bumper
                        && !gamepad1.left_bumper) {
                    power = 0.08;
                }

                if (gamepad1.left_bumper
                        && !gamepad1.right_bumper) {
                    power = -0.08;
                }

                servo1.setPower(power);
                servo2.setPower(power);

                int ticks =
                        encoder.getCurrentPosition() - zeroTicks;

                telemetry.addData("Power", power);
                telemetry.addData("Encoder Ticks", ticks);
                telemetry.update();
            }
        } finally {
            servo1.setPower(0);
            servo2.setPower(0);
        }
    }
}

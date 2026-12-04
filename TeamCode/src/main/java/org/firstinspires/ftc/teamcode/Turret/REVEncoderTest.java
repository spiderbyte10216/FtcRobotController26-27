
package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "REV Encoder Test")
public class REVEncoderTest extends OpMode {

    private DcMotorEx encoder;

    private static final double TICKS_PER_REV = 8192.0;

    @Override
    public void init() {

        encoder = hardwareMap.get(
                DcMotorEx.class, "turretEncoder"
        );

        encoder.setMode(
                DcMotor.RunMode.STOP_AND_RESET_ENCODER
        );

        encoder.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );

        telemetry.addLine("Encoder Initialized!");
        telemetry.update();
    }

    @Override
    public void loop() {

        int ticks = encoder.getCurrentPosition();

        double angle = ticks * 360.0 / TICKS_PER_REV;

        telemetry.addData("Encoder Ticks", ticks);
        telemetry.addData("Angle", "%.2f", angle);

        telemetry.update();
    }
}

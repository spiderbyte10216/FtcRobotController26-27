package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@TeleOp(name = "Encoder Test")
public class EncoderTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotorEx lf = hardwareMap.get(DcMotorEx.class, "lf");
        DcMotorEx lr = hardwareMap.get(DcMotorEx.class, "lr");
        DcMotorEx rf = hardwareMap.get(DcMotorEx.class, "rf");
        DcMotorEx rr = hardwareMap.get(DcMotorEx.class, "rr");

        waitForStart();
//2041-rr     1975-lr    1956-lf
        while (opModeIsActive()) {

            telemetry.addData("lf", lf.getCurrentPosition());
            telemetry.addData("lr", lr.getCurrentPosition());
            telemetry.addData("rf", rf.getCurrentPosition());
            telemetry.addData("rr", rr.getCurrentPosition());

            telemetry.update();
        }
    }
}
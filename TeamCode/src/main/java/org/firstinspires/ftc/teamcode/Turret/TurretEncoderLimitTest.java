
package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret Encoder Limit Test")
public class TurretEncoderLimitTest extends LinearOpMode {

    // -------- ENCODER CONFIGURATION --------

    // REV-11-1271 V1 quadrature counts per revolution.
    // Verify against your actual encoder and measured ticks.
    private static final double ENCODER_CPR = 8192.0;

    private static final double DRIVE_TEETH = 24.0;
    private static final double TURRET_TEETH = 120.0;

    private static final double GEAR_RATIO =
            TURRET_TEETH / DRIVE_TEETH;

    private static final double TICKS_PER_TURRET_REV =
            ENCODER_CPR * GEAR_RATIO;

    // Change if your encoder counts in the opposite direction.
    private static final int ENCODER_SIGN = 1;

    // -------- ROTATION LIMITS --------

    private static final double MIN_ANGLE = -170.0;
    private static final double MAX_ANGLE = 170.0;

    // Begin stopping well before the software endpoints.
    private static final double SLOW_ZONE = 20.0;

    // -------- SERVO CONFIGURATION --------

    // Low power for testing.
    private static final double TEST_POWER = 0.10;

    // Minimum power scale near limits.
    // Actual CR servos may not move at this power.
    private static final double MIN_POWER_SCALE = 0.35;

    // Encoder movement watchdog.
    private static final double WATCHDOG_SECONDS = 0.50;
    private static final int MIN_WATCHDOG_TICKS = 5;

    private CRServo servo1;
    private CRServo servo2;
    private DcMotorEx encoder;

    private int zeroTicks;
    private boolean fault = false;
    private String faultMessage = "None";

    @Override
    public void runOpMode() {

        // -------- HARDWARE INITIALIZATION --------

        servo1 = hardwareMap.get(
                CRServo.class, "turretServo1");

        servo2 = hardwareMap.get(
                CRServo.class, "turretServo2");

        encoder = hardwareMap.get(
                DcMotorEx.class, "turretEncoder");

        servo1.setDirection(CRServo.Direction.FORWARD);
        servo2.setDirection(CRServo.Direction.FORWARD);

        servo1.setPower(0);
        servo2.setPower(0);

        // This port is used only for encoder feedback.
        encoder.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        encoder.setPower(0);

        // IMPORTANT:
        // Physically center the turret before INIT.
        zeroTicks = encoder.getCurrentPosition();

        telemetry.addLine("Turret Encoder Limit Test");
        telemetry.addLine("Home position recorded at INIT");
        telemetry.addLine("Hold RB: Positive rotation");
        telemetry.addLine("Hold LB: Negative rotation");
        telemetry.addLine("Release: Stop");
        telemetry.addLine("Press Y: Clear fault (at rest)");
        telemetry.addLine("VERIFY HOME BEFORE START");
        telemetry.update();

        waitForStart();

        ElapsedTime watchdog = new ElapsedTime();
        int watchdogStartTicks = encoder.getCurrentPosition();
        int lastTicks = watchdogStartTicks;

        double commandedPower = 0;

        try {

            while (opModeIsActive()) {

                // -------- READ ENCODER --------

                int currentTicks = encoder.getCurrentPosition();
                int relativeTicks = currentTicks - zeroTicks;

                double angle = ENCODER_SIGN
                        * relativeTicks
                        * 360.0 / TICKS_PER_TURRET_REV;

                // -------- GAMEPAD INPUT --------

                boolean positive =
                        gamepad1.right_bumper;

                boolean negative =
                        gamepad1.left_bumper;

                double requestedPower = 0;

                if (positive && !negative) {
                    requestedPower = TEST_POWER;
                } else if (negative && !positive) {
                    requestedPower = -TEST_POWER;
                }

                // -------- BASIC SAFETY --------

                if (!Double.isFinite(angle)) {
                    fault = true;
                    faultMessage = "Invalid encoder angle";
                }

                if (angle < MIN_ANGLE || angle > MAX_ANGLE) {
                    fault = true;
                    faultMessage = "Outside software limits";
                }

                // Encoder direction check:
                // Positive power must increase measured angle.
                if (commandedPower > 0
                        && ENCODER_SIGN * (currentTicks - lastTicks)
                        < -3) {
                    fault = true;
                    faultMessage = "Encoder moving wrong direction";
                }

                if (commandedPower < 0
                        && ENCODER_SIGN * (currentTicks - lastTicks)
                        > 3) {
                    fault = true;
                    faultMessage = "Encoder moving wrong direction";
                }

                // -------- LIMIT CONTROL --------

                double safePower = requestedPower;

                // Stop commands that would exceed a limit.
                if ((angle >= MAX_ANGLE && safePower > 0)
                        || (angle <= MIN_ANGLE && safePower < 0)) {
                    safePower = 0;
                }

                // Gradually reduce commanded power near limits.
                double distanceToLimit;

                if (safePower > 0) {
                    distanceToLimit = MAX_ANGLE - angle;
                } else if (safePower < 0) {
                    distanceToLimit = angle - MIN_ANGLE;
                } else {
                    distanceToLimit = SLOW_ZONE;
                }

                if (safePower != 0
                        && distanceToLimit < SLOW_ZONE) {

                    double scale = Range.clip(
                            distanceToLimit / SLOW_ZONE,
                            MIN_POWER_SCALE, 1.0);

                    safePower *= scale;
                }

                // -------- ENCODER WATCHDOG --------

                // If commanded to move, encoder ticks
                // must change within the watchdog interval.
                if (requestedPower == 0) {
                    watchdog.reset();
                    watchdogStartTicks = currentTicks;

                } else if (watchdog.seconds()
                        >= WATCHDOG_SECONDS) {

                    int tickChange = Math.abs(
                            currentTicks - watchdogStartTicks);

                    if (tickChange < MIN_WATCHDOG_TICKS
                            && Math.abs(safePower) > 0) {
                        fault = true;
                        faultMessage = "Encoder not moving";
                    }

                    watchdog.reset();
                    watchdogStartTicks = currentTicks;
                }

                // -------- FAULT HANDLING --------

                if (fault) {
                    safePower = 0;
                }

                // Only clear fault when no bumper is held.
                if (gamepad1.y
                        && !positive
                        && !negative
                        && requestedPower == 0) {

                    // Do not clear while outside limits.
                    if (angle >= MIN_ANGLE
                            && angle <= MAX_ANGLE) {
                        fault = false;
                        faultMessage = "None";
                        watchdog.reset();
                        watchdogStartTicks = currentTicks;
                    }
                }

                // -------- SERVO OUTPUT --------

                servo1.setPower(safePower);
                servo2.setPower(safePower);

                commandedPower = safePower;
                lastTicks = currentTicks;

                // -------- TELEMETRY --------

                telemetry.addLine(
                        "----- TURRET LIMIT TEST -----");

                telemetry.addData(
                        "Encoder Ticks", relativeTicks);

                telemetry.addData(
                        "Turret Angle", "%.2f deg", angle);

                telemetry.addData(
                        "Min Limit", MIN_ANGLE);

                telemetry.addData(
                        "Max Limit", MAX_ANGLE);

                telemetry.addData(
                        "Distance to Min",
                        "%.2f deg", angle - MIN_ANGLE);

                telemetry.addData(
                        "Distance to Max",
                        "%.2f deg", MAX_ANGLE - angle);

                telemetry.addData(
                        "Requested Power",
                        "%.3f", requestedPower);

                telemetry.addData(
                        "Commanded Power",
                        "%.3f", commandedPower);

                telemetry.addData(
                        "Fault", fault);

                telemetry.addData(
                        "Fault Message", faultMessage);

                telemetry.addLine(
                        "RB = + | LB = - | Y = Clear Fault");

                telemetry.update();

                idle();
            }

        } finally {

            // Stop servos whenever OpMode exits.
            servo1.setPower(0);
            servo2.setPower(0);
        }
    }
}

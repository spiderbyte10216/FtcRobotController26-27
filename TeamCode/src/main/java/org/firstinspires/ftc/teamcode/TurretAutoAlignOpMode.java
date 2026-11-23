
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.List;

@TeleOp(name = "Turret Continuous Auto Align")
public class TurretAutoAlignOpMode extends OpMode {

    private Limelight3A limelight;
    private TurretMechanism turret;

    // AprilTag pipeline
    private static final int PIPELINE = 3;

    // Maximum frame age in milliseconds
    private static final double MAX_STALENESS_MS = 150;

    // -------- HIVE SIDES --------

    private final String[] hiveNames = {
            "Red Scoring",
            "Red Audience",
            "Blue Audience",
            "Blue Scoring"
    };

    private final int[][] hiveTags = {
            {30, 31, 32, 33},
            {34, 35, 36, 37},
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private int selectedHive = 0;

    // -------- PD TUNING --------

    private final double[] stepSizes = {
            0.1, 0.01, 0.001, 0.0001, 0.00001
    };

    private int stepIndex = 2;

    private boolean lastA, lastB, lastX;
    private boolean lastLeft, lastRight;
    private boolean lastUp, lastDown;

    @Override
    public void init() {

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        turret = new TurretMechanism();
        turret.init(hardwareMap);

        limelight.pipelineSwitch(PIPELINE);

        telemetry.addLine("Turret Initialized");
        telemetry.addLine("Tracking Disabled");
        telemetry.update();
    }

    @Override
    public void start() {
        limelight.start();
        turret.resetController();
    }

    @Override
    public void loop() {

        // -------- GAMEPAD --------

        boolean a = gamepad1.a;
        boolean b = gamepad1.b;
        boolean x = gamepad2.x; //change to gamepad 1

        boolean left = gamepad1.dpad_left;
        boolean right = gamepad1.dpad_right;
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        // A: Change hive side
        if (a && !lastA) {
            selectedHive =
                    (selectedHive + 1) % hiveTags.length;

            turret.setArmed(false);
        }

        // X: Toggle tracking
        if (x && !lastX) {
            turret.setArmed(!turret.isArmed());
        }

        // B: Change tuning step size
        if (b && !lastB) {
            stepIndex =
                    (stepIndex + 1) % stepSizes.length;
        }

        double step = stepSizes[stepIndex];

        if (left && !lastLeft) {
            turret.setkP(turret.getkP() - step);
        }

        if (right && !lastRight) {
            turret.setkP(turret.getkP() + step);
        }

        if (up && !lastUp) {
            turret.setkD(turret.getkD() + step);
        }

        if (down && !lastDown) {
            turret.setkD(turret.getkD() - step);
        }

        lastA = a;
        lastB = b;
        lastX = x;
        lastLeft = left;
        lastRight = right;
        lastUp = up;
        lastDown = down;

        // -------- LIMELIGHT 3D DETECTION --------

        LLResult result = limelight.getLatestResult();

        boolean fresh = result != null
                && result.isValid()
                && result.getStaleness() >= 0
                && result.getStaleness()
                <= MAX_STALENESS_MS;

        double sumX = 0;
        double sumY = 0;
        double sumZ = 0;

        int visibleTags = 0;
        boolean[] found = new boolean[4];

        if (fresh) {

            for (LLResultTypes.FiducialResult tag :
                    result.getFiducialResults()) {

                int detectedID = tag.getFiducialId();


                for (int i = 0; i < 4; i++) {

                    if (detectedID
                            == hiveTags[selectedHive][i]
                            && !found[i]) {

                        Pose3D pose =
                                tag.getTargetPoseCameraSpace();


                        if (pose == null
                                || pose.getPosition() == null) {
                            continue;
                        }

                        double tagX = pose.getPosition()
                                .toUnit(DistanceUnit.METER).x;

                        double tagY = pose.getPosition()
                                .toUnit(DistanceUnit.METER).y;

                        double tagZ = pose.getPosition()
                                .toUnit(DistanceUnit.METER).z;

                        if (!Double.isFinite(tagX)
                                || !Double.isFinite(tagY)
                                || !Double.isFinite(tagZ)
                                || tagZ <= 0) {
                            continue;
                        }

                        sumX += tagX;
                        sumY += tagY;
                        sumZ += tagZ;

                        found[i] = true;
                        visibleTags++;

                        //found[i] = true;
                        //visibleTags++;
                    }
                }
            }
        }

        // -------- CALCULATE 3D CENTER --------

        Double targetError = null;

        double centerX = 0;
        double centerY = 0;
        double centerZ = 0;

        // Require all four tags
        if (visibleTags == 4) {

            centerX = sumX / 4.0;
            centerY = sumY / 4.0;
            centerZ = sumZ / 4.0;

            // Horizontal aiming error in degrees
            targetError = -Math.toDegrees(
                    Math.atan2(centerX, centerZ));
        }

        // -------- CONTINUOUS PD CONTROL --------

        turret.update(targetError);

        // -------- TELEMETRY --------

        telemetry.addData(
                "Tracking",
                turret.isArmed() ? "ENABLED" : "DISABLED");

        telemetry.addData(
                "Hive Side", hiveNames[selectedHive]);

        telemetry.addData(
                "Visible Tags", visibleTags);

        telemetry.addData("Fresh Frame", fresh);

        if (targetError != null) {

            telemetry.addData(
                    "Center X (m)", "%.3f", centerX);

            telemetry.addData(
                    "Center Y (m)", "%.3f", centerY);

            telemetry.addData(
                    "Center Z (m)", "%.3f", centerZ);

            telemetry.addData(
                    "Aim Error (deg)", "%.2f", targetError);

        } else {
            telemetry.addLine(
                    "Target unavailable - turret stopped");
        }

        telemetry.addLine("------ ENCODER ------");

        telemetry.addData(
                "Encoder Ticks", turret.getEncoderTicks());

        telemetry.addData(
                "Turret Angle",
                "%.2f", turret.getTurretAngle());

        telemetry.addData(
                "Within Limits", turret.isWithinLimits());

        telemetry.addData(
                "Servo Power",
                "%.3f", turret.getCommandedPower());

        telemetry.addLine("------ PD TUNING ------");

        telemetry.addData("kP", "%.5f", turret.getkP());
        telemetry.addData("kD", "%.5f", turret.getkD());
        telemetry.addData(
                "Step Size", "%.5f", step);

        telemetry.update();
    }

    @Override
    public void stop() {
        turret.setArmed(false);
        limelight.stop();
    }
}

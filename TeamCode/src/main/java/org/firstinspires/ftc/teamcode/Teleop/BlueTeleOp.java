package org.firstinspires.ftc.teamcode.Teleop;

import static java.lang.Math.abs;
import static java.lang.Math.max;

import com.qualcomm.robotcore.hardware.ColorSensor;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Turret.TurretMechanism;

@Config
@TeleOp(name = "Blue TeleOp", group = "Mecanum")
public class BlueTeleOp extends OpMode {

    // -------- DRIVETRAIN HARDWARE --------

    private DcMotor rightFront;
    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightBack;

    // -------- FLYWHEEL AND INTAKE HARDWARE --------

    private DcMotorEx flywheel;
    private DcMotorEx intake;

    private Servo servo;
    private Servo servo1;

    private ColorSensor colorSensor;

    public static double YELLOW_RATIO = 1.5;
    public static double BLUE_RATIO = 1.5;
    public static int MIN_BRIGHTNESS = 100;
    public static double POLLEN_SERVO = 0.45;
    public static double POLLEN_SERVO1 = 0.15     ;
    public static double NECTAR_SERVO = 0.9;
    public static double NECTAR_SERVO1 = 0.55;
    public static double BLOCKING_POSITION = 0.0;
    public static double SHOOT_TIMEOUT = 0.5;

    private boolean shooting = false;
    private boolean previousDpadUp = false;
    private String gamePiece = "None";
    private double lastDetectionTime = 0;

    // Target speed in encoder ticks per second
    public static double TARGET_VELOCITY = 1250.0;

    // Flywheel velocity PIDF - editable live in FTC Dashboard
    public static double FLYWHEEL_P = 15.0;
    public static double FLYWHEEL_I = 0.0;
    public static double FLYWHEEL_D = 2.5;
    public static double FLYWHEEL_F = 13.5;

    private double appliedP = Double.NaN;
    private double appliedI = Double.NaN;
    private double appliedD = Double.NaN;
    private double appliedF = Double.NaN;

    // -------- TURRET HARDWARE --------

    private Limelight3A limelight;
    private TurretMechanism turret;

    private static final int PIPELINE = 3;
    private static final double MAX_STALENESS_MS = 150;

    // -------- HIVE SIDES --------

    private final String[] hiveNames = {"Blue Audience", "Blue Scoring"};
    private final int[][] hiveTags = {
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private int previousTarget = -1;

    // -------- PD TUNING --------

    private final double[] stepSizes = {
            0.1, 0.01, 0.001, 0.0001, 0.00001
    };

    private int stepIndex = 2;

    private boolean lastB, lastX;
    private boolean lastLeft, lastRight;
    private boolean lastUp, lastDown;

    // -------- INITIALIZATION --------

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        telemetry.addLine("Initializing...");
        telemetry.update();

        initDrivetrain();
        initFlywheelAndIntake();
        initTurret();

        telemetry.addLine("All mechanisms initialized");
        telemetry.addLine("Turret tracking disabled");
        telemetry.update();
    }

    private void initDrivetrain() {

        rightFront = hardwareMap.get(
                DcMotor.class, "rf");

        leftFront = hardwareMap.get(
                DcMotor.class, "lf");

        leftBack = hardwareMap.get(
                DcMotor.class, "lr");

        rightBack = hardwareMap.get(
                DcMotor.class, "rr");

        leftFront.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rightFront.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftBack.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        rightBack.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        leftFront.setDirection(
                DcMotorSimple.Direction.FORWARD);

        rightFront.setDirection(
                DcMotorSimple.Direction.REVERSE);

        leftBack.setDirection(
                DcMotorSimple.Direction.FORWARD);

        rightBack.setDirection(
                DcMotorSimple.Direction.REVERSE);
    }

    private void initFlywheelAndIntake() {

        flywheel = hardwareMap.get(
                DcMotorEx.class, "flywheel");

        intake = hardwareMap.get(
                DcMotorEx.class, "intake");

        servo = hardwareMap.get(
                Servo.class, "servo");

        servo1 = hardwareMap.get(
                Servo.class, "servo1");

        colorSensor = hardwareMap.get(ColorSensor.class, "color");
        colorSensor.enableLed(true);
        servo1.setPosition(BLOCKING_POSITION);

        flywheel.setDirection(
                DcMotorSimple.Direction.FORWARD);

        flywheel.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        applyFlywheelPIDF();
        flywheel.setVelocity(0);
        intake.setPower(0);
    }

    private void initTurret() {

        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        turret = new TurretMechanism();
        turret.init(hardwareMap);

        limelight.pipelineSwitch(PIPELINE);

        turret.setArmed(false);
    }

    // -------- START --------

    @Override
    public void start() {

        limelight.start();
        turret.resetController();
    }

    // -------- MAIN LOOP --------

    @Override
    public void loop() {

        updateDrivetrain();

        updateColorSensor();

        updateFlywheelAndIntake();

        updateTurretControls();

        updateTurretTracking();

        telemetry.update();
    }

    // ==========================================
    // DRIVETRAIN - GAMEPAD 1
    // ==========================================

    private void updateDrivetrain() {

        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double r = -gamepad1.right_stick_x;

        // Calculate mecanum motor powers
        double p1 = y + x + r;
        double p2 = y - x - r;
        double p3 = y - x + r;
        double p4 = y + x - r;

        // Normalize motor powers
        double maxval = max(
                abs(p1),
                max(abs(p2), max(abs(p3), abs(p4)))
        );

        if (maxval > 1.0) {

            p1 /= maxval;
            p2 /= maxval;
            p3 /= maxval;
            p4 /= maxval;
        }

        leftFront.setPower(p1);
        rightFront.setPower(p2);
        leftBack.setPower(p3);
        rightBack.setPower(p4);
    }

    // ==========================================
    // FLYWHEEL AND INTAKE - GAMEPAD 1
    // ==========================================

    private void applyFlywheelPIDF() {
        // Reapply only when dashboard tuning values change.
        if (FLYWHEEL_P != appliedP || FLYWHEEL_I != appliedI
                || FLYWHEEL_D != appliedD || FLYWHEEL_F != appliedF) {
            flywheel.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
            appliedP = FLYWHEEL_P;
            appliedI = FLYWHEEL_I;
            appliedD = FLYWHEEL_D;
            appliedF = FLYWHEEL_F;
        }
    }

    private boolean intakeOn = false;
    private boolean previousX = false;

    private boolean flywheelOn = false;
    private boolean previousRightBumper = false;
    private void updateColorSensor() {
        int red = colorSensor.red();
        int green = colorSensor.green();
        int blue = colorSensor.blue();
        int brightness = red + green + blue;

        gamePiece = "None";
        if (brightness > MIN_BRIGHTNESS) {
            if (red > blue * YELLOW_RATIO && green > blue * YELLOW_RATIO) {
                gamePiece = "Pollen";
                servo.setPosition(POLLEN_SERVO);
            } else if (blue > red * BLUE_RATIO && blue > green * BLUE_RATIO) {
                gamePiece = "Nectar";
                servo.setPosition(NECTAR_SERVO);
            }
        }

        telemetry.addData("Red", red);
        telemetry.addData("Green", green);
        telemetry.addData("Blue", blue);
        telemetry.addData("Brightness", brightness);
        telemetry.addData("Detected Game Piece", gamePiece);
    }

    private void updateFlywheelAndIntake() {
        applyFlywheelPIDF();

        //flywheel toggle
        if (gamepad2.right_bumper && !previousRightBumper) {
            flywheelOn = !flywheelOn;
        }

        previousRightBumper = gamepad2.right_bumper;

        if (flywheelOn) {
            flywheel.setVelocity(TARGET_VELOCITY);
        } else {
            flywheel.setVelocity(0);
        }

        //intake toggle
        if (gamepad2.x && !previousX) {
            intakeOn = !intakeOn;
        }

        previousX = gamepad2.x;

        if (intakeOn) {
            intake.setPower(0.9);
        } else {
            intake.setPower(0);
        }

        if(gamepad2.b) {
            intake.setPower(-0.9);
        }

        // Start automatic shooting on a single button press.
        if (gamepad2.dpad_up && !previousDpadUp) {
            shooting = true;
            lastDetectionTime = getRuntime();
        }
        previousDpadUp = gamepad2.dpad_up;

        if (shooting) {
            if (gamePiece.equals("Pollen")) {
                servo1.setPosition(POLLEN_SERVO1);
                lastDetectionTime = getRuntime();
            } else if (gamePiece.equals("Nectar")) {
                servo1.setPosition(NECTAR_SERVO1);
                lastDetectionTime = getRuntime();
            } else if (getRuntime() - lastDetectionTime >= SHOOT_TIMEOUT) {
                shooting = false;
                servo1.setPosition(BLOCKING_POSITION);
            }
        } else {
            servo1.setPosition(BLOCKING_POSITION);
        }

        telemetry.addData("Automatic Shooting", shooting);

        telemetry.addData("Flywheel PIDF", "P=%.3f I=%.3f D=%.3f F=%.3f",
                FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);

        // Flywheel and intake telemetry
        telemetry.addLine("------ FLYWHEEL & INTAKE ------");

        telemetry.addData(
                "Target Velocity",
                flywheelOn ? TARGET_VELOCITY : 0);

        telemetry.addData(
                "Actual Velocity",
                flywheel.getVelocity());

        telemetry.addData(
                "Flywheel Encoder Ticks",
                flywheel.getCurrentPosition());

        telemetry.addData(
                "Intake Power",
                intake.getPower());

        telemetry.addData(
                "Servo Position",
                servo.getPosition());

        telemetry.addData(
                "Servo 1 Position",
                servo1.getPosition());
    }

    // ==========================================
    // TURRET CONTROLS - GAMEPAD 2
    // ==========================================

    private void updateTurretControls() {

        turret.setArmed(true);

        /*
        boolean left = gamepad2.dpad_left;
        boolean right = gamepad2.dpad_right;
        boolean up = gamepad2.dpad_up;
        boolean down = gamepad2.dpad_down;

        double step = stepSizes[stepIndex];

        // D-pad left/right: Adjust kP
        if (left && !lastLeft) {

            turret.setkP(turret.getkP() - step);
        }

        if (right && !lastRight) {

            turret.setkP(turret.getkP() + step);
        }

        // D-pad up/down: Adjust kD
        if (up && !lastUp) {

            turret.setkD(turret.getkD() + step);
        }

        if (down && !lastDown) {

            turret.setkD(turret.getkD() - step);
        }


        lastLeft = left;
        lastRight = right;
        lastUp = up;
        lastDown = down;

         */
    }

    // ==========================================
    // CONTINUOUS TURRET TRACKING
    // ==========================================

    private void updateTurretTracking() {

        LLResult result = limelight.getLatestResult();

        boolean fresh = result != null
                && result.isValid()
                && result.getStaleness() >= 0
                && result.getStaleness()
                <= MAX_STALENESS_MS;

        double[] sumX = new double[2];
        double[] sumY = new double[2];
        double[] sumZ = new double[2];
        int[] visibleTags = new int[2];
        boolean[][] found = new boolean[2][4];

        if (fresh) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int detectedID = tag.getFiducialId();
                for (int h = 0; h < hiveTags.length; h++) {
                    for (int i = 0; i < 4; i++) {
                        if (detectedID != hiveTags[h][i] || found[h][i]) {
                            continue;
                        }
                        Pose3D pose = tag.getTargetPoseCameraSpace();
                        if (pose == null || pose.getPosition() == null) {
                            continue;
                        }
                        double x = pose.getPosition().toUnit(DistanceUnit.METER).x;
                        double y = pose.getPosition().toUnit(DistanceUnit.METER).y;
                        double z = pose.getPosition().toUnit(DistanceUnit.METER).z;
                        if (!Double.isFinite(x) || !Double.isFinite(y)
                                || !Double.isFinite(z) || z <= 0) {
                            continue;
                        }
                        sumX[h] += x;
                        sumY[h] += y;
                        sumZ[h] += z;
                        found[h][i] = true;
                        visibleTags[h]++;
                    }
                }
            }
        }

        // Choose the closest hive with at least 3 valid tags using its estimated 3D center.
        int closestHive = -1;
        double closestDistance = Double.POSITIVE_INFINITY;
        double centerX = 0, centerY = 0, centerZ = 0;
        Double targetError = null;

        for (int h = 0; h < hiveTags.length; h++) {
            if (visibleTags[h] < 3) continue;
            double x = sumX[h] / visibleTags[h];
            double y = sumY[h] / visibleTags[h];
            double z = sumZ[h] / visibleTags[h];
            double distance = Math.sqrt(x * x + y * y + z * z);
            if (distance < closestDistance) {
                closestDistance = distance;
                closestHive = h;
                centerX = x;
                centerY = y;
                centerZ = z;
            }
        }

        if (closestHive != -1) {
            targetError = -Math.toDegrees(Math.atan2(centerX, centerZ));
        }

        // Reset PD history when switching targets or losing a target.
        if (closestHive != previousTarget) {
            turret.resetController();
            previousTarget = closestHive;
        }

        // -------- CONTINUOUS PD CONTROL --------

        turret.update(targetError);

        // -------- TURRET TELEMETRY --------

        telemetry.addLine("------ TURRET TRACKING ------");

        telemetry.addData(
                "Tracking",
                turret.isArmed() ? "ENABLED" : "DISABLED");

        telemetry.addData("Hive Side",
                closestHive == -1 ? "None" : hiveNames[closestHive]);
        for (int h = 0; h < hiveTags.length; h++) {
            telemetry.addData(hiveNames[h] + " Tags", "%d/4", visibleTags[h]);
        }
        if (closestHive != -1) {
            telemetry.addData("Target Distance (m)", "%.3f", closestDistance);
        }

        telemetry.addData(
                "Fresh Frame",
                fresh);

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

        // -------- ENCODER TELEMETRY --------

        telemetry.addLine("------ TURRET ENCODER ------");

        telemetry.addData(
                "Turret Encoder Ticks",
                turret.getEncoderTicks());

        telemetry.addData(
                "Turret Angle",
                "%.2f", turret.getTurretAngle());

        telemetry.addData(
                "Within Limits",
                turret.isWithinLimits());

        telemetry.addData(
                "Servo Power",
                "%.3f", turret.getCommandedPower());

        // -------- PD TUNING TELEMETRY --------

        telemetry.addLine("------ PD TUNING ------");

        telemetry.addData(
                "kP", "%.5f", turret.getkP());

        telemetry.addData(
                "kD", "%.5f", turret.getkD());

        telemetry.addData(
                "Step Size", "%.5f", stepSizes[stepIndex]);
    }

    // ==========================================
    // STOP ALL ACTIVE MECHANISMS
    // ==========================================

    @Override
    public void stop() {

        // Stop drivetrain
        leftFront.setPower(0);
        rightFront.setPower(0);
        leftBack.setPower(0);
        rightBack.setPower(0);

        // Stop flywheel and intake
        flywheel.setVelocity(0);
        flywheel.setPower(0);
        intake.setPower(0);
        servo1.setPosition(BLOCKING_POSITION);

        // Disable turret tracking and stop motion
        turret.setArmed(false);
        turret.update(null);

        // Stop Limelight
        limelight.stop();
    }
}

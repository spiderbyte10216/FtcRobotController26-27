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

    // -------- DRIVETRAIN SENSITIVITY --------

    public static double DRIVE_SENSITIVITY = 0.8;
    public static double TURN_SENSITIVITY = 0.8;
    public static double TURBO_SENSITIVITY = 1.0;

    // HI YASHICA THIS IS ZARIA HIHIHIHIHIHIHIHIHI

    private boolean turboOn = false;
    private boolean previousTurboButton = false;

    // -------- FLYWHEEL AND INTAKE HARDWARE --------

    private DcMotorEx flywheel;
    private DcMotorEx intake;

    private Servo servo;
    private Servo servo1;

    private Servo blocking;

    private ColorSensor colorSensor;

    public static double YELLOW_RATIO = 1.4;
    public static double BLUE_RATIO = 1.3;
    public static double RED_RATIO = 1.0;
    public static int MIN_BRIGHTNESS = 100;
    public static double POLLEN_SERVO = 0;
    public static double POLLEN_SERVO1 = 0.035; //originally 0.03
    public static double NECTAR_SERVO = 0;
    public static double NECTAR_SERVO1 = 0.5;
    public static double BLOCKING_POSITION = 0.0;

    public static double BLOCKING1 = 0.2;
    public static double BLOCKING1_OPEN = 0.6;
    public static double SHOOT_TIMEOUT = 0.5;

    public static double SERVO_DELAY = 0.5;

    private double servoChangeTime = 0;
    private String servoGamePiece = "None";

    private boolean shooting = false;
    private boolean previousDpadUp = false;

    private boolean manualBlockerOpen = false;
    private boolean previousDpadDown = false;

    //hi yashica this is zaria AND alexa

    private String gamePiece = "None";
    private double lastDetectionTime = 0;

    // Target speed in encoder ticks per second
    public static volatile double TARGET_VELOCITY = 1250.0;
    public static double VELOCITY_STEP = 15.0;
    public static double SERVO_STEP = 0.05;
    public static double MANUAL_SERVO = 1.0;
    public static double VELOCITY_TOLERANCE = 10.0;
    private boolean previousTuneUp, previousTuneDown;
    private boolean previousTuneLeft, previousTuneRight;
    private double lastManualServo = Double.NaN;

    // -------- DISTANCE-BASED FLYWHEEL VELOCITY --------
    // {distance cm, pollen ticks/sec, nectar ticks/sec, pollen hood, nectar hood}
    // Calibrated shooting velocities.
    public static double[][] DIST_VELOCITY_TABLE = {
            {150.0, 1220, Double.NaN, 0.50, Double.NaN},
            {160.0, 1210, 1290, 0.55, 1.00},
            {170.0, 1225, 1340, 0.55, 1.00}
    };
    public static double HOOD_CHANGE_THRESHOLD = 0.005;
    private double targetHood = Double.NaN;
    private double lastAppliedHood = Double.NaN;

    private double hiveDistance = Double.NaN;
    private boolean hasValidHive = false;
    private String lastGamePiece = "Pollen";
    private double targetFlywheel = 1250.0;

    // Flywheel velocity PIDF - editable live in FTC Dashboard
    public static double FLYWHEEL_P = 20.0;
    public static double FLYWHEEL_I = 0.5;
    public static double FLYWHEEL_D = 2.5;
    public static double FLYWHEEL_F = 14;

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

        servo.setPosition(1);

        telemetry.addLine("All mechanisms initialized");
        telemetry.addLine("Turret tracking disabled");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        blocking.setPosition(BLOCKING1);
        servo1.setPosition(POLLEN_SERVO1);


        telemetry.addData("BLOCKING1 Target", BLOCKING1);
        telemetry.addData("Blocking Servo", blocking.getPosition());

        telemetry.addData("Servo 1 Target", POLLEN_SERVO1);
        telemetry.addData("Servo 1 Position", servo1.getPosition());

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

        blocking = hardwareMap.get(
                Servo.class, "blocking");

        colorSensor = hardwareMap.get(ColorSensor.class, "color");
        colorSensor.enableLed(true);
        servo1.setPosition(POLLEN_SERVO1);
        blocking.setPosition(BLOCKING1);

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

        updateTurretControls();

        updateTurretTracking();

        updateFlywheelAndIntake();

        telemetry.update();
    }

    // ==========================================
    // DRIVETRAIN - GAMEPAD 1
    // ==========================================

    private void updateDrivetrain() {

        // Turbo toggle - Gamepad 1 right bumper
        if (gamepad1.right_bumper && !previousTurboButton) {
            turboOn = !turboOn;
        }

        previousTurboButton = gamepad1.right_bumper;

        // Select sensitivity based on driving mode
        double driveScale = turboOn ? TURBO_SENSITIVITY : DRIVE_SENSITIVITY;
        double turnScale = turboOn ? TURBO_SENSITIVITY : TURN_SENSITIVITY;

        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double r = -gamepad1.right_stick_x;

        // Calculate mecanum motor powers
        double p1 = y * driveScale + x * driveScale + r * turnScale;
        double p2 = y * driveScale - x * driveScale - r * turnScale;
        double p3 = y * driveScale - x * driveScale + r * turnScale;
        double p4 = y * driveScale + x * driveScale - r * turnScale;

        // Normalize motor powers
        double maxval = max(
                abs(p1),
                max(abs(p2), max(abs(p3), abs(p4)))
        );

        double powerLimit = Math.max(driveScale, turnScale);

        if (maxval > powerLimit) {
            p1 = p1 / maxval * powerLimit;
            p2 = p2 / maxval * powerLimit;
            p3 = p3 / maxval * powerLimit;
            p4 = p4 / maxval * powerLimit;
        }

        leftFront.setPower(p1);
        rightFront.setPower(p2);
        leftBack.setPower(p3);
        rightBack.setPower(p4);

        // Drivetrain telemetry
        telemetry.addLine("------ DRIVETRAIN ------");
        telemetry.addData("Drive Mode", turboOn ? "TURBO" : "PRECISION");
        telemetry.addData("Drive Sensitivity", driveScale);
        telemetry.addData("Turn Sensitivity", turnScale);
    }

    // ==========================================
    // FLYWHEEL AND INTAKE - GAMEPAD 1
    // ==========================================

    private double lookupInterpolate(double dist, int column) {
        double sum = 0;
        int count = 0;
        double[] lower = null, upper = null;
        for (double[] row : DIST_VELOCITY_TABLE) {
            if (!Double.isFinite(row[column])) continue;
            sum += row[column];
            count++;
            if (Double.isFinite(dist)) {
                if (row[0] <= dist) lower = row;
                if (row[0] >= dist && upper == null) upper = row;
            }
        }
        if (count == 0) return column <= 2 ? TARGET_VELOCITY : MANUAL_SERVO;
        if (!Double.isFinite(dist)) return sum / count;
        if (lower == null) return upper[column];
        if (upper == null) return lower[column];
        if (lower[0] == upper[0]) return lower[column];
        double t = (dist - lower[0]) / (upper[0] - lower[0]);
        return lower[column] + t * (upper[column] - lower[column]);
    }

    private void updateAutomaticShootingTargets() {
        boolean isNectar = "Nectar".equals(lastGamePiece);
        double distance = hasValidHive ? hiveDistance : Double.NaN;
        targetFlywheel = lookupInterpolate(distance, isNectar ? 2 : 1) - 50;
        targetHood = lookupInterpolate(distance, isNectar ? 4 : 3);
        targetHood = Math.max(0, Math.min(1, targetHood));
        if (!Double.isFinite(lastAppliedHood)
                || Math.abs(targetHood - lastAppliedHood) >= HOOD_CHANGE_THRESHOLD) {
            //blocking.setPosition(BLOCKING1);
            servo.setPosition(targetHood);
            servoChangeTime = getRuntime();
            lastAppliedHood = targetHood;
        }
    }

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

            // Red nectar
            if (red > blue * RED_RATIO && red > green * RED_RATIO) {
                gamePiece = "Nectar";
                lastGamePiece = "Nectar";
                servo1.setPosition(NECTAR_SERVO1);
                // servo.setPosition(NECTAR_SERVO); // Disabled for manual tuning.

                // Blue nectar
            } else if (blue > red * BLUE_RATIO && blue > green * BLUE_RATIO) {
                gamePiece = "Nectar";
                lastGamePiece = "Nectar";
                servo1.setPosition(NECTAR_SERVO1);
                // servo.setPosition(NECTAR_SERVO); // Disabled for manual tuning.

                // Yellow pollen
            } else if (red > blue * YELLOW_RATIO && green > blue * YELLOW_RATIO) {
                gamePiece = "Pollen";
                lastGamePiece = "Pollen";
                servo1.setPosition(POLLEN_SERVO1);
                // servo.setPosition(POLLEN_SERVO); // Disabled for manual tuning.
            } else if (gamepad2.y) {
                gamePiece = "Pollen";
                lastGamePiece = "Pollen";
                servo1.setPosition(POLLEN_SERVO1);
            }
        }

        telemetry.addData("Red", red);
        telemetry.addData("Green", green);
        telemetry.addData("Blue", blue);
        telemetry.addData("Brightness", brightness);
        telemetry.addData("Red/Green Ratio", (double) red / Math.max(green, 1));
        telemetry.addData("Detected Game Piece", gamePiece);
    }

    private void updateManualTuning() {
        if (gamepad1.dpad_up && !previousTuneUp) TARGET_VELOCITY += VELOCITY_STEP;
        if (gamepad1.dpad_down && !previousTuneDown) TARGET_VELOCITY -= VELOCITY_STEP;
        if (gamepad1.dpad_left && !previousTuneLeft) MANUAL_SERVO -= SERVO_STEP;
        if (gamepad1.dpad_right && !previousTuneRight) MANUAL_SERVO += SERVO_STEP;

        TARGET_VELOCITY = Math.max(0, TARGET_VELOCITY);
        MANUAL_SERVO = Math.max(0, Math.min(1, MANUAL_SERVO));
        if (MANUAL_SERVO != lastManualServo) {
            blocking.setPosition(BLOCKING1);
            servoChangeTime = getRuntime();
            servo.setPosition(MANUAL_SERVO);
            lastManualServo = MANUAL_SERVO;
        }
        previousTuneUp = gamepad1.dpad_up;
        previousTuneDown = gamepad1.dpad_down;
        previousTuneLeft = gamepad1.dpad_left;
        previousTuneRight = gamepad1.dpad_right;
    }

    private void updateFlywheelAndIntake() {
        applyFlywheelPIDF();

        //flywheel toggle
        if (gamepad2.right_bumper && !previousRightBumper) {
            flywheelOn = !flywheelOn;
        }

        previousRightBumper = gamepad2.right_bumper;

        // Automatically adjust velocity and hood position.
        updateAutomaticShootingTargets();

        if (flywheelOn) {
            flywheel.setVelocity(targetFlywheel);
        } else {
            flywheel.setVelocity(0);
        }

        //intake toggle
        if (gamepad2.x && !previousX) {
            intakeOn = !intakeOn;
        }

        previousX = gamepad2.x;

        if (intakeOn) {
            intake.setPower(0.8);
        } else {
            intake.setPower(0);
        }

        if(gamepad2.b) {
            intake.setPower(-0.8);
        }

        // Start automatic shooting on a single button press.
        if (gamepad2.dpad_up && !previousDpadUp) {
            manualBlockerOpen = false;
            shooting = true;
            lastDetectionTime = getRuntime();
        }

        previousDpadUp = gamepad2.dpad_up;

        // Continue shooting while game pieces are detected.
        if (shooting) {
            if (gamePiece.equals("Pollen") || gamePiece.equals("Nectar")) {
                lastDetectionTime = getRuntime();
            } else if (getRuntime() - lastDetectionTime >= SHOOT_TIMEOUT) {
                shooting = false;
            }
        }

        // Manual blocker toggle - Gamepad 2 D-pad down
        if (gamepad2.dpad_down && !previousDpadDown) {
            manualBlockerOpen = !manualBlockerOpen;
            shooting = false;
        }

        previousDpadDown = gamepad2.dpad_down;

        boolean velocityReady = flywheelOn && targetFlywheel > 0
                && Math.abs(flywheel.getVelocity() - targetFlywheel) <= VELOCITY_TOLERANCE;
        boolean hoodReady = getRuntime() - servoChangeTime >= SERVO_DELAY;
        if (manualBlockerOpen) {
            // Manual override
            blocking.setPosition(BLOCKING1_OPEN);

        } else if (shooting && velocityReady && hoodReady
                && intakeOn && !gamepad2.b) {

            // Automatic shooting
            blocking.setPosition(BLOCKING1_OPEN);

        } else {
            blocking.setPosition(BLOCKING1);
        }
        telemetry.addData("Velocity Ready", velocityReady);
        telemetry.addData("Hood Ready", hoodReady);

        telemetry.addData("Manual Blocker",
                manualBlockerOpen ? "OPEN" : "OFF");
        telemetry.addData("Automatic Shooting", shooting);

        telemetry.addData("Flywheel PIDF", "P=%.3f I=%.3f D=%.3f F=%.3f",
                FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F);

        // Flywheel and intake telemetry
        telemetry.addLine("------ FLYWHEEL & INTAKE ------");

        telemetry.addData("Velocity Mode", hasValidHive ? "LOOKUP TABLE" : "AVERAGE");
        telemetry.addData("Target Hood", "%.3f", targetHood);
        telemetry.addData("Applied Hood", "%.3f", lastAppliedHood);
        telemetry.addData("Valid Hive", hasValidHive);
        telemetry.addData("Hive Distance (cm)", "%.2f", hiveDistance);
        telemetry.addData("Last Game Piece", lastGamePiece);
        telemetry.addData(
                "Target Velocity",
                flywheelOn ? targetFlywheel : 0);
        telemetry.addData("Velocity Error",
                flywheelOn ? targetFlywheel - flywheel.getVelocity() : 0);

        telemetry.addData(
                "Actual Velocity",
                flywheel.getVelocity());

        telemetry.addData(
                "Flywheel Encoder Ticks",
                flywheel.getCurrentPosition());


        telemetry.addData(
                "Intake Power",
                intake.getPower());

        telemetry.addData("Blocking Target", BLOCKING1);
        telemetry.addData("Blocking Open Target", BLOCKING1_OPEN);
        telemetry.addData("Blocking Commanded Position", blocking.getPosition());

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
            if (visibleTags[closestHive] >= 2) {
                targetError = -Math.toDegrees(Math.atan2(centerX, centerZ));
            }

            // Camera-space horizontal range, assuming a level camera.
            hiveDistance = Math.hypot(centerX, centerZ) * 100.0;
            hasValidHive = true;
        } else {
            hiveDistance = Double.NaN;
            hasValidHive = false;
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
        blocking.setPosition(BLOCKING1);

        // Disable turret tracking and stop motion
        turret.setArmed(false);
        turret.update(null);

        // Stop Limelight
        limelight.stop();
    }
}

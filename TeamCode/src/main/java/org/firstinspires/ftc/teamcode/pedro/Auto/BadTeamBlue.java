package org.firstinspires.ftc.teamcode.pedro.Auto;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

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

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@Autonomous(name = "BadTeamBlue", group = "Autonomous")
public class BadTeamBlue extends LinearOpMode {
    private DcMotorEx flywheel;
    private DcMotorEx intake;

    private Servo servo;
    private Servo servo1;

    private Servo blocking;


    public static double POLLEN_SERVO = 0.5333333333;
    public static double POLLEN_SERVO1 = 0.035;

    public static double BLOCKING1 = 0.2;
    public static double BLOCKING1_OPEN = 0.6;

    

    //hi yashica this is zaria AND alexa


    // Target speed in encoder ticks per second
    public static volatile double TARGET_VELOCITY = 1168.3333333333;

    // Fixed pollen shooting settings; no distance lookup.

    private double hiveDistance = Double.NaN;
    private boolean hasValidHive = false;
    private double targetFlywheel = TARGET_VELOCITY;

    // Flywheel velocity PIDF - editable live in FTC Dashboard
    public static double FLYWHEEL_P = 20.0;
    public static double FLYWHEEL_I = 0.5;
    public static double FLYWHEEL_D = 2.5;
    public static double FLYWHEEL_F = 14.0;

    private double appliedP = Double.NaN;
    private double appliedI = Double.NaN;
    private double appliedD = Double.NaN;
    private double appliedF = Double.NaN;

    // -------- TURRET HARDWARE --------

    private Limelight3A limelight;
    private TurretMechanism turret;

    public static int PIPELINE = 3;
    private static final double MAX_STALENESS_MS = 150;

    // -------- HIVE SIDES --------

    private final String[] hiveNames = {"Blue Audience", "Blue Scoring"};
    private final int[][] hiveTags = {
            {38, 39, 40, 41},
            {42, 43, 44, 45}
    };

    private int previousTarget = -1;


    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(58.7919, 7.9658, 90);
    private final Pose point1 = poseFactory.of(12.8834, 93.21, 90);
    private final Pose point1Control1 = poseFactory.of(33.2876, 20.5858, 0);

    public static double SPIN_UP_TIME = 3.0;
    public static double MAX_SHOOT_TIME = 20.0;
    public static double INTAKE_POWER = 0.8;
    public static double PATH_TIMEOUT = 10.0;
    public static double AUTO_LIMIT = 29.0;
    // -1 chooses closest visible blue hive.
    public static int FIRST_HIVE = -1;
    private int requiredHive = -1;
    private int firstHive = -1;
    private Double aimError;
    private boolean pathFailed;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        initFlywheelAndIntake();
        initTurret();
        limelight.start();
        try {
            waitForStart();
            if (!opModeIsActive()) return;
            resetRuntime();

            requiredHive = FIRST_HIVE;

            // Shoot preload from the starting position.
            shootBatch(true);
            if (!active()) return;

            // Keep intake off while driving to park.
            intake.setPower(0);
            if (!drive(path1())) return;

            telemetry.addLine("Auto complete");
            telemetry.update();
        } finally {
            Scheduler.reset();
            flywheel.setVelocity(0);
            flywheel.setPower(0);
            intake.setPower(0);
            closeGate();
            turret.setArmed(false);
            turret.update(null);
            limelight.stop();
            for (String name : new String[]{"lf", "rf", "lr", "rr"})
                hardwareMap.get(DcMotor.class, name).setPower(0);
        }
    }

    private boolean active() { return opModeIsActive() && getRuntime() < AUTO_LIMIT; }

    private void closeGate() {
        servo1.setPosition(POLLEN_SERVO1);
        blocking.setPosition(BLOCKING1);
    }

    private void tick(boolean aiming) {
        follower.update();
        Scheduler.execute();
        if (aiming) {
            updateTurretTracking();
            applyFlywheelPIDF();
            targetFlywheel = TARGET_VELOCITY;
            flywheel.setVelocity(targetFlywheel);
        }
        telemetry.addData("Pose", "%.2f, %.2f", follower.pose().x(), follower.pose().y());
        telemetry.addData("Flywheel target", targetFlywheel);
        telemetry.addData("Flywheel actual", flywheel.getVelocity());
        telemetry.update();
        idle();
    }

    private boolean drive(Path path) {
        schedule(follow(follower, path));
        double begin = getRuntime();
        do {
            tick(false);
            if (!active() || getRuntime() - begin > PATH_TIMEOUT) return false;
        } while (follower.isBusy());
        return active();
    }

    private void shootBatch(boolean first) {
        closeGate();
        servo.setPosition(POLLEN_SERVO);
        turret.resetController();
        turret.setArmed(true);
        previousTarget = -1;
        double begin = getRuntime();
        intake.setPower(INTAKE_POWER);

        try {
            // Spin up and track the hive for a fixed duration.
            while (active() && getRuntime() - begin < SPIN_UP_TIME) {
                tick(true);
            }
            if (!active()) return;

            if (first && previousTarget >= 0) {
                firstHive = previousTarget;
            }
            if (previousTarget >= 0) {
                requiredHive = previousTarget;
            }

            // Feed and shoot without waiting for velocity or alignment.
            servo1.setPosition(POLLEN_SERVO1);
            blocking.setPosition(BLOCKING1_OPEN);
            double shotStart = getRuntime();

            while (active() && getRuntime() - shotStart < MAX_SHOOT_TIME) {
                tick(true);
            }
        } finally {
            intake.setPower(0);
            closeGate();
            flywheel.setVelocity(0);
            turret.setArmed(false);
            turret.update(null);
        }
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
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

        servo.setPosition(POLLEN_SERVO);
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
            if (visibleTags[h] < 3 || (requiredHive >= 0 && h != requiredHive)) continue;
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

        aimError = targetError;
        telemetry.addData("Hive", closestHive == -1 ? "None" : hiveNames[closestHive]);
        telemetry.addData("Aim error", aimError);
    }
}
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
@Autonomous(name = "BadTeam", group = "Autonomous")
public class BadTeam extends LinearOpMode {
    private DcMotorEx flywheel;
    private DcMotorEx intake;

    private Servo servo;
    private Servo servo1;

    private Servo blocking;


    public static double POLLEN_SERVO = 0.45;
    public static double POLLEN_SERVO1 = 0.1;
    public static double BLOCKING_POSITION = 0.0;

    public static double BLOCKING1 = 0.2;
    public static double BLOCKING1_OPEN = 0.4;

    

    //hi yashica this is zaria AND alexa


    // Target speed in encoder ticks per second
    public static volatile double TARGET_VELOCITY = 1250.0;

    // -------- DISTANCE-BASED FLYWHEEL VELOCITY --------
    // {distance in cm, pollen ticks/sec, nectar ticks/sec}
    // Calibrated shooting velocities.
    public static double[][] DIST_VELOCITY_TABLE = {
            {150.0,  1225, 1525},
            {160.0,  1225, 1475},
            {175.0, 1225, 1500},
            {186.0, 1250, 1450},
            {195.0, 1250, 1575},
    };

    private double hiveDistance = Double.NaN;
    private boolean hasValidHive = false;
    private double targetFlywheel = 1250.0;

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
    private final Pose start = poseFactory.of(56.0305, 7.9695, 90);
    private final Pose park = poseFactory.of(9.79, 19.69, 270);
    private final Pose point2 = poseFactory.of(9.79, 12.62, 270);
    private final Pose point3 = poseFactory.of(59.2924, 112.8524, 270);
    private final Pose point3Control1 = poseFactory.of(70.457, 0, 0);
    private final Pose point4 = poseFactory.of(14.458, 96.7201, 270);

    public static double AIM_TOLERANCE = 2.0;
    public static double VELOCITY_TOLERANCE = 20;
    public static double READY_TIME = 0.05;
    public static double AIM_TIMEOUT = 4.0;
    public static double MAX_SHOOT_TIME = 5.0;
    public static double INTAKE_POWER = 0.9;
    public static double COLLECT_SETTLE = 2.0;
    public static double PATH_TIMEOUT = 10.0;
    public static double AUTO_LIMIT = 29.0;
    // -1 chooses closest visible blue hive for first shot.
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
            shootBatch(true);
            if (!active()) return;
            intake.setPower(INTAKE_POWER);
            if (!drive(park())) return;
            if (!drive(path2())) return;
            double until = getRuntime() + COLLECT_SETTLE;
            while (active() && getRuntime() < until) tick(false);
            intake.setPower(0);
            if (!drive(path3())) return;
            requiredHive = firstHive < 0 ? -1 : 1 - firstHive;
            shootBatch(false);
            if (active()) drive(path4());
            while (active()) { telemetry.addLine("Auto complete"); telemetry.update(); idle(); }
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
        servo1.setPosition(BLOCKING_POSITION);
        blocking.setPosition(BLOCKING1);
    }

    private void tick(boolean aiming) {
        follower.update();
        Scheduler.execute();
        if (aiming) {
            updateTurretTracking();
            applyFlywheelPIDF();
            targetFlywheel = velocityInterpolate(hiveDistance);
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

    private boolean ready() {
        return hasValidHive && aimError != null && Math.abs(aimError) <= AIM_TOLERANCE
                && turret.isWithinLimits()
                && Math.abs(flywheel.getVelocity() - targetFlywheel) <= VELOCITY_TOLERANCE;
    }

    private void shootBatch(boolean first) {
        closeGate();

        turret.resetController();
        turret.setArmed(true);
        previousTarget = -1;

        double begin = getRuntime();
        double stableSince = -1;
        boolean aligned = false;

        try {
            // Wait for turret alignment and flywheel velocity.
            while (active() && getRuntime() - begin < AIM_TIMEOUT) {
                tick(true);

                if (ready()) {
                    if (stableSince < 0) {
                        stableSince = getRuntime();
                    }

                    if (getRuntime() - stableSince >= READY_TIME) {
                        aligned = true;
                        break;
                    }
                } else {
                    stableSince = -1;
                }
            }

            if (first && previousTarget >= 0) {
                firstHive = previousTarget;
            }

            if (!aligned || !active()) return;

            requiredHive = previousTarget;

            servo.setPosition(POLLEN_SERVO);

            // Turn on intake.
            intake.setPower(INTAKE_POWER);

            // Open both blockers ONCE.
            servo1.setPosition(POLLEN_SERVO1);
            blocking.setPosition(BLOCKING1_OPEN);

            double shotStart = getRuntime();

            // Keep shooting until the timer runs out.
            while (active() && getRuntime() - shotStart < MAX_SHOOT_TIME) {
                tick(true);
            }

        } finally {
            // Stop shooting and close both blockers.
            intake.setPower(0);
            closeGate();
            flywheel.setVelocity(0);
            turret.setArmed(false);
            turret.update(null);
        }
    }

    public Path park() { return Paths.line(start, park).linear(start, park); }
    public Path path2() { return Paths.line(park, point2).linear(park, point2); }
    public Path path3() { return Paths.curve(point2, point3Control1, point3).linear(point2, point3); }
    public Path path4() { return Paths.line(point3, point4).linear(point3, point4); }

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
        servo1.setPosition(BLOCKING_POSITION);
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

    private double velocityInterpolate(double dist) {
        final int column = 1; // Pollen calibration only.

        double[][] table = DIST_VELOCITY_TABLE;
        if (!Double.isFinite(dist) || table == null || table.length == 0) {
            return TARGET_VELOCITY;
        }

        // Reject malformed or unsorted calibration data.
        for (int i = 0; i < table.length; i++) {
            if (table[i] == null || table[i].length < 3
                    || !Double.isFinite(table[i][0])
                    || !Double.isFinite(table[i][column])
                    || table[i][column] < 0
                    || (i > 0 && table[i][0] <= table[i - 1][0])) {
                return TARGET_VELOCITY;
            }
        }

        if (dist <= table[0][0]) {
            return table[0][column];
        }

        if (dist >= table[table.length - 1][0]) {
            return table[table.length - 1][column];
        }

        for (int i = 0; i < table.length - 1; i++) {
            double d0 = table[i][0];
            double d1 = table[i + 1][0];

            if (dist >= d0 && dist <= d1) {
                double v0 = table[i][column];
                double v1 = table[i + 1][column];
                double t = (dist - d0) / (d1 - d0);
                return v0 + t * (v1 - v0);
            }
        }

        return TARGET_VELOCITY;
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
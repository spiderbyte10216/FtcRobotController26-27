
package org.firstinspires.ftc.teamcode.Turret;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class TurretMechanism {

    private CRServo servo1, servo2;
    private DcMotorEx encoder;

    // -------- PD CONTROLLER --------

    private double kP = 0.03;
    private double kD = 0.0;

    private static final double MAX_POWER = 0.5;
    private static final double TOLERANCE = 1.0;

    private double lastError = 0;
    private boolean hadTarget = false;

    private final ElapsedTime timer = new ElapsedTime();

    // -------- ENCODER CONFIG --------

    // Placeholder: verify actual encoder counts/rev
    private static final double ENCODER_CPR = 8192.0;

    private static final double DRIVE_TEETH = 24.0;
    private static final double TURRET_TEETH = 120.0;

    private static final double GEAR_RATIO =
            TURRET_TEETH / DRIVE_TEETH;

    private static final double TICKS_PER_TURRET_REV =
            ENCODER_CPR * GEAR_RATIO;

    // Calibrate both signs before enabling tracking.
    private static final int ENCODER_SIGN = 1;
    private static final int ALIGN_SIGN = 1;

    // 340 degrees of permitted travel
    private static final double MIN_ANGLE = -170.0;
    private static final double MAX_ANGLE = 170.0;

    private int zeroTicks;
    private boolean armed = false;

    private double commandedPower = 0;
    private double error = 0;

    // -------- INITIALIZATION --------

    public void init(HardwareMap hwMap) {

        servo1 = hwMap.get(
                CRServo.class, "turretServo1");

        servo2 = hwMap.get(
                CRServo.class, "turretServo2");

        servo1.setDirection(CRServo.Direction.FORWARD);
        servo2.setDirection(CRServo.Direction.FORWARD);

        encoder = hwMap.get(
                DcMotorEx.class, "turretEncoder");

        encoder.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        encoder.setPower(0);

        // Turret must be manually centered before INIT.
        zeroTicks = encoder.getCurrentPosition();

        stop();
        resetController();
    }

    public void resetController() {
        timer.reset();
        lastError = 0;
        hadTarget = false;
    }

    // -------- ENCODER --------

    public int getEncoderTicks() {
        return encoder.getCurrentPosition() - zeroTicks;
    }

    public double getTurretAngle() {
        return ENCODER_SIGN * getEncoderTicks()
                * 360.0 / TICKS_PER_TURRET_REV;
    }

    public double getWrappedAngle() {
        double angle = getTurretAngle();
        return ((angle % 360) + 360) % 360;
    }

    // -------- SAFETY --------

    public void setArmed(boolean enabled) {
        armed = enabled;
        stop();
        resetController();
    }

    public boolean isArmed() {
        return armed;
    }

    public boolean isWithinLimits() {
        double angle = getTurretAngle();
        return angle >= MIN_ANGLE && angle <= MAX_ANGLE;
    }

    public void stop() {
        commandedPower = 0;
        servo1.setPower(0);
        servo2.setPower(0);
    }

    private void setPower(double power) {

        if (!armed) {
            stop();
            return;
        }

        double angle = getTurretAngle();

        if (!Double.isFinite(angle)
                || !isWithinLimits()) {
            stop();
            armed = false;
            return;
        }

        power = Range.clip(
                power, -MAX_POWER, MAX_POWER);

        // Prevent movement beyond either travel limit.
        if ((angle >= MAX_ANGLE && power > 0)
                || (angle <= MIN_ANGLE && power < 0)) {
            power = 0;
        }

        commandedPower = power;

        servo1.setPower(power);
        servo2.setPower(power);
    }

    // -------- PD CONTROLLER --------

    public void update(Double targetError) {

        double dt = timer.seconds();
        timer.reset();

        if (!armed || targetError == null
                || !Double.isFinite(targetError)) {
            stop();
            hadTarget = false;
            lastError = 0;
            return;
        }

        error = targetError;

        double pTerm = kP * error;
        double dTerm = 0;

        if (hadTarget && dt > 0.001 && dt < 0.25) {
            dTerm = kD * (error - lastError) / dt;
        }

        double output = ALIGN_SIGN * (pTerm + dTerm);

        if (Math.abs(error) <= TOLERANCE) {
            output = 0;
        }

        setPower(output);

        lastError = error;
        hadTarget = true;
    }

    // -------- TUNING --------

    public void setkP(double value) {
        kP = Math.max(0, value);
    }

    public double getkP() {
        return kP;
    }

    public void setkD(double value) {
        kD = Math.max(0, value);
    }

    public double getkD() {
        return kD;
    }

    public double getCommandedPower() {
        return commandedPower;
    }

    public double getError() {
        return error;
    }
}

package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.ThreeWheelIMUConfig;
import com.pedropathing.revhub.localizers.ThreeWheelIMULocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Constants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("lf");
        c.frontRightName.set("rf");
        c.backLeftName.set("lr");
        c.backRightName.set("rr");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static ThreeWheelIMUConfig localizerConfig =
            new ThreeWheelIMUConfig(c -> {

                c.leftEncoderName.set("lf");
                c.rightEncoderName.set("rr");
                c.strafeEncoderName.set("lr");

                c.imuName.set("imu");
                c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )));

                // Measured pod offsets
                c.leftPodY.set(4.25);
                c.rightPodY.set(-4.25);
                c.strafePodX.set(-2.0);

                // Manually calibrated multipliers
                c.forwardTicksToInches.set(0.001976447);
                c.strafeTicksToInches.set(0.002020032);
                c.turnTicksToRadians.set(0.0002325232);

                // Encoder directions
                c.leftEncoderDirection.set(Encoder.REVERSE);
                c.rightEncoderDirection.set(Encoder.REVERSE);
                c.strafeEncoderDirection.set(Encoder.FORWARD);
            });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.23712559456746743);
                Controller secondaryTranslationalForward = Controller.proportional(0.08761157108009852);
                Controller primaryTranslationalLateral = Controller.proportional(0.8943804048126183);
                Controller secondaryTranslationalLateral = Controller.proportional(0.33044966129370484);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.0175817773366767));
                c.brake.set(Controller.proportionalFeedforward(0.014944510736175195));

                c.headingFeedback.set(Controller.proportional(1.4164185105486686));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0952529317129985, -0.006380780298399489));

                c.linearBrakeCoefficients.set(Matrix.diag(0.08937717488738067, 0.05702569598424197));
                c.quadraticBrakeCoefficients.set(Matrix.diag(5.37066295669748E-4, 0.0011690149506325307));

                c.maxAchievableForwardVelocity.set(59.11518222800802);
                c.maxAchievableStrafeVelocity.set(48.04334464197292);
                c.naturalForwardDeceleration.set(31.553985239578264);
                c.naturalStrafeDeceleration.set(60.06364717622409);
            }
    );

    /*

    public static ThreeWheelIMUConfig localizerConfig = new ThreeWheelIMUConfig(c -> {
        c.leftEncoderName.set("lf");
        c.rightEncoderName.set("rr");
        c.strafeEncoderName.set("lr");
        c.imuName.set("imu");
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
        c.leftPodY.set(3.7635736118920846);
        c.rightPodY.set(-4.124420871568874);
        c.strafePodX.set(-2.689981191134128);
        c.forwardTicksToInches.set(0.001988833508892276);
        c.strafeTicksToInches.set(0.001988833508892276);
        c.turnTicksToRadians.set(0.0018003462182278843);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

     */
    /*
    public static ThreeWheelIMUConfig localizerConfig = new ThreeWheelIMUConfig(c -> {
        c.leftEncoderName.set("lf");
        c.rightEncoderName.set("rr");
        c.strafeEncoderName.set("lr");
        c.imuName.set("imu");
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP
        )));
        c.leftPodY.set(3.8596293220334186);
        c.rightPodY.set(-4.307376339949159);
        c.strafePodX.set(3.1634420165910323E-15);
        c.forwardTicksToInches.set(0.0019645792488139874);
        c.strafeTicksToInches.set(0.0029353293992834726);
        c.turnTicksToRadians.set(0.001876844664753327);
        c.leftEncoderDirection.set(Encoder.REVERSE);
        c.rightEncoderDirection.set(Encoder.REVERSE);
        c.strafeEncoderDirection.set(Encoder.REVERSE);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.25078543575982787);
                Controller secondaryTranslationalForward = Controller.proportional(0.09265851740299678);
                Controller primaryTranslationalLateral = Controller.proportional(1.5678830301624362);
                Controller secondaryTranslationalLateral = Controller.proportional(0.57929088503887);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.019216041453038794));
                c.brake.set(Controller.proportionalFeedforward(0.016333635235082973));

                c.headingFeedback.set(Controller.proportional(175.34213593142337));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06962828346680212, 0.0016227521880558574));

                c.linearBrakeCoefficients.set(Matrix.diag(0.052028985374420036, 0.012461317903891237));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0010614351520758293, 3.9284246754233554E-5));

                c.maxAchievableForwardVelocity.set(56.7805799793973);
                c.maxAchievableStrafeVelocity.set(66.47896090686545);
                c.naturalForwardDeceleration.set(39.12432412570554);
                c.naturalStrafeDeceleration.set(78.97057139850989);
            }
    );

*/

    public static Follower create(HardwareMap h) {
        return new Follower(
                new ThreeWheelIMULocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }



}
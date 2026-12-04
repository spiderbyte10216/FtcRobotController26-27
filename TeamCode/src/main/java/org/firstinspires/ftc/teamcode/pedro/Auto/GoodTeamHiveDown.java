package org.firstinspires.ftc.teamcode.pedro.Auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "GoodTeamHiveDown", group = "Autonomous")
public class GoodTeamHiveDown extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 132, 270);
    private final Pose shootPreloads = poseFactory.of(59.9862, 119.2241, 270);
    private final Pose point2Start = poseFactory.of(59.9862, 119.2241, 270);
    private final Pose point2 = poseFactory.of(48.0771, 121.0565, 90);
    private final Pose shootFlowerPollenStart = poseFactory.of(48.0771, 121.0565, 90);
    private final Pose shootFlowerPollen = poseFactory.of(60.4647, 119.325, 270);
    private final Pose parkStart = poseFactory.of(60.4647, 119.325, 270);
    private final Pose park = poseFactory.of(13.0552, 118.6029, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shootPreloads()),
                follow(follower, path2()),
                follow(follower, shootFlowerPollen()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path shootPreloads() {
        return Paths.line(start, shootPreloads).linear(start, shootPreloads);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path shootFlowerPollen() {
        return Paths.line(shootFlowerPollenStart, shootFlowerPollen).linear(shootFlowerPollenStart, shootFlowerPollen);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
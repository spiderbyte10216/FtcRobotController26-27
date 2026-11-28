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

@Autonomous(name = "GoodTeamHiveUp", group = "Autonomous")
public class GoodTeamHiveUp extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.8645, 8.1243, 180);
    private final Pose collectFromGarden = poseFactory.of(9.7919, 19.6885, 270);
    private final Pose point2Start = poseFactory.of(9.7919, 19.6885, 270);
    private final Pose point2 = poseFactory.of(9.8401, 13.7234, 270);
    private final Pose point3Start = poseFactory.of(9.8401, 13.7234, 270);
    private final Pose point3 = poseFactory.of(58.6424, 15.4713, 90);
    private final Pose point4Start = poseFactory.of(58.6424, 15.4713, 90);
    private final Pose point4 = poseFactory.of(16.0586, 45.8159, 180);
    private final Pose point5Start = poseFactory.of(16.0586, 45.8159, 180);
    private final Pose point5 = poseFactory.of(9.5994, 93.1802, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, collectFromGarden()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5())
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

    public Path collectFromGarden() {
        return Paths.line(start, collectFromGarden).linear(start, collectFromGarden);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }
}
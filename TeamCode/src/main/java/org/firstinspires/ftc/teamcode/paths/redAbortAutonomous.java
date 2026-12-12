package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
@Autonomous(name = "Red Abort Autonomous", group = "Auto")
public class redAbortAutonomous extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        Pose start = new Pose(11.4, 132.8, 0);
        Path path = line(start, new Pose(11.4, 121.9, 0)).constant(0);

        follower.setPose(start);

        waitForStart();

        follower.update();
        follower.follow(path);

        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();
        }
    }
}

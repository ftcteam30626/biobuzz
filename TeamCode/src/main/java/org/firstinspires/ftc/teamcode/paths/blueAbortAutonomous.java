package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
@Autonomous(name = "Blue Abort Autonomous", group = "Auto")
public class blueAbortAutonomous extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        Pose start = new Pose(126.8, 9.1, 0);
        Path path = line(start, new Pose(126.8, 26.6, 0)).constant(0);

        follower.setPose(start);

        waitForStart();

        follower.update();
        follower.follow(path);

        while (opModeIsActive() && !follower.atParametricEnd()) {
            follower.update();
        }
    }
}

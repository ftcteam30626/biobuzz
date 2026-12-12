package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

// NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
@Autonomous(name = "Red Strong Autonomous", group = "Auto")
public class redStrongAutonomous extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        // Start at (58.2, 9.9) facing 90
        follower.setPose(new Pose(58.2, 9.9, Math.toRadians(90)));

        // 2: (58.2, 9.9) -> (10.6, 9.4), constant heading 180
        Path path2 = line(new Pose(58.2, 9.9, Math.toRadians(180)), new Pose(10.6, 9.4, Math.toRadians(180)))
                .constant(Math.toRadians(180));

        // 3: curve (10.6, 9.4) -> (47.4, 118.6) via (26, 89.3) and (13.8, 65), heading 180 -> 290
        Path path3 = curve(new Pose(10.6, 9.4), new Pose(26, 89.3), new Pose(13.8, 65), new Pose(47.4, 118.6))
                .heading(Interpolator.linear(Math.toRadians(180), Math.toRadians(290)));

        // 4: (47.4, 118.6) -> (47, 129), constant heading 90
        Path path4 = line(new Pose(47.4, 118.6, Math.toRadians(90)), new Pose(47, 129, Math.toRadians(90)))
                .constant(Math.toRadians(90));

        // 5: (47, 129) -> (59.6, 109.4), heading 90 -> 270
        Path path5 = line(new Pose(47, 129), new Pose(59.6, 109.4))
                .heading(Interpolator.linear(Math.toRadians(90), Math.toRadians(270)));

        // 6: (59.6, 109.4) -> (13.1, 109.4), constant heading 270
        Path path6 = line(new Pose(59.6, 109.4, Math.toRadians(270)), new Pose(13.1, 109.4, Math.toRadians(270)))
                .constant(Math.toRadians(270));

        waitForStart();
        follower.update();

        // 1: turn in place at (58.2, 9.9) from heading 90 to 180 (time-limited hold)
        follower.hold(new Pose(58.2, 9.9, Math.toRadians(180)));
        ElapsedTime turnTimer = new ElapsedTime();
        while (opModeIsActive() && turnTimer.seconds() < 1.0) {
            follower.update();
        }

        Path[] sequence = {path2, path3, path4, path5, path6};
        for (Path path : sequence) {
            if (!opModeIsActive()) return;
            follower.follow(path);
            while (opModeIsActive() && !follower.atParametricEnd()) {
                follower.update();
            }
        }
    }
}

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

// Mirror of redStrongAutonomous across the field's vertical centerline (x -> 144 - x, heading -> 180 - heading).
// NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
@Autonomous(name = "Blue Strong Autonomous", group = "Auto")
public class blueStrongAutonomous extends LinearOpMode {
    @Override
    public void runOpMode() {
        Follower follower = Constants.create(hardwareMap);

        // Start at (85.8, 9.9) facing 90
        follower.setPose(new Pose(85.8, 9.9, Math.toRadians(90)));

        // 2: (85.8, 9.9) -> (133.4, 9.4), constant heading 0
        Path path2 = line(new Pose(85.8, 9.9, Math.toRadians(0)), new Pose(133.4, 9.4, Math.toRadians(0)))
                .constant(Math.toRadians(0));

        // 3: curve (133.4, 9.4) -> (96.6, 118.6) via (118, 89.3) and (130.2, 65), heading 0 -> -110
        Path path3 = curve(new Pose(133.4, 9.4), new Pose(118, 89.3), new Pose(130.2, 65), new Pose(96.6, 118.6))
                .heading(Interpolator.linear(Math.toRadians(0), Math.toRadians(-110)));

        // 4: (96.6, 118.6) -> (97, 129), constant heading 90
        Path path4 = line(new Pose(96.6, 118.6, Math.toRadians(90)), new Pose(97, 129, Math.toRadians(90)))
                .constant(Math.toRadians(90));

        // 5: (97, 129) -> (84.4, 109.4), heading 90 -> -90
        Path path5 = line(new Pose(97, 129), new Pose(84.4, 109.4))
                .heading(Interpolator.linear(Math.toRadians(90), Math.toRadians(-90)));

        // 6: (84.4, 109.4) -> (130.9, 109.4), constant heading -90 (270)
        Path path6 = line(new Pose(84.4, 109.4, Math.toRadians(-90)), new Pose(130.9, 109.4, Math.toRadians(-90)))
                .constant(Math.toRadians(-90));

        waitForStart();
        follower.update();

        // 1: turn in place at (85.8, 9.9) from heading 90 to 0 (time-limited hold)
        follower.hold(new Pose(85.8, 9.9, Math.toRadians(0)));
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

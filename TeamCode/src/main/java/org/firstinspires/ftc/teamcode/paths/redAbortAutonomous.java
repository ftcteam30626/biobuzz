package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/*
 * RED ABORT AUTONOMOUS
 *
 * Start (31.2, 133) facing 270, drive straight to (10.3, 91.5), keeping heading 270.
 */
@NextAutonomous(name = "Red Abort Autonomous", group = "Auto")
public class redAbortAutonomous extends NextOpMode {

    private final FearOfBot robot;
    private final Follower follower;

    public redAbortAutonomous(FearOfBot robot) {
        super(robot);
        this.robot = robot;
        this.follower = Constants.create(hardwareMap);
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        // Start at (31.2, 133) facing 270.
        follower.setPose(new Pose(31.2, 133, Math.toRadians(270)));

        // (31.2, 133) -> (10.3, 91.5), constant heading 270.
        Path abort = line(new Pose(31.2, 133, Math.toRadians(270)), new Pose(10.2, 119.3, Math.toRadians(270)))
                .constant(Math.toRadians(270));

        Groups.sequential(
                Commands.instant(() -> follower.follow(abort)),
                Commands.waitUntil(follower::atParametricEnd)
        ).schedule();
    }

    // Runs every loop while PLAY is active.
    @Override
    public void periodic() {
        follower.update();
        robot.sendTelemetry(telemetry);
    }
}

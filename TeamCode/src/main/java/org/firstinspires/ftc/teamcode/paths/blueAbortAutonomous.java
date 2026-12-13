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
 * BLUE ABORT AUTONOMOUS (redAbortAutonomous rotated 180 degrees: x -> 144 - x, y -> 144 - y, heading + 180)
 *
 * Start (112.8, 11) facing 90, drive straight to (133.7, 52.5), keeping heading 90.
 */
@NextAutonomous(name = "Blue Abort Autonomous", group = "Auto")
public class blueAbortAutonomous extends NextOpMode {

    private final FearOfBot robot;
    private final Follower follower;

    public blueAbortAutonomous(FearOfBot robot) {
        super(robot);
        this.robot = robot;
        this.follower = Constants.create(hardwareMap);
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        // Start at (112.8, 11) facing 90.
        follower.setPose(new Pose(112.8, 11, Math.toRadians(90)));

        // (112.8, 11) -> (133.7, 52.5), constant heading 90.
        Path abort = line(new Pose(112.8, 11, Math.toRadians(90)), new Pose(131.9, 21.4, Math.toRadians(90)))
                .constant(Math.toRadians(90));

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

package org.firstinspires.ftc.teamcode.PedroPathing.Paths;

import static com.pedropathing.api.Paths.line;
import static org.firstinspires.ftc.teamcode.PedroPathing.Points.redPoints.redGardenHiveStartPosition;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.PedroPathing.constants.Constants;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/*
 * FILLER PATH
 *
 * Placeholder auto: start at redGardenHiveStartPosition, drive straight to (36.6, 24.5),
 * keeping heading 90 the whole way. Replace with a real path later.
 */
@NextAutonomous(name = "Filler Path", group = "Auto")
public class fillerPath extends NextOpMode {

    private final FearOfBot robot;
    private final Follower follower;

    public fillerPath(FearOfBot robot) {
        super(robot);
        this.robot = robot;
        this.follower = Constants.create(hardwareMap);
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        follower.setPose(redGardenHiveStartPosition);

        // redGardenHiveStartPosition -> (36.6, 24.5), constant heading 90.
        double heading = Math.toRadians(90);
        Path filler = line(redGardenHiveStartPosition, new Pose(55, 24.5, heading))
                .constant(heading);

        Groups.sequential(
                Commands.instant(() -> follower.follow(filler)),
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

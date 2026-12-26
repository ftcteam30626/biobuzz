package org.firstinspires.ftc.teamcode.PedroPathing.Paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static org.firstinspires.ftc.teamcode.PedroPathing.Points.bluePoints.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/*
 * BLUE INDEPENDENT AUTO (with branches)
 *
 *   Start -> Shoot -> Garden -> Hive 1 recheck -> check hive 1
 *
 *   Hive 1 tipped?
 *     YES -> nextHive()
 *     NO  -> shoot again, check again
 *              tipped now? YES -> nextHive()
 *                          NO  -> park down (END)
 *
 *   nextHive():   (the (*) section)
 *     Hive flower -> flower hive shoot spot -> recollect -> back to shoot spot -> shoot -> park up (END)
 *
 * "Tipped" = Limelight.checkHiveTipped() saw no tag for 0.5 s. Each section below is its own method that
 * returns a Command, so the routine at the top of start() reads like the outline above.
 *
 * Every straight move turns evenly from the robot's heading to the point's heading (set in bluePoints).
 * Curves hold one constant heading. At a flower point the robot waits 3 s.
 */
@NextAutonomous(name = "Blue Independent Auto", group = "Auto")
public class blueIndependentAuto extends NextOpMode {

    private static final Limelight.Alliance ALLIANCE = Limelight.Alliance.BLUE; // Limelight pipeline.

    private static final long RECHECK_WAIT_MS = 3000;  // Wait at a recheck point before looking for the tag.
    private static final long FLOWER_WAIT_MS = 3000;    // Wait at any flower point (stand-in for collecting, until we have one).
    private static final long AFTER_SHOT_WAIT_MS = 3000; // Wait after a shot before moving again (temporary 3 s).

    private final FearOfBot robot;
    private final Follower follower;
    private boolean followerActive = true;
    private Command routine = Command.NOOP; // Kept so the fail-safe can cancel it.

    public blueIndependentAuto(FearOfBot robot) {
        super(robot);
        this.robot = robot;
        this.follower = Constants.create(hardwareMap);
        robot.limelight.init(hardwareMap, ALLIANCE);
        robot.intake.init(hardwareMap);
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        robot.drivetrain.init(hardwareMap);

        follower.setPose(new Pose(blueGardenHiveStartPosition.x(), blueGardenHiveStartPosition.y(), Math.toRadians(270)));

        // The whole auto, top to bottom.
        routine = Groups.sequential(
                shoot(),
                goTo(blueGardenPosition),
                goTo(blueHiveByGardenRecheckPosition),
                checkHive(),
                Commands.conditional(
                        robot.limelight::isHiveTipped,
                        nextHive(),          // Hive 1 is tipped: move on.
                        retryHive1()));      // Not tipped: shoot again and look again.
        routine.schedule();
    }

    // ---- Branch: hive 1 was not tipped ----
    private Command retryHive1() {
        return Groups.sequential(
                shoot(),
                checkHive(),
                Commands.conditional(
                        robot.limelight::isHiveTipped,
                        nextHive(),          // Tipped now: move on.
                        parkSouth()));        // Still not tipped: park down and finish.
    }

    // ---- The (*) section: hive 2 onward ----
    private Command nextHive() {
        return Groups.sequential(
                curveTo(blueHiveFlowerPosition, blueHiveFlowerControl1, blueHiveFlowerControl2), // Curve from the recheck spot.
                goTo(blueFlowerHiveShootPosition),
                recollect(),         // Fence pollen, then back to the shoot spot.
                shoot(),
                parkNorth());
    }

    private Command recollect() {
        return Groups.sequential(
                goTo(blueAllianceFencePollenPosition),
                goTo(blueFlowerHiveShootPosition));
    }

    private Command parkNorth()   { return goTo(blueParkNorthPosition); }
    private Command parkSouth() { return goTo(blueParkSouthPosition); }

    // ---- Building blocks ----

    /** Look for a hive tag for 0.5 s (Limelight.TIP_CHECK_MS); read the answer with limelight.isHiveTipped(). */
    private Command checkHive() {
        return robot.limelight.checkHiveTipped();
    }

    /** Shoot (Outtake.shoot: gate open, wait, gate close), then wait before moving again. */
    private Command shoot() {
        return Groups.sequential(
                Commands.instant(() -> followerActive = false), // Pedro stops driving during the shot.
                robot.outtake.shoot(),
                Commands.waitMs(AFTER_SHOT_WAIT_MS));
    }

    /**
     * Drive in a straight line from wherever the robot is to the point, turning evenly along the line
     * from the current heading to the point's heading (the short way round). At a flower point it
     * then waits FLOWER_WAIT_MS before the next step.
     */
    private Command goTo(Pose target) {
        Command drive = Commands.lazy(() -> Groups.sequential(
                Commands.instant(() -> {
                    followerActive = true;
                    try {
                        Pose here = follower.pose();
                        double turn = Math.atan2(Math.sin(target.heading() - here.heading()),
                                Math.cos(target.heading() - here.heading())); // -180..180 degrees.
                        follower.follow(line(here, new Pose(target.x(), target.y(), here.heading() + turn))
                                .heading(Interpolator.linear(here.heading(), here.heading() + turn)));
                    } catch (RuntimeException e) {
                        failSafe(e);
                    }
                }),
                Commands.waitUntil(follower::atParametricEnd)));
        if (isRecheck(target)) return Groups.sequential(drive, Commands.waitMs(RECHECK_WAIT_MS));
        return isFlower(target) ? Groups.sequential(drive, Commands.waitMs(FLOWER_WAIT_MS)) : drive;
    }

    /**
     * Curve from wherever the robot is, bending through the control points, to the point, turning evenly
     * from the current heading to the point's heading (the short way round). Waits at flower points like goTo().
     */
    private Command curveTo(Pose target, Pose... controls) {
        Command drive = Commands.lazy(() -> Groups.sequential(
                Commands.instant(() -> {
                    followerActive = true;
                    try {
                        Pose here = follower.pose();
                        double turn = Math.atan2(Math.sin(target.heading() - here.heading()),
                                Math.cos(target.heading() - here.heading()));
                        Pose[] points = new Pose[controls.length + 2];
                        points[0] = here;
                        System.arraycopy(controls, 0, points, 1, controls.length);
                        points[points.length - 1] = new Pose(target.x(), target.y(), here.heading() + turn);
                        follower.follow(curve(points)
                                .heading(Interpolator.linear(here.heading(), here.heading() + turn)));
                    } catch (RuntimeException e) {
                        failSafe(e);
                    }
                }),
                Commands.waitUntil(follower::atParametricEnd)));
        return isFlower(target) ? Groups.sequential(drive, Commands.waitMs(FLOWER_WAIT_MS)) : drive;
    }

    /** True for either recheck point. */
    private static boolean isRecheck(Pose point) {
        return point == blueHiveByGardenRecheckPosition || point == blueHiveByFlowerRecheckPosition;
    }

    /** True for any flower point. */
    private static boolean isFlower(Pose point) {
        return point == blueGardenFlowerPosition || point == blueHiveFlowerPosition;
    }

    // Runs every loop while PLAY is active.
    @Override
    public void periodic() {
        try {
            if (followerActive) {
                follower.update();
            } else {
                follower.localizer.update(); // Keep tracking position while shooting.
            }
        } catch (RuntimeException e) {
            failSafe(e);
        }
        robot.sendTelemetry(telemetry);
    }

    /** If anything throws, stop the routine and the robot. */
    private void failSafe(RuntimeException error) {
        telemetry.addData("AUTO ERROR", error.toString());
        robot.panels.addData("AUTO ERROR", error.toString());
        routine.cancel();
        try { follower.stop(); } catch (RuntimeException ignored) { }
    }

    // Runs once when the auto ends. Commands don't run after STOP, so stop the motors directly.
    @Override
    public void end() {
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.outtake.stopNow();
    }
}

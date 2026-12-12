package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.Mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/*
 * RED INDEPENDENT AUTO (built step by step)
 *
 * Start (55, 7.6) facing 90.
 *   1. Move forward to (55, 24), keeping heading 90.
 *   2. Align to the hive with the Limelight and shoot (same as the teleop X shot).
 *   3. Curve to (5.5, 8.4) via (47.1, 6.5), heading 180.
 *   4. Wait 0.5s, short line to (16.6, 10.7), then curve to (58.6, 116.2) with heading 180 -> 270, then shoot again.
 *   5. Recollect: lines to (27.5, 138), (9.9, 138), and back to (58.6, 116.2), then shoot.
 *   6. Park: line to (11, 116.2), constant heading 270.
 *
 * NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
 */
@NextAutonomous(name = "Red Independent Auto", group = "Auto")
public class redIndependentAuto extends NextOpMode {

    // ---- Settings ----
    private static final Limelight.Alliance ALLIANCE = Limelight.Alliance.RED; // Limelight pipeline.

    private static final double SHOOT_HEADING_DEG = 270;   // Heading we shoot from at the goal point.
    private static final double HEADING_TOLERANCE_DEG = 5; // Close enough to SHOOT_HEADING_DEG.
    private static final long AFTER_SHOT_WAIT_MS = 500; // Wait after the shooter gate closes before moving again.
    // Foresight maxPathSpeed (a fraction of full power) for each move. Constants has 0.7.
    private static final double FORWARD_SPEED = 1.0;     // First move forward.
    private static final double WALL_CURVE_SPEED = 0.8;  // Curve to the wall (the slowest part).
    private static final double RECOLLECT_SPEED = 0.8;  // The recollect lines.
    private static final double PARK_SPEED = 1.0;     // Park move.
    private static final double PARK_X = 11;           // Park point.
    private static final double PARK_Y = 116.2;
    private static final double GOAL_CURVE_SPEED = 1.0;  // Curve up to the goal (1.0 = full power).

    private final FearOfBot robot;
    private final Follower follower;
    private boolean followerActive = true;
    private Command routine = Command.NOOP; // The whole auto, kept so the fail-safe can cancel it.
    private boolean failed = false;         // True once the fail-safe has taken over and is driving to park.
    private Double originalMaxPathSpeed; // Foresight's maxPathSpeed before we limited it.

    public redIndependentAuto(FearOfBot robot) {
        super(robot);
        this.robot = robot;
        this.follower = Constants.create(hardwareMap);
        robot.limelight.init(hardwareMap, ALLIANCE); // Starts the Limelight on the alliance's pipeline.
        robot.intake.init(hardwareMap);              // Battery voltage for the intake readout (same as the teleop).
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        robot.drivetrain.init(hardwareMap);

        // Intake and transfer run for the whole auto. Scheduled on their own (like the teleop), not inside
        // the sequence below, so nothing in the sequence can hold them up.
        robot.intake.turnOn().schedule();
        robot.transfer.turnOn().schedule();

        // Start at (55, 7.6) facing 90.
        follower.setPose(new Pose(55, 7.6, Math.toRadians(90)));
        originalMaxPathSpeed = ((Foresight) follower.algorithm()).config.maxPathSpeed.get();

        // Forward from (55, 7.6) to (55, 24), constant heading 90.
        Path forward = line(new Pose(55, 7.6, Math.toRadians(90)), new Pose(55, 24, Math.toRadians(90)))
                .constant(Math.toRadians(90));

        // Curve from (55, 24) to (5.5, 8.4) via (47.1, 6.5), constant heading 180.
        Path toWall = curve(new Pose(55, 24), new Pose(47.1, 6.5), new Pose(5.5, 8.4))
                .constant(Math.toRadians(180));

        // Small line from the wall (5.5, 8.4) out to (16.6, 10.7), constant heading 180.
        Path backOff = line(new Pose(5.5, 8.4, Math.toRadians(180)), new Pose(16.6, 10.7, Math.toRadians(180)))
                .constant(Math.toRadians(180));

        // Curve from (16.6, 10.7) to (58.6, 116.2) via 4 control points, heading 180 -> 270.
        Path toGoal = curve(
                new Pose(16.6, 10.7),
                new Pose(28.5, 21.5),
                new Pose(41.8, 84.4),
                new Pose(2.8, 98.9),
                new Pose(55.6, 108.4),
                new Pose(58.6, 116.2))
                .heading(Interpolator.linear(Math.toRadians(180), Math.toRadians(270)));

        // Recollect: three lines starting and ending at the goal point (58.6, 116.2).
        // R1: goal -> (27.5, 138), constant heading 180.
        Path recollect1 = line(new Pose(58.6, 116.2, Math.toRadians(180)), new Pose(27.5, 138, Math.toRadians(180)))
                .constant(Math.toRadians(180));
        // R2: (27.5, 138) -> (9.9, 138), constant heading 180.
        Path recollect2 = line(new Pose(27.5, 138, Math.toRadians(180)), new Pose(9.9, 138, Math.toRadians(180)))
                .constant(Math.toRadians(180));
        // R3: (9.9, 138) -> goal. Heading goes 180 -> 270 over the first 70% of the line, then stays at 270.
        // (Done as two lines: Path.linear(..., endT) throws "t must be between 0 and 1" in Pedro 3.0.2.)
        double midX = 9.9 + 0.7 * (58.6 - 9.9);
        double midY = 138 + 0.7 * (116.2 - 138);
        Path recollect3a = line(new Pose(9.9, 138), new Pose(midX, midY))
                .heading(Interpolator.linear(Math.toRadians(180), Math.toRadians(270)));
        Path recollect3b = line(new Pose(midX, midY, Math.toRadians(270)), new Pose(58.6, 116.2, Math.toRadians(270)))
                .constant(Math.toRadians(270));

        // Park: goal point -> (11, 116.2), constant heading 270.
        Path park = line(new Pose(58.6, 116.2, Math.toRadians(270)), new Pose(PARK_X, PARK_Y, Math.toRadians(270)))
                .constant(Math.toRadians(270));

        // The three lines as ONE path, so the follower drives straight through the corners. Following them
        // one by one stops and restarts at each corner, and the heading drifts there.
        Path recollect = path(recollect1, recollect2, recollect3a, recollect3b);

        routine = Groups.sequential(
                robot.outtake.spinUp(),   // Gate to rest, shooter spinning.
                Commands.instant(() -> setPathSpeed(FORWARD_SPEED)),
                followPath(forward),
                shoot(),
                Commands.waitMs(AFTER_SHOT_WAIT_MS), // Wait after the gates close before moving.
                Commands.instant(() -> followerActive = true), // Pedro drives again after the shot.
                Commands.instant(() -> setPathSpeed(WALL_CURVE_SPEED)),
                followPath(toWall),
                Commands.waitMs(AFTER_SHOT_WAIT_MS), // Wait 0.5s, then go to the goal.
                Commands.instant(() -> setPathSpeed(GOAL_CURVE_SPEED)),
                followPath(backOff),
                followPath(toGoal),
                Commands.instant(() -> setPathSpeed(originalMaxPathSpeed)), // Back to the Constants speed.
                faceShootHeading(),
                shoot(),

                // Recollect: out to (27.5, 138), along to (9.9, 138), back to the goal point, then shoot.
                Commands.instant(() -> followerActive = true), // Pedro drives again after the shot.
                Commands.instant(() -> setPathSpeed(RECOLLECT_SPEED)),
                followPath(recollect),
                Commands.instant(() -> setPathSpeed(originalMaxPathSpeed)), // Back to the Constants speed.
                faceShootHeading(),
                shoot(),

                // Park.
                Commands.instant(() -> followerActive = true), // Pedro drives again after the shot.
                Commands.instant(() -> setPathSpeed(PARK_SPEED)),
                followPath(park)
        );
        routine.schedule();
    }

    // Runs every loop while PLAY is active.
    @Override
    public void periodic() {
        try {
            if (followerActive || failed) {
                follower.update();
            } else {
                // While aligning, the follower must not drive, but the robot's position must keep being tracked
                // (follower.update() starts with the localizer update), or the next path starts from a wrong pose.
                follower.localizer.update();
            }
        } catch (RuntimeException e) {
            failSafePark(e);
        }
        robot.sendTelemetry(telemetry);
    }

    /**
     * Fail-safe: if anything goes wrong while following paths, stop the routine and drive straight to the
     * park point from wherever the robot is (constant heading 270, PARK_SPEED). If even that fails, stop.
     */
    private void failSafePark(RuntimeException error) {
        if (failed) { // The fail-safe itself failed: just stop.
            try { follower.stop(); } catch (RuntimeException ignored) { }
            return;
        }
        failed = true;
        telemetry.addData("AUTO ERROR", error.toString());
        robot.panels.addData("AUTO ERROR", error.toString());
        routine.cancel(); // Stop the rest of the auto (and any shot in progress).
        followerActive = true;
        try {
            setPathSpeed(PARK_SPEED);
            Pose here = follower.pose();
            follower.follow(line(new Pose(here.x(), here.y(), Math.toRadians(270)),
                    new Pose(PARK_X, PARK_Y, Math.toRadians(270)))
                    .constant(Math.toRadians(270)));
        } catch (RuntimeException e) {
            try { follower.stop(); } catch (RuntimeException ignored) { }
        }
    }

    /**
     * Same as the teleop X shot (FearOfBot.shoot):
     *   0. set the RPM from the distance table (hive distance from the Limelight)
     *   1. align to the hive and wait for the shooter to be at speed. This ends
     *      when aligned AND at speed (safety cap: Outtake.ALIGN_WAIT_MS, e.g. if no tag is in view)
     *   2. open the shooter gate for Outtake.GATE_OPEN_MS
     *   3. close the shooter gate (the intake gate stays open the whole auto)
     */
    private Command shoot() {
        return Groups.sequential(
                Commands.instant(() -> followerActive = false), // The Pedro follower stops driving while we align.
                // Pick the RPM from Outtake's distance table (same as the teleop). With no tag in view
                // the shooter just stays at the RPM spinUp() set (Outtake.TARGET_RPM).
                Commands.instant(() -> {
                    double distanceCm = robot.limelight.hiveDistanceCm();
                    if (!Double.isNaN(distanceCm)) {
                        robot.outtake.setTargetRpm(Outtake.entryForDistance(distanceCm).rpm);
                    }
                }),
                Groups.race(
                        Groups.deadline(
                                Groups.parallel(
                                        Commands.waitUntil(robot.outtake::atTargetRpm), // shooter up to speed
                                        Commands.waitUntil(robot.limelight::isAligned)), // lined up with the hive
                                robot.drivetrain.alignDrive(gamepad1, robot.limelight)), // turns toward the hive
                        Commands.waitMs(Outtake.ALIGN_WAIT_MS)),                         // safety timer
                robot.outtake.gateOpen(),
                Commands.waitMs(Outtake.GATE_OPEN_MS),
                robot.outtake.gateClose()); // The intake gate stays open.
    }

    /**
     * Holds the goal point facing SHOOT_HEADING_DEG (270) until the heading is within
     * HEADING_TOLERANCE_DEG (gives up after 1 second), so the shot starts from 270 and not 180.
     */
    private Command faceShootHeading() {
        double target = Math.toRadians(SHOOT_HEADING_DEG);
        return Groups.sequential(
                Commands.instant(() -> {
                    followerActive = true;
                    try {
                        follower.hold(new Pose(58.6, 116.2, target));
                    } catch (RuntimeException e) {
                        failSafePark(e);
                    }
                }),
                Groups.race(
                        Commands.waitUntil(() -> {
                            double error = target - follower.pose().heading();
                            return Math.abs(Math.atan2(Math.sin(error), Math.cos(error)))
                                    < Math.toRadians(HEADING_TOLERANCE_DEG);
                        }),
                        Commands.waitMs(1000)));
    }

    /** Starts following the path and finishes when it is done. follower.update() runs in periodic(). */
    private Command followPath(Path path) {
        return Groups.sequential(
                Commands.instant(() -> {
                    try {
                        follower.follow(path);
                    } catch (RuntimeException e) {
                        failSafePark(e);
                    }
                }),
                Commands.waitUntil(follower::atParametricEnd));
    }

    // Runs once when the auto ends. Commands don't run after STOP, so stop the motors directly.
    @Override
    public void end() {
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.outtake.stopNow();
    }

    /** Sets Foresight's maxPathSpeed (a fraction of full power) for the paths that follow. */
    private void setPathSpeed(double speed) {
        ((Foresight) follower.algorithm()).config.maxPathSpeed.set(speed);
    }
}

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
 * BLUE INDEPENDENT AUTO: redIndependentAuto mirrored both ways (a 180 degree rotation about the field center).
 *
 * Every point: x -> 144 - x, y -> 144 - y, heading -> heading + 180
 * (90 becomes 270, 180 becomes 0, 270 becomes 90). The shoot heading is therefore 90.
 *
 * Start (89, 136.4) facing 270.
 *   1. Move forward to (89, 120), keeping heading 270.
 *   2. Align to the hive with the Limelight and shoot (same as the teleop X shot).
 *   3. Curve to (138.5, 135.6) via (96.9, 137.5), heading 0.
 *   4. Wait 0.5s, short line to (127.4, 133.3), then curve to (85.4, 27.8) with heading 0 -> 90, then shoot again.
 *   5. Recollect: lines to (116.5, 6), (136, 6), and back to (85.4, 27.8), then shoot.
 *   6. Park: line to (130, 27.8), constant heading 90.
 *
 * NOTE: Pedro is not tuned yet and Constants.create() returns null, so this will not run until it is.
 */
@NextAutonomous(name = "Blue Independent Auto", group = "Auto")
public class blueIndependentAuto extends NextOpMode {

    // ---- Settings ----
    private static final Limelight.Alliance ALLIANCE = Limelight.Alliance.BLUE; // Limelight pipeline.

    private static final double SHOOT_HEADING_DEG = 90;    // Heading we shoot from at the goal point.
    private static final double HEADING_TOLERANCE_DEG = 5; // Close enough to SHOOT_HEADING_DEG.
    private static final long AFTER_SHOT_WAIT_MS = 500; // Wait after the shooter gate closes before moving again.
    // Foresight maxPathSpeed (a fraction of full power) for each move. Constants has 0.7.
    private static final double FORWARD_SPEED = 1.0;     // First move forward.
    private static final double WALL_CURVE_SPEED = 0.8;  // Curve to the wall (the slowest part).
    private static final double RECOLLECT_SPEED = 0.8;  // The recollect lines.
    private static final double PARK_SPEED = 1.0;     // Park move.
    private static final double PARK_X = 130;          // Park point (red's 11, mirrored).
    private static final double PARK_Y = 27.8;
    private static final double GOAL_X = 85.4;         // Goal point (mirror of red's 58.6).
    private static final double GOAL_Y = 27.8;
    private static final double GOAL_CURVE_SPEED = 1.0;  // Curve up to the goal (1.0 = full power).

    private final FearOfBot robot;
    private final Follower follower;
    private boolean followerActive = true;
    private Command routine = Command.NOOP; // The whole auto, kept so the fail-safe can cancel it.
    private boolean failed = false;         // True once the fail-safe has taken over and is driving to park.
    private Double originalMaxPathSpeed; // Foresight's maxPathSpeed before we limited it.

    public blueIndependentAuto(FearOfBot robot) {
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

        // Start at (89, 136.4) facing 270.
        follower.setPose(new Pose(89, 136.4, Math.toRadians(270)));
        originalMaxPathSpeed = ((Foresight) follower.algorithm()).config.maxPathSpeed.get();

        // Forward from (89, 136.4) to (89, 120), constant heading 270.
        Path forward = line(new Pose(89, 136.4, Math.toRadians(270)), new Pose(89, 120, Math.toRadians(270)))
                .constant(Math.toRadians(270));

        // Curve from (89, 120) to (138.5, 135.6) via (96.9, 137.5), constant heading 0.
        Path toWall = curve(new Pose(89, 120), new Pose(96.9, 137.5), new Pose(138.5, 135.6))
                .constant(Math.toRadians(0));

        // Small line from the wall (138.5, 135.6) out to (127.4, 133.3), constant heading 0.
        Path backOff = line(new Pose(138.5, 135.6, Math.toRadians(0)), new Pose(127.4, 133.3, Math.toRadians(0)))
                .constant(Math.toRadians(0));

        // Curve from (127.4, 133.3) to (85.4, 27.8) via 4 control points, heading 0 -> 90.
        Path toGoal = curve(
                new Pose(127.4, 133.3),
                new Pose(115.5, 122.5),
                new Pose(102.2, 59.6),
                new Pose(141.2, 45.1),
                new Pose(88.4, 35.6),
                new Pose(GOAL_X, GOAL_Y))
                .heading(Interpolator.linear(Math.toRadians(0), Math.toRadians(90)));

        // Recollect: three lines starting and ending at the goal point (85.4, 27.8).
        // R1: goal -> (116.5, 6), constant heading 0.
        Path recollect1 = line(new Pose(GOAL_X, GOAL_Y, Math.toRadians(0)), new Pose(116.5, 6, Math.toRadians(0)))
                .constant(Math.toRadians(0));
        // R2: (116.5, 6) -> (136, 6), constant heading 0.
        Path recollect2 = line(new Pose(116.5, 6, Math.toRadians(0)), new Pose(136, 6, Math.toRadians(0)))
                .constant(Math.toRadians(0));
        // R3: (136, 6) -> goal. Heading goes 0 -> 90 over the first 70% of the line, then stays at 90.
        // (Done as two lines: Path.linear(..., endT) throws "t must be between 0 and 1" in Pedro 3.0.2.)
        double midX = 136 + 0.7 * (GOAL_X - 136);
        double midY = 6 + 0.7 * (GOAL_Y - 6);
        Path recollect3a = line(new Pose(136, 6), new Pose(midX, midY))
                .heading(Interpolator.linear(Math.toRadians(0), Math.toRadians(90)));
        Path recollect3b = line(new Pose(midX, midY, Math.toRadians(90)), new Pose(GOAL_X, GOAL_Y, Math.toRadians(90)))
                .constant(Math.toRadians(90));

        // Park: goal point -> (130, 27.8), constant heading 90.
        Path park = line(new Pose(GOAL_X, GOAL_Y, Math.toRadians(90)), new Pose(PARK_X, PARK_Y, Math.toRadians(90)))
                .constant(Math.toRadians(90));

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

                // Recollect: out to (116.5, 6), along to (136, 6), back to the goal point, then shoot.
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
     * park point from wherever the robot is (constant heading 90, PARK_SPEED). If even that fails, stop.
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
            follower.follow(line(new Pose(here.x(), here.y(), Math.toRadians(90)),
                    new Pose(PARK_X, PARK_Y, Math.toRadians(90)))
                    .constant(Math.toRadians(90)));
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
     * Holds the goal point facing SHOOT_HEADING_DEG (90) until the heading is within
     * HEADING_TOLERANCE_DEG (gives up after 1 second), so the shot starts from 90 and not 0.
     */
    private Command faceShootHeading() {
        double target = Math.toRadians(SHOOT_HEADING_DEG);
        return Groups.sequential(
                Commands.instant(() -> {
                    followerActive = true;
                    try {
                        follower.hold(new Pose(GOAL_X, GOAL_Y, target));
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

package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.RedPaths;
import org.firstinspires.ftc.teamcode.Autonomous.Points.RedPoints;
import org.firstinspires.ftc.teamcode.Mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.TeleOp.FearOfBot;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/*
 * AUTO BUILDER: a list of steps that becomes one Ivy Command.
 *
 *   new AutoBuilder(robot, follower, onStep)
 *       .followPath(paths.startToAudienceLaunch)
 *       .launchPollen(2030)
 *       .build();
 *
 * Every step ends when its job is done. The time limits are only backups, so that one miss
 * (no tag, nothing picked up, robot blocked) can't stall the rest of the auto.
 */
public class AutoBuilder {

    // Parking starts by this long after the routine starts, finished or not. AUTO is 30 s.
    private static final long PARK_AT_MS = 25_000;

    // ---- Backup time limits ----
    private static final long PATH_TIMEOUT_MS = 5000;
    private static final long TURN_TIMEOUT_MS = 3000;
    private static final long INTAKE_TIMEOUT_MS = 1500;

    private static final double TURN_TOLERANCE = Math.toRadians(3);

    private final FearOfBot robot;
    private final Follower follower;
    private final Consumer<String> onStep;   // Told the name of each step as it starts, for telemetry.
    private final List<Command> steps = new ArrayList<>();

    public AutoBuilder(FearOfBot robot, Follower follower, Consumer<String> onStep) {
        this.robot = robot;
        this.follower = follower;
        this.onStep = onStep;
    }

    /** Drives a path. Done at the end of the path. */
    public AutoBuilder followPath(Path path) {
        Pose end = path.endPose();
        return step("Follow path to (" + Math.round(end.x()) + ", " + Math.round(end.y()) + ")",
                Groups.sequential(
                        Commands.instant(() -> follower.follow(path)),
                        Commands.waitUntil(follower::atParametricEnd)
                                .raceWith(Commands.waitMs(PATH_TIMEOUT_MS))));
    }

    /** Turns in place to this field heading. Done within TURN_TOLERANCE of it. */
    public AutoBuilder turnTo(double degrees) {
        double target = Math.toRadians(degrees);
        return step("Turn to " + Math.round(degrees),
                Groups.sequential(
                        Commands.instant(() -> follower.hold(follower.pose().withHeading(target))),
                        Commands.waitUntil(() -> headingError(target) < TURN_TOLERANCE)
                                .raceWith(Commands.waitMs(TURN_TIMEOUT_MS))));
    }

    /**
     * Aims at the HIVE and LAUNCHES. Done when the shooter gate closes. Same sequence as TeleOp.
     *
     * @param fallbackRpm shooter speed to use if no HIVE tag is in view when the step starts
     */
    public AutoBuilder launchPollen(double fallbackRpm) {
        Command setSpeed = Commands.instant(() -> {
            double distanceCm = robot.limelight.hiveDistanceCm();
            robot.outtake.setTargetRpm(Double.isNaN(distanceCm)
                    ? fallbackRpm
                    : Outtake.entryForDistance(distanceCm).rpm);
        }).requiring(robot.outtake);

        return step("Launch POLLEN", robot.launchSequence(setSpeed, aimAtHive()));
    }

    /** Stays put while the intake pulls in POLLEN. Done when the intake is holding some. */
    public AutoBuilder intakePollen() {
        return step("Intake POLLEN",
                robot.intake.waitForPollen().raceWith(Commands.waitMs(INTAKE_TIMEOUT_MS)));
    }

    /** Looks for the HIVE's AprilTags. Follow with .tipped(...) and then .notTipped(...). */
    public TipCheck checkHiveTip() {
        step("Check for HIVE TIP", robot.limelight.checkHiveTipped());
        return new TipCheck();
    }

    /** Looks for the HIVE's AprilTags and runs these steps only if it has not tipped. */
    public AutoBuilder ifHiveNotTipped(AutoBuilder notTipped) {
        return checkHiveTip()
                .tipped(new AutoBuilder(robot, follower, onStep))
                .notTipped(notTipped);
    }

    // The two halves of checkHiveTip(). Separate classes so that Java insists on both branches,
    // in this order: nothing else can be called until .notTipped(...) has been.

    public class TipCheck {
        /** The steps to run if the HIVE tipped. */
        public TipBranch tipped(AutoBuilder ifTipped) {
            return new TipBranch(ifTipped);
        }
    }

    public class TipBranch {
        private final AutoBuilder ifTipped;

        private TipBranch(AutoBuilder ifTipped) {
            this.ifTipped = ifTipped;
        }

        /** The steps to run if the HIVE did not tip. */
        public AutoBuilder notTipped(AutoBuilder ifNotTipped) {
            steps.add(Commands.conditional(
                    robot.limelight::isHiveTipped, ifTipped.build(), ifNotTipped.build()));
            return AutoBuilder.this;
        }
    }

    /** PARKS at the audience side of the LOADING ZONE. See park(). */
    public AutoBuilder parkAudienceSide() {
        return park("Park audience side", RedPoints.PARK_AUDIENCE_SIDE);
    }

    /** PARKS at the rear side of the LOADING ZONE. See park(). */
    public AutoBuilder parkRearSide() {
        return park("Park rear side", RedPoints.PARK_REAR_SIDE);
    }

    // Every step before this gets until PARK_AT_MS after it started; then it is cut off, wherever
    // the robot is, and the robot drives straight to the spot. If the steps finish sooner, it parks
    // right away. Use it once, as the last thing in a routine.
    private AutoBuilder park(String name, Pose spot) {
        Command everythingBefore = build();
        steps.clear();
        steps.add(everythingBefore.raceWith(Commands.waitMs(PARK_AT_MS)));
        // A LAUNCH that was cut off leaves the gates open.
        steps.add(robot.intake.gateClose());
        steps.add(robot.outtake.gateClose());
        return step(name, Groups.sequential(
                Commands.instant(() -> follower.follow(RedPaths.lineTo(follower.pose(), spot))),
                Commands.waitUntil(follower::atParametricEnd)
                        .raceWith(Commands.waitMs(PATH_TIMEOUT_MS))));
    }

    /** Runs another list of steps, then carries on. */
    public AutoBuilder then(AutoBuilder next) {
        steps.add(next.build());
        return this;
    }

    public Command build() {
        if (steps.isEmpty()) return Commands.instant(() -> {});
        return Groups.sequential(steps.toArray(new Command[0]));
    }

    // ---- Helpers ----

    private AutoBuilder step(String name, Command command) {
        steps.add(Commands.instant(() -> onStep.accept(name)));
        steps.add(command);
        return this;
    }

    // Turns in place toward the HIVE, through the follower so the two don't fight over the motors.
    // Pedro's turn is counterclockwise-positive; turnPower() is clockwise-positive, hence the minus.
    private Command aimAtHive() {
        return Commands.infinite(() -> follower.manual(0, 0, -robot.limelight.turnPower(true, 0.0)))
                .setEnd(condition -> follower.hold(follower.pose()));
    }

    private double headingError(double target) {
        double error = target - follower.pose().heading();
        return Math.abs(Math.atan2(Math.sin(error), Math.cos(error)));
    }
}

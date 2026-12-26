package org.firstinspires.ftc.teamcode.PedroPathing.Paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;
import static org.firstinspires.ftc.teamcode.PedroPathing.Points.redPoints.*;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Constants;
import org.firstinspires.ftc.teamcode.PedroPathing.Points.PathState;
import org.firstinspires.ftc.teamcode.TeleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextAutonomous;
import dev.nextftc.robot.opmode.NextOpMode;

/*
 * RED INDEPENDENT AUTO
 *
 * Garden hive:
 * Start -> Shoot -> Garden -> Recheck
 * Heading: 180 -> 60
 *
 * Hive 1:
 * Tipped -> Flower hive section
 * Standing -> Shoot again -> Garden flower -> wait -> New shooting position (no recheck)
 *   -> Shoot -> Park south
 *
 * Flower hive:
 * Shoot position -> Hive flower -> Retreat
 * -> Shoot position -> Fence pollen (heading held at 180)
 * -> Pause 1.5 s -> Flower hive recheck
 *
 * Fence pollen -> recheck:
 * Heading: 180 -> 300
 *
 * Final hive check:
 * Tipped -> Park north
 * Standing -> Shoot -> Park north
 *
 * Parking:
 * Heading: 300 -> 270
 *
 * "Tipped" = no hive tag seen for Limelight.TIP_CHECK_MS.
 *
 * Paths are built once in buildPaths().
 * The autonomous uses the normal Pedro Pathing path-state structure.
 */

@NextAutonomous(name = "Red Independent Auto", group = "Auto")
public class redIndependentAuto extends NextOpMode {

    private static final Limelight.Alliance ALLIANCE =
            Limelight.Alliance.RED;

    // Complete the recheck rotation before the end of the path.
    private static final double GARDEN_RECHECK_HEADING_END_T = 0.85;

    private static final long GARDEN_WAIT_MS = 1500;
    private static final long FENCE_WAIT_MS = 1500;
    private static final long RECHECK_WAIT_MS = 1500;
    private static final long FLOWER_WAIT_MS = 1500;
    private static final long AFTER_SHOT_WAIT_MS = 1500;
    private static final long TURN_TIMEOUT_MS = 3000;

    private static final double TURN_TOLERANCE =
            Math.toRadians(3);

    private final FearOfBot robot;
    private final Follower follower;

    private final ElapsedTime pathTimer = new ElapsedTime();

    private PathState pathState = PathState.START;
    private boolean tagSeen = false;
    private boolean aligning = false;   // True during the wait after a shot: turn toward the hive with the Limelight.

    // Paths
    private Path toShootSpot;
    private Path gardenCurve;
    private Path toRecheck;

    private Path toFlowerHiveShoot;
    private Path toHiveFlower;
    private Path toHiveFlowerRetreat;
    private Path backToFlowerHiveShoot;

    private Path toFencePollen;
    private Path pollenToRecheck;

    private Path toGardenFlower;
    private Path gardenFlowerToNewShoot;

    private Path parkNorth;
    private Path parkSouth;


    public redIndependentAuto(FearOfBot robot) {
        super(robot);

        this.robot = robot;
        this.follower = Constants.create(hardwareMap);

        robot.limelight.init(hardwareMap, ALLIANCE);
        robot.intake.init(hardwareMap);
    }


    /*
     * HEADING NOTE: the Pedro Pathing library we use (core 3.0.0) has a bug. Its .linear(start, end)
     * heading runs BACKWARDS on straight lines (end -> start), because the library's pathCompletion()
     * is inverted for them, and its 3-argument .linear(start, end, endT) throws an exception. So we do
     * the linear heading ourselves: turn the short way from startHeading to endHeading, finishing by
     * endT of the way along the path (1.0 = at the very end), then hold. Along a straight line, t is
     * the fraction of the distance travelled.
     */
    private static Interpolator linearHeading(double startHeading, double endHeading, double endT) {
        double turn = Math.atan2(Math.sin(endHeading - startHeading), Math.cos(endHeading - startHeading));
        return (curve, t) -> {
            double progress = Math.max(0.0, Math.min(t / endT, 1.0));
            double heading = startHeading + turn * progress;
            return Math.atan2(Math.sin(heading), Math.cos(heading));
        };
    }

    private static Interpolator linearHeading(double startHeading, double endHeading) {
        return linearHeading(startHeading, endHeading, 1.0);
    }

    // Straight line, heading turns evenly from the first point's heading to the second's.
    private static Path lineTo(Pose from, Pose to) {
        return line(from, to).heading(linearHeading(from.heading(), to.heading()));
    }


    private void buildPaths() {

        // Initial garden hive route.
        toShootSpot = lineTo(
                redGardenHiveStartPosition,
                redGardenHiveShootPosition
        );

        gardenCurve = curve(
                redGardenHiveShootPosition,
                redGardenCurveControlPoint,
                redGardenPosition
        ).constant(redGardenPosition.heading());


        // 1. Garden -> Hive 1 recheck.
        // Linear heading interpolation from 180 to 60 degrees.
        toRecheck = line(
                redGardenPosition,
                redHiveByGardenRecheckPosition
        ).heading(linearHeading(
                redGardenPosition.heading(),
                redHiveByGardenRecheckPosition.heading(),
                GARDEN_RECHECK_HEADING_END_T
        ));


        // Curve toward the flower hive shoot position.
        toFlowerHiveShoot = curve(
                redHiveByGardenRecheckPosition,
                redFlowerHiveShootControlPoint,
                redFlowerHiveShootPosition
        ).heading(linearHeading(
                redHiveByGardenRecheckPosition.heading(),
                redFlowerHiveShootPosition.heading()
        ));


        // Hive flower collection.
        toHiveFlower = lineTo(
                redFlowerHiveShootFacing90Position,
                redHiveFlowerPosition
        );

        toHiveFlowerRetreat = lineTo(
                redHiveFlowerPosition,
                redHiveFlowerRetreatPosition
        );

        // Retreat -> shoot position, already facing 270 the whole way.
        backToFlowerHiveShoot = line(
                redHiveFlowerRetreatPosition,
                redFlowerHiveShootPosition
        ).constant(redFlowerHiveShootPosition.heading());


        // Fence pollen route.
        // Hold 180 degrees throughout this path.
        toFencePollen = curve(
                redFlowerHiveShootFacing180Position,
                redFencePollenControlPoint,
                redAllianceFencePollenPosition
        ).constant(redAllianceFencePollenPosition.heading());


        /*
         * 2. FENCE POLLEN -> FLOWER HIVE RECHECK
         *
         * Goes straight to the recheck position (not via the shoot position).
         * Heading: 180 -> 300 degrees.
         */

        pollenToRecheck = lineTo(
                redAllianceFencePollenPosition,
                redHiveByFlowerRecheckPosition
        );


        /*
         * 3. FINAL PARK
         *
         * Both outcomes use the same path.
         *
         * Heading:
         * 300 -> 270 degrees.
         */

        parkNorth = lineTo(
                redHiveByFlowerRecheckPosition,
                redParkNorthPosition
        );


        // Contingency: garden recheck -> garden flower -> back to the garden recheck.
        // Heading held at 180 the whole way.
        toGardenFlower = curve(
                redHiveByGardenRecheckPosition,
                redGardenFlowerControlPoint,
                redGardenFlowerPosition
        ).constant(redGardenFlowerPosition.heading());

        // Garden flower -> new shooting position (heading 180 -> 270).
        gardenFlowerToNewShoot = lineTo(
                redGardenFlowerPosition,
                redGardenNewShootPosition
        );

        // Park south from the new shooting position (270 -> 270).
        parkSouth = lineTo(
                redGardenNewShootPosition,
                redParkSouthPosition
        );
    }


    // Runs once when PLAY is pressed.
    @Override
    public void start() {

        robot.drivetrain.init(hardwareMap);

        follower.setPose(redGardenHiveStartPosition);

        buildPaths();
        setPathState(PathState.START);
    }


    // Main autonomous state machine.
    private void autonomousPathUpdate() {

        switch (pathState) {

            // ---- GARDEN HIVE ----

            case START:
                drive(toShootSpot);
                setPathState(PathState.DRIVE_TO_GARDEN_SHOOT);
                break;

            case DRIVE_TO_GARDEN_SHOOT:
                if (pathDone()) {
                    shoot();
                    setPathState(PathState.GARDEN_SHOOTING);
                }
                break;

            case GARDEN_SHOOTING:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(gardenCurve);
                    setPathState(PathState.DRIVE_TO_GARDEN);
                }
                break;

            case DRIVE_TO_GARDEN:
                if (pathDone()) {
                    setPathState(PathState.GARDEN_COLLECT);
                }
                break;

            case GARDEN_COLLECT:
                if (waited(GARDEN_WAIT_MS)) {
                    drive(toRecheck);
                    setPathState(PathState.DRIVE_TO_GARDEN_RECHECK);
                }
                break;

            case DRIVE_TO_GARDEN_RECHECK:
                if (pathDone()) {
                    startHiveCheck();
                    setPathState(PathState.GARDEN_HIVE_CHECK);
                }
                break;

            case GARDEN_HIVE_CHECK:
                switch (hiveCheck()) {

                    case TIPPED:
                        setPathState(PathState.START_FLOWER_HIVE);
                        break;

                    case STANDING:
                        setPathState(PathState.RETRY_SHOOT);
                        break;

                    default:
                        break;
                }
                break;


            // ---- HIVE 1 RETRY ----

            case RETRY_SHOOT:
                shoot();
                setPathState(PathState.RETRY_SHOOTING);
                break;

            case RETRY_SHOOTING: // Go collect from the garden flower.
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(toGardenFlower);
                    setPathState(PathState.DRIVE_TO_GARDEN_FLOWER);
                }
                break;

            case DRIVE_TO_GARDEN_FLOWER:
                if (pathDone()) {
                    setPathState(PathState.GARDEN_FLOWER_COLLECT);
                }
                break;

            case GARDEN_FLOWER_COLLECT: // Wait at the garden flower, then go to the new shooting position (no recheck).
                if (waited(GARDEN_WAIT_MS)) {
                    drive(gardenFlowerToNewShoot);
                    setPathState(PathState.DRIVE_TO_NEW_SHOOT);
                }
                break;

            case DRIVE_TO_NEW_SHOOT: // At the new shooting position: shoot once, then park south.
                if (pathDone()) {
                    shoot();
                    setPathState(PathState.NEW_SHOOT_SHOOTING);
                }
                break;

            case NEW_SHOOT_SHOOTING:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(parkSouth);
                    setPathState(PathState.DONE);
                }
                break;


            // ---- FLOWER HIVE ----

            case START_FLOWER_HIVE:
                drive(toFlowerHiveShoot);
                setPathState(PathState.DRIVE_TO_FLOWER_HIVE);
                break;

            case DRIVE_TO_FLOWER_HIVE:
                if (pathDone()) {
                    setPathState(PathState.FLOWER_HIVE_PAUSE);
                }
                break;

            case FLOWER_HIVE_PAUSE:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    turnTo(redFlowerHiveShootFacing90Position);
                    setPathState(PathState.TURN_TO_HIVE_FLOWER);
                }
                break;

            case TURN_TO_HIVE_FLOWER:
                if (turnDone(redFlowerHiveShootFacing90Position)) {
                    drive(toHiveFlower);
                    setPathState(PathState.DRIVE_TO_HIVE_FLOWER);
                }
                break;

            case DRIVE_TO_HIVE_FLOWER:
                if (pathDone()) {
                    setPathState(PathState.HIVE_FLOWER_COLLECT);
                }
                break;

            case HIVE_FLOWER_COLLECT:
                if (waited(FLOWER_WAIT_MS)) {
                    drive(toHiveFlowerRetreat);
                    setPathState(PathState.RETREAT_FROM_HIVE_FLOWER);
                }
                break;

            case RETREAT_FROM_HIVE_FLOWER:
                if (pathDone()) {
                    drive(backToFlowerHiveShoot);
                    setPathState(PathState.DRIVE_BACK_TO_FLOWER_HIVE);
                }
                break;

            case DRIVE_BACK_TO_FLOWER_HIVE:
                if (pathDone()) {
                    turnTo(redFlowerHiveShootFacing270Position);
                    setPathState(PathState.TURN_TO_FLOWER_HIVE);
                }
                break;

            case TURN_TO_FLOWER_HIVE:
                if (turnDone(redFlowerHiveShootFacing270Position)) {
                    shoot();
                    setPathState(PathState.FLOWER_HIVE_SHOOTING);
                }
                break;

            case FLOWER_HIVE_SHOOTING:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    turnTo(redFlowerHiveShootFacing180Position);
                    setPathState(PathState.TURN_TO_FENCE_POLLEN);
                }
                break;

            case TURN_TO_FENCE_POLLEN:
                if (turnDone(redFlowerHiveShootFacing180Position)) {
                    drive(toFencePollen);
                    setPathState(PathState.DRIVE_TO_FENCE_POLLEN);
                }
                break;


            // ---- FENCE POLLEN, THEN STRAIGHT TO THE FLOWER HIVE RECHECK ----

            case DRIVE_TO_FENCE_POLLEN: // Arrived at the fence pollen: start the pause.
                if (pathDone()) {
                    setPathState(PathState.FENCE_POLLEN_COLLECT);
                }
                break;

            case FENCE_POLLEN_COLLECT: // Paused 1.5 s: go to the recheck position.
                if (waited(FENCE_WAIT_MS)) {
                    drive(pollenToRecheck);
                    setPathState(PathState.DRIVE_TO_FLOWER_RECHECK);
                }
                break;

            case DRIVE_TO_FLOWER_RECHECK: // Arrived at the recheck position: start waiting.
                if (pathDone()) {
                    setPathState(PathState.FLOWER_RECHECK_PAUSE);
                }
                break;

            case FLOWER_RECHECK_PAUSE:
                if (waited(RECHECK_WAIT_MS)) {
                    startHiveCheck();
                    setPathState(PathState.FLOWER_HIVE_CHECK);
                }
                break;


            // ---- FINAL HIVE CHECK ----

            case FLOWER_HIVE_CHECK:
                switch (hiveCheck()) {

                    case TIPPED:
                        drive(parkNorth);
                        setPathState(PathState.DONE);
                        break;

                    case STANDING:
                        shoot();
                        setPathState(PathState.FLOWER_RECHECK_SHOOTING);
                        break;

                    default:
                        break;
                }
                break;


            // Not tipped: shoot, then park.
            case FLOWER_RECHECK_SHOOTING:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(parkNorth);
                    setPathState(PathState.DONE);
                }
                break;


            // ---- END ----

            case DONE:
                break;
        }
    }


    // ---- HELPERS ----

    private void setPathState(PathState state) {
        pathState = state;
        pathTimer.reset();
    }


    private void drive(Path path) {
        aligning = false;
        follower.follow(path);
    }


    private boolean pathDone() {
        return follower.atParametricEnd();
    }


    private boolean waited(long ms) {
        return pathTimer.milliseconds() >= ms;
    }


    // Shoot while holding the current position and heading.
    // For the wait after the shot (AFTER_SHOT_WAIT_MS) the robot also aligns to the hive (see periodic()).
    private void shoot() {
        follower.hold(follower.pose());
        robot.outtake.shoot().schedule();
        aligning = true;
    }


    // While aligning, the Limelight turns the robot (no driving). When the wait ends, hold where it ended up.
    private void alignDuringShot() {

        if (!aligning) {
            return;
        }

        if (waited(AFTER_SHOT_WAIT_MS)) {
            aligning = false;
            follower.hold(follower.pose());
            return;
        }

        robot.drivetrain.drive(0, 0, robot.limelight.turnPower(true, 0.0));
    }


    // Turn in place to a point's heading. The robot stays where it is.
    private void turnTo(Pose target) {

        aligning = false;

        Pose here = follower.pose();

        follower.hold(new Pose(
                here.x(),
                here.y(),
                target.heading()
        ));
    }


    private boolean turnDone(Pose target) {

        double error =
                target.heading() - follower.pose().heading();

        error = Math.atan2(
                Math.sin(error),
                Math.cos(error)
        );

        return Math.abs(error) < TURN_TOLERANCE
                || waited(TURN_TIMEOUT_MS);
    }


    // ---- LIMELIGHT HIVE CHECK ----

    private enum Hive {
        CHECKING,
        TIPPED,
        STANDING
    }


    private void startHiveCheck() {
        tagSeen = false;
        pathTimer.reset();
    }


    private Hive hiveCheck() {

        if (robot.limelight.hasHiveTag()) {
            tagSeen = true;
        }

        if (!waited(Limelight.TIP_CHECK_MS)) {
            return Hive.CHECKING;
        }

        return tagSeen ? Hive.STANDING : Hive.TIPPED;
    }


    // Runs every loop while PLAY is active.
    @Override
    public void periodic() {

        try {

            follower.update();
            alignDuringShot();
            autonomousPathUpdate();

        } catch (RuntimeException e) {

            failSafe(e);
        }


        String tags = robot.limelight.detectedTagIds();

        telemetry.addData("Path state", pathState.name());
        telemetry.addData("Follower mode", follower.mode());

        telemetry.addData(
                "Heading (deg)",
                Math.toDegrees(follower.pose().heading())
        );

        telemetry.addData(
                "Tag detected",
                tags.isEmpty() ? "NO" : "YES"
        );

        telemetry.addData(
                "Tag IDs",
                tags.isEmpty() ? "none" : tags
        );


        robot.panels.addData("Path state", pathState.name());
        robot.panels.addData("Follower mode", String.valueOf(follower.mode()));

        robot.panels.addData(
                "Heading (deg)",
                Math.toDegrees(follower.pose().heading())
        );

        robot.panels.addData(
                "Tag detected",
                tags.isEmpty() ? "NO" : "YES"
        );

        robot.panels.addData(
                "Tag IDs",
                tags.isEmpty() ? "none" : tags
        );

        robot.sendTelemetry(telemetry);
    }


    // Stop the autonomous if a runtime error occurs.
    private void failSafe(RuntimeException error) {

        telemetry.addData("AUTO ERROR", error.toString());
        robot.panels.addData("AUTO ERROR", error.toString());

        pathState = PathState.DONE;

        try {

            follower.stop();

        } catch (RuntimeException ignored) {
            // Best-effort fail-safe stop.
        }
    }


    // Runs once when the auto ends.
    @Override
    public void end() {

        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.outtake.stopNow();
    }
}
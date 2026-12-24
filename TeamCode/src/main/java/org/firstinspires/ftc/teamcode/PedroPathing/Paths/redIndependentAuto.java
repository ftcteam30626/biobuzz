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
import org.firstinspires.ftc.teamcode.PedroPathing.constants.Constants;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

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

    private static final double GARDEN_CURVE_HEADING =
            Math.toRadians(180);

    private static final double GARDEN_RECHECK_START_HEADING =
            Math.toRadians(180);

    private static final double GARDEN_RECHECK_END_HEADING =
            Math.toRadians(60);

    // Complete the 180 -> 60 rotation before the end of the path.
    private static final double GARDEN_RECHECK_HEADING_END_T = 0.85;

    private static final double FLOWER_RECOLLECT_START_HEADING =
            Math.toRadians(180);

    private static final double FLOWER_RECHECK_END_HEADING =
            Math.toRadians(300);

    private static final double FLOWER_PARK_END_HEADING =
            Math.toRadians(270);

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

    private int pathState = 0;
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

        // Same shoot location with different intended headings.
        Pose flowerHiveShootFacing90 = new Pose(
                redFlowerHiveShootPosition.x(),
                redFlowerHiveShootPosition.y(),
                Math.toRadians(90)
        );

        Pose flowerHiveShootFacing180 = new Pose(
                redFlowerHiveShootPosition.x(),
                redFlowerHiveShootPosition.y(),
                Math.toRadians(180)
        );


        // Initial garden hive route.
        toShootSpot = lineTo(
                redGardenHiveStartPosition,
                redGardenHiveShootPosition
        );

        gardenCurve = curve(
                redGardenHiveShootPosition,
                redGardenCurveControlPoint,
                redGardenPosition
        ).constant(GARDEN_CURVE_HEADING);


        // 1. Garden -> Hive 1 recheck.
        // Linear heading interpolation from 180 to 60 degrees.
        toRecheck = line(
                redGardenPosition,
                redHiveByGardenRecheckPosition
        ).heading(linearHeading(
                GARDEN_RECHECK_START_HEADING,
                GARDEN_RECHECK_END_HEADING,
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
                flowerHiveShootFacing90,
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
                flowerHiveShootFacing180,
                redFencePollenControlPoint,
                redAllianceFencePollenPosition
        ).constant(FLOWER_RECOLLECT_START_HEADING);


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

        parkNorth = line(
                redHiveByFlowerRecheckPosition,
                redParkNorthPosition
        ).heading(linearHeading(
                FLOWER_RECHECK_END_HEADING,
                FLOWER_PARK_END_HEADING
        ));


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

        follower.setPose(new Pose(
                redGardenHiveStartPosition.x(),
                redGardenHiveStartPosition.y(),
                Math.toRadians(90)
        ));

        buildPaths();
        setPathState(0);
    }


    // Main autonomous state machine.
    private void autonomousPathUpdate() {

        switch (pathState) {

            // ---- GARDEN HIVE ----

            case 0:
                drive(toShootSpot);
                setPathState(1);
                break;

            case 1:
                if (pathDone()) {
                    shoot();
                    setPathState(2);
                }
                break;

            case 2:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(gardenCurve);
                    setPathState(3);
                }
                break;

            case 3:
                if (pathDone()) {
                    setPathState(4);
                }
                break;

            case 4:
                if (waited(GARDEN_WAIT_MS)) {
                    drive(toRecheck);
                    setPathState(5);
                }
                break;

            case 5:
                if (pathDone()) {
                    startHiveCheck();
                    setPathState(6);
                }
                break;

            case 6:
                switch (hiveCheck()) {

                    case TIPPED:
                        setPathState(13);
                        break;

                    case STANDING:
                        setPathState(7);
                        break;

                    default:
                        break;
                }
                break;


            // ---- HIVE 1 RETRY ----

            case 7:
                shoot();
                setPathState(8);
                break;

            case 8: // Go collect from the garden flower.
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(toGardenFlower);
                    setPathState(9);
                }
                break;

            case 9:
                if (pathDone()) {
                    setPathState(10);
                }
                break;

            case 10: // Wait at the garden flower, then go to the new shooting position (no recheck).
                if (waited(GARDEN_WAIT_MS)) {
                    drive(gardenFlowerToNewShoot);
                    setPathState(11);
                }
                break;

            case 11: // At the new shooting position: shoot once, then park south.
                if (pathDone()) {
                    shoot();
                    setPathState(12);
                }
                break;

            case 12:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(parkSouth);
                    setPathState(100);
                }
                break;


            // ---- FLOWER HIVE ----

            case 13:
                drive(toFlowerHiveShoot);
                setPathState(14);
                break;

            case 14:
                if (pathDone()) {
                    setPathState(15);
                }
                break;

            case 15:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    turnTo(90);
                    setPathState(16);
                }
                break;

            case 16:
                if (turnDone(90)) {
                    drive(toHiveFlower);
                    setPathState(17);
                }
                break;

            case 17:
                if (pathDone()) {
                    setPathState(18);
                }
                break;

            case 18:
                if (waited(FLOWER_WAIT_MS)) {
                    drive(toHiveFlowerRetreat);
                    setPathState(19);
                }
                break;

            case 19:
                if (pathDone()) {
                    drive(backToFlowerHiveShoot);
                    setPathState(20);
                }
                break;

            case 20:
                if (pathDone()) {
                    turnTo(270);
                    setPathState(21);
                }
                break;

            case 21:
                if (turnDone(270)) {
                    shoot();
                    setPathState(22);
                }
                break;

            case 22:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    turnTo(180);
                    setPathState(23);
                }
                break;

            case 23:
                if (turnDone(180)) {
                    drive(toFencePollen);
                    setPathState(24);
                }
                break;


            // ---- FENCE POLLEN, THEN STRAIGHT TO THE FLOWER HIVE RECHECK ----

            case 24: // Arrived at the fence pollen: start the pause.
                if (pathDone()) {
                    setPathState(25);
                }
                break;

            case 25: // Paused 1.5 s: go to the recheck position.
                if (waited(FENCE_WAIT_MS)) {
                    drive(pollenToRecheck);
                    setPathState(26);
                }
                break;

            case 26: // Arrived at the recheck position: start waiting.
                if (pathDone()) {
                    setPathState(27);
                }
                break;

            case 27:
                if (waited(RECHECK_WAIT_MS)) {
                    startHiveCheck();
                    setPathState(28);
                }
                break;


            // ---- FINAL HIVE CHECK ----

            case 28:
                switch (hiveCheck()) {

                    case TIPPED:
                        drive(parkNorth);
                        setPathState(100);
                        break;

                    case STANDING:
                        shoot();
                        setPathState(29);
                        break;

                    default:
                        break;
                }
                break;


            // Not tipped: shoot, then park.
            case 29:
                if (waited(AFTER_SHOT_WAIT_MS)) {
                    drive(parkNorth);
                    setPathState(100);
                }
                break;


            // ---- END ----

            case 100:
                break;
        }
    }


    // ---- HELPERS ----

    private void setPathState(int state) {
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


    // Turn in place to a heading in degrees.
    private void turnTo(double headingDeg) {

        aligning = false;

        Pose here = follower.pose();

        follower.hold(new Pose(
                here.x(),
                here.y(),
                Math.toRadians(headingDeg)
        ));
    }


    private boolean turnDone(double headingDeg) {

        double error =
                Math.toRadians(headingDeg) - follower.pose().heading();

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

        telemetry.addData("Path state", pathState);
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


        robot.panels.addData("Path state", pathState);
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

        pathState = 100;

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
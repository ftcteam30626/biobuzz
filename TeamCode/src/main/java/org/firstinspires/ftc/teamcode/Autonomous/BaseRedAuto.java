package org.firstinspires.ftc.teamcode.Autonomous;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Autonomous.Paths.RedPaths;
import org.firstinspires.ftc.teamcode.Autonomous.Points.RedPoints;
import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.Mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.PedroPathing.Constants.Constants;
import org.firstinspires.ftc.teamcode.TeleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextOpMode;

/*
 * BASE RED AUTO: everything the red autos share. An auto extends this and only writes its flow.
 *
 *   @NextAutonomous(name = "Red Something", group = "Auto")
 *   public class RedSomething extends BaseRedAuto {
 *       public RedSomething(FearOfBot robot) { super(robot); }
 *
 *       @Override
 *       protected Command routine() {
 *           return tipAudienceCell()
 *                   .parkRearSide()
 *                   .build();
 *       }
 *   }
 *
 * The sequences below can be chained. Each path starts where its sequence expects the robot to be,
 * so check "starts at" and "ends at" before putting two together. None of them park: a routine
 * ends with parkAudienceSide() or parkRearSide().
 */
public abstract class BaseRedAuto extends NextOpMode {

    // Shooter speed for any LAUNCH where no HIVE tag is in view.
    protected static final double FALLBACK_RPM = Outtake.CLOSE_SHOOT_RPM;

    protected final FearOfBot robot;
    protected final Follower follower;
    protected final RedPaths paths = new RedPaths();

    private String currentStep = "Not started";
    private Command activeRoutine;

    protected BaseRedAuto(FearOfBot robot) {
        super(robot);

        this.robot = robot;
        this.follower = Constants.create(hardwareMap);

        robot.limelight.init(hardwareMap, Limelight.Alliance.RED);
        robot.intake.init(hardwareMap);
    }

    /** The auto's flow. Built and started when PLAY is pressed. */
    protected abstract Command routine();

    /** Where the robot is placed. Override for an auto that starts somewhere else. */
    protected Pose startPose() {
        return RedPoints.START;
    }

    /** A new, empty list of steps. */
    protected AutoBuilder sequence() {
        return new AutoBuilder(robot, follower, step -> currentStep = step);
    }

    // ---- Shared sequences ----

    /**
     * LAUNCH the pre-loads at the audience CELL and intake the GARDEN.
     * Starts at START, ends at AUDIENCE_CHECK.
     */
    protected AutoBuilder tipAudienceCell() {
        return sequence()
                .followPath(paths.startToAudienceLaunch)
                .launchPollen(FALLBACK_RPM)                 // 4 pre-loaded POLLEN
                .followPath(paths.audienceLaunchToGarden)
                .intakePollen()                             // 4 GARDEN POLLEN
                .followPath(paths.gardenToAudienceCheck);
    }

    /**
     * For when the audience CELL did not tip: LAUNCH again, then use the wall FLOWER.
     * Starts at AUDIENCE_CHECK, ends at RETRY_LAUNCH.
     */
    protected AutoBuilder retryAudienceCell() {
        return sequence()
                .launchPollen(FALLBACK_RPM)
                .followPath(paths.audienceCheckToWallFlower)
                .intakePollen()
                .followPath(paths.wallFlowerToRetryLaunch)
                .launchPollen(FALLBACK_RPM);
    }

    /**
     * Work the rear CELL: the rear FLOWER, then the POLLEN along the wall.
     * Starts at AUDIENCE_CHECK, ends at REAR_CHECK.
     */
    protected AutoBuilder scoreRearCell() {
        return sequence()
                .followPath(paths.audienceCheckToRearLaunch)
                .launchPollen(FALLBACK_RPM)                 // 4 GARDEN POLLEN
                .turnTo(90)
                .followPath(paths.rearLaunchToRearFlower)
                .intakePollen()
                .followPath(paths.rearFlowerToRetreat)
                .followPath(paths.retreatToRearLaunch)
                .turnTo(270)
                .launchPollen(FALLBACK_RPM)
                .turnTo(180)
                .followPath(paths.rearLaunchToWallPollen)
                .intakePollen()
                .followPath(paths.wallPollenToRearCheck)
                .ifHiveNotTipped(sequence().launchPollen(FALLBACK_RPM));
    }

    // ---- OpMode ----

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        follower.setPose(startPose());

        robot.outtake.spinUp().schedule();
        robot.intake.turnOn().schedule();
        robot.transfer.turnOn().schedule();

        activeRoutine = routine();
        activeRoutine.schedule();
    }

    // Runs every loop while PLAY is active. NextFTC runs the scheduled commands after this.
    @Override
    public void periodic() {
        try {
            follower.update();
        } catch (RuntimeException error) {
            // Stop the auto rather than drive on a broken follower.
            activeRoutine.cancel();
            follower.stop();
            currentStep = "AUTO ERROR: " + error;
        }

        String tags = robot.limelight.detectedTagIds();

        telemetry.addData("Step", currentStep);
        telemetry.addData("Follower mode", follower.mode());
        telemetry.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Tag IDs", tags.isEmpty() ? "none" : tags);

        robot.panels.addData("Step", currentStep);
        robot.panels.addData("Follower mode", String.valueOf(follower.mode()));
        robot.panels.addData("Heading (deg)", Math.toDegrees(follower.pose().heading()));
        robot.panels.addData("Tag IDs", tags.isEmpty() ? "none" : tags);

        robot.sendTelemetry(telemetry);
    }

    // Runs once when the auto ends.
    @Override
    public void end() {
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.outtake.stopNow();
    }
}

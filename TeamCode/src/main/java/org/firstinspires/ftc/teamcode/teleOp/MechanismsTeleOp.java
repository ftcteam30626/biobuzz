package org.firstinspires.ftc.teamcode.teleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;

import dev.nextftc.robot.opmode.NextOpMode;          // Base class for NextFTC OpModes.
import dev.nextftc.robot.triggers.CommandGamepad;    // Gamepad whose buttons can start commands.

/*
 * MECHANISMS TELEOP (NextFTC, command based) - shared by the Red and Blue TeleOps
 *
 * Everything the robot does is a Command. This class only decides WHEN: buttons start commands
 * (in the constructor), and start() schedules the commands that run for the whole match.
 * There are no "last loop" flags and no per-loop button checks.
 *
 * CONTROLS (gamepad 1):
 *   Left stick  = drive / strafe,  Right stick = turn
 *   X = shoot (FearOfBot.shoot): RPM from the hive distance (table), gate opens only once the shooter is at that RPM
 *   B = same shot as X, but at a fixed 2090 RPM (no table);  Y = same, at a fixed 2250 RPM
 *   LT = HOLD to align to the hive (right stick is ignored while aligning)
 *   D-PAD LEFT = HOLD to flush: intake and transfer run opposite to normal
 *   Shot order: RPM set -> [intake gate opens + aligns + shooter spins up, together; goes on once aligned AND at speed, or after ALIGN_WAIT_MS] -> shooter gate opens -> GATE_OPEN_MS -> intake gate closes -> shooter gate closes.
 *
 * TELEMETRY: every mechanism publishes its own readouts from its periodic(),
 *            sent to Panels and the Driver Station by robot.sendTelemetry().
 *
 * WHAT HAPPENS WHEN:
 *   INIT  = buttons are bound; nothing moves.
 *   PLAY  = the drivetrain drives from the sticks (its default command), the shooter spins up to Outtake.TARGET_RPM,
 *           the intake and transfer turn on, both gates close, the match timer starts, and the light follows the intake current.
 *   STOP  = commands do not run after STOP, so end() turns every mechanism off by hand.
 *
 * To change a button: edit the constructor. To change what happens at PLAY: edit start().
 */
public abstract class MechanismsTeleOp extends NextOpMode {

    private static final double B_SHOT_RPM = 2090; // B shot: fixed RPM (measured at 170).
    private static final double Y_SHOT_RPM = 2250; // Y shot: fixed RPM (measured at 200).

    private final FearOfBot robot; // The robot, so we can reach robot.outtake and robot.intake.
    private final Limelight.Alliance alliance; // Goes into the match log file names.

    // Runs once when INIT is pressed. This is where buttons get hooked up to commands.
    protected MechanismsTeleOp(FearOfBot robot, Limelight.Alliance alliance) {
        super(robot);       // Let NextFTC set up the robot first.
        this.robot = robot; // Save it so start() and end() can use it.
        this.alliance = alliance;
        robot.logger.init(hardwareMap); // Finds the Pinpoint for the match log.

        robot.limelight.init(hardwareMap, alliance); // Starts the Limelight on this alliance's pipeline for the LT align.
        robot.intake.init(hardwareMap);              // Battery voltage for the intake readout.
        robot.drivetrain.setDriverGamepad(gamepad1); // The sticks drive whenever no other command is using the drivetrain.

        CommandGamepad driver = new CommandGamepad(gamepad1);

        driver.x().onTrue(robot.shoot(gamepad1));
        driver.b().onTrue(robot.shoot(gamepad1, B_SHOT_RPM)); // X shot at a fixed RPM (the 170 row of the table).
        driver.y().onTrue(robot.shoot(gamepad1, Y_SHOT_RPM)); // X shot at a fixed RPM (the 200 row of the table).
        driver.leftTrigger().isOver(0.5).whileTrue(robot.drivetrain.alignDrive(gamepad1, robot.limelight));
        driver.dpadLeft().whileTrue(robot.intake.flush());
        driver.dpadLeft().whileTrue(robot.transfer.flush());
    }

    // Runs once when PLAY is pressed (not during INIT).
    // schedule() = "run this command now".
    @Override
    public void start() {
        robot.drivetrain.init(hardwareMap); // Find the drive motors (hardware map is ready now).
        robot.logger.begin(alliance.name(), gamepad1); // Start the match log (robot's back-left corner on field (0, 0); see MatchLogger).
        robot.outtake.spinUp().schedule();  // Gate to GATE_START, shooter to TARGET_RPM.
        robot.intake.turnOn().schedule();
        robot.intake.gateClose().schedule(); // Intake gate starts closed.
        robot.transfer.turnOn().schedule();
        robot.light.startTimer().schedule(); // 2 minute TeleOp timer; the light blinks blue in the last 10 s.
        // Runs every loop for the whole match (it never ends). Light goes green once the intake current is high and stays green
        // (intake is stuck on balls, so we have balls to shoot). A finished shot turns it off again (see FearOfBot.shoot()).
        robot.light.indicate(robot.intake::currentAmps).schedule();
    }

    // Runs every loop while PLAY is active. Commands do the work, so this only sends telemetry.
    @Override
    public void periodic() {
        robot.sendTelemetry(telemetry);
    }

    // Runs once when STOP is pressed. The robot object is reused between OpModes,
    // so we turn everything off to start fresh next time.
    @Override
    public void end() {
        robot.logger.close(); // Finish the match log files.
        robot.drivetrain.setDriverGamepad(null); // Don't let the next OpMode drive from this gamepad.
        robot.drivetrain.stopNow();
        robot.outtake.stopNow();
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.limelight.stopNow();
        robot.light.stopNow();
    }
}

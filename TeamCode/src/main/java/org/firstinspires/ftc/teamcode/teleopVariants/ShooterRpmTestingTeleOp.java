package org.firstinspires.ftc.teamcode.teleopVariants;

import com.pedropathing.ivy.commands.Commands;

import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

/*
 * SHOOTER RPM TESTING TELEOP (NextFTC)
 *
 * CONTROLS (gamepad 1):
 *   Left stick     = drive / strafe
 *   Right stick    = turn (only when NOT aligning)
 *   LEFT TRIGGER   = HOLD to align to the hive (uses the Limelight mechanism)
 *   X              = shoot (gate opens for GATE_OPEN_MS)
 *   D-PAD UP       = shooter RPM +RPM_STEP
 *   D-PAD DOWN     = shooter RPM -RPM_STEP
 *   Y              = flip intake motor direction (starts REVERSE)
 *   D-PAD LEFT     = HOLD to flush: intake and transfer run opposite to normal
 *
 * The shooter RPM change only lives in this OpMode (kept by Outtake until the next PLAY).
 * Outtake.TARGET_RPM is not changed.
 * TELEMETRY: every mechanism shows its own readouts, sent by robot.sendTelemetry().
 */
@NextTeleop(name = "Shooter RPM Testing TeleOp", group = "NextFTC")
public class ShooterRpmTestingTeleOp extends NextOpMode {

    // ---- Settings ----
    private static final double TRIGGER_THRESHOLD = 0.5; // Trigger past this = pressed.
    private static final double RPM_STEP = 10;           // One D-pad press changes the shooter RPM by this much.

    private static final Limelight.Alliance ALLIANCE = Limelight.Alliance.RED; // Limelight pipeline.

    private final FearOfBot robot;

    // Runs once when INIT is pressed. Buttons are hooked up to commands here.
    public ShooterRpmTestingTeleOp(FearOfBot robot) {
        super(robot);
        this.robot = robot;

        robot.limelight.init(hardwareMap, ALLIANCE); // Starts the Limelight on the alliance's pipeline.
        robot.intake.init(hardwareMap);              // Battery voltage for the intake readout.
        robot.drivetrain.setDriverGamepad(gamepad1); // The sticks drive whenever no other command is using the drivetrain.

        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.x().onTrue(robot.outtake.shoot());
        driver.dpadUp().onTrue(Commands.instant(() -> robot.outtake.changeTargetRpm(RPM_STEP)));
        driver.dpadDown().onTrue(Commands.instant(() -> robot.outtake.changeTargetRpm(-RPM_STEP)));
        driver.y().onTrue(robot.intake.flipDirection());
        driver.leftTrigger().isOver(TRIGGER_THRESHOLD).whileTrue(robot.drivetrain.alignDrive(gamepad1, robot.limelight));
        driver.dpadLeft().whileTrue(robot.intake.flush());
        driver.dpadLeft().whileTrue(robot.transfer.flush());
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        robot.drivetrain.init(hardwareMap);
        robot.outtake.spinUp().schedule();  // Gate to rest, shooter to Outtake.TARGET_RPM.
        robot.intake.turnOn().schedule();
        robot.intake.gateClose().schedule(); // Intake gate starts closed.
        robot.transfer.turnOn().schedule();
        robot.light.startTimer().schedule(); // 2 minute timer; blinks blue in the last 10 s.
        robot.light.indicate(robot.intake::currentAmps).schedule(); // Green when the intake is stuck on balls.
    }

    // Runs every loop while PLAY is active. Commands do the work, so this only sends telemetry.
    @Override
    public void periodic() {
        robot.sendTelemetry(telemetry);
    }

    // Runs once when STOP is pressed.
    @Override
    public void end() {
        robot.drivetrain.setDriverGamepad(null);
        robot.drivetrain.stopNow();
        robot.outtake.stopNow();
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.limelight.stopNow();
        robot.light.stopNow();
    }
}

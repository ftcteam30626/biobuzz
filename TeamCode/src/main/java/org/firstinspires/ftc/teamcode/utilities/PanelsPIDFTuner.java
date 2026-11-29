package org.firstinspires.ftc.teamcode.utilities;

import com.bylazar.configurables.annotations.Configurable; // Lets us edit numbers live in Panels.
import com.pedropathing.ivy.commands.Commands;             // Makes one-time Commands for buttons.

import org.firstinspires.ftc.teamcode.Mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

import dev.nextftc.robot.opmode.NextOpMode;               // Base class for NextFTC OpModes.
import dev.nextftc.robot.opmode.NextTeleop;               // Puts this OpMode in the Driver Station's TeleOp list.
import dev.nextftc.robot.triggers.CommandGamepad;         // Gamepad that can run Commands when buttons are pressed.

/*
 * PANELS PIDF TUNER (NextFTC)
 *
 * A full TeleOp with every mechanism (drive, shooter, intake, transfer, Limelight).
 * Change the shooter RPM and PIDF gains in Panels while it runs.
 *
 * HOW TO USE
 *   1. Connect to the robot Wi-Fi and open Panels.
 *   2. On the Driver Station, pick "Panels PIDF Tuner" and press START.
 *   3. In Panels > Configurables, edit the values. Press ENTER after each change.
 *
 * CONTROLS (gamepad 1):
 *   Left stick = drive,  Right stick = turn,  LT (hold) = align to the hive
 *   X = shoot
 *   Y = flip the intake direction (press again to flip it back)
 *
 * The intake always starts REVERSED when you press START.
 */
@Configurable
@NextTeleop(name = "Panels PIDF Tuner", group = "Tuning")
public class PanelsPIDFTuner extends NextOpMode {

    // ======================= EDIT THESE IN PANELS =======================
    public static double TARGET_RPM = Outtake.TARGET_RPM;
    public static double P = Outtake.kP;
    public static double I = Outtake.kI;
    public static double D = Outtake.kD;
    public static double F = Outtake.kF;

    private final FearOfBot robot;

    public PanelsPIDFTuner(FearOfBot robot) {
        super(robot);
        this.robot = robot;

        robot.limelight.init(hardwareMap);
        robot.intake.init(hardwareMap);

        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.x().onTrue(robot.outtake.shoot());
        driver.y().onTrue(Commands.instant(() -> robot.intake.toggleReverse()));
    }

    // Runs once when PLAY is pressed.
    @Override
    public void start() {
        robot.drivetrain.init(hardwareMap);
        robot.outtake.begin();
        robot.intake.turnOn().schedule();
        robot.transfer.setOn(true);
    }

    // Runs every loop while PLAY is active.
    @Override
    public void periodic() {
        // Send the Panels values to the shooter every loop.
        robot.outtake.setGains(P, I, D, F);
        robot.outtake.setTargetRpm(TARGET_RPM);

        // Drive, with LT to align.
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        boolean aligning = gamepad1.left_trigger > 0.5;
        double turn = robot.limelight.turnPower(aligning, gamepad1.right_stick_x);
        robot.drivetrain.drive(forward, strafe, turn);

        // Tuning readouts. The mechanisms add their own lines.
        robot.panels.addData("Target RPM", TARGET_RPM);
        robot.panels.addData("Error (RPM)", TARGET_RPM - robot.outtake.actualRpm());
        robot.panels.addData("Intake reversed", robot.intake.isReversed());
        robot.sendTelemetry(telemetry);
    }

    // Runs once when STOP is pressed.
    @Override
    public void end() {
        robot.drivetrain.stopNow();
        robot.outtake.stopNow();
        robot.intake.stopNow();
        robot.transfer.stopNow();
        robot.limelight.stopNow();
    }
}

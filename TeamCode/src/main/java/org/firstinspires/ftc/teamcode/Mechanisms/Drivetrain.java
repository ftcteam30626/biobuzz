package org.firstinspires.ftc.teamcode.Mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;    // The one Panels manager shared by the whole robot.
import com.bylazar.telemetry.TelemetryManager;   // Where the drive command is published.
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import dev.nextftc.robot.Mechanism;

public class Drivetrain implements Mechanism {

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private double lastForward, lastStrafe, lastTurn; // The most recent drive command, for telemetry.

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    /** Finds the motors. Call once from the OpMode's start(), when the hardware map is ready. */
    public void init(HardwareMap hardwareMap) {
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    // The gamepad that drives by default, or null for none. See setDriverGamepad().
    private Gamepad driverGamepad;

    /**
     * Makes this gamepad drive whenever no other command is using the drivetrain.
     * Call from the OpMode constructor, before PLAY (NextFTC starts the default command at PLAY).
     * Pass null from end() so the next OpMode doesn't inherit this gamepad.
     */
    public void setDriverGamepad(Gamepad gamepad) {
        this.driverGamepad = gamepad;
    }

    /**
     * What the drivetrain does when no other command is using it: drive from the driver gamepad's
     * sticks (or do nothing if setDriverGamepad() was not called). NextFTC starts this at PLAY and
     * brings it back by itself after a command like alignDrive() ends.
     */
    @Override
    public Command getDefaultCommand() {
        return driverGamepad == null ? Mechanism.super.getDefaultCommand() : teleopDrive(driverGamepad);
    }

    /** Drives from the gamepad sticks every loop. */
    public Command teleopDrive(Gamepad gamepad) {
        return infinite(() -> {
            double forward = -gamepad.left_stick_y;
            double strafe = gamepad.left_stick_x;
            double turn = gamepad.right_stick_x;
            drive(forward, strafe, turn);
        });
    }

    /**
     * Sticks drive forward and strafe, but the turn comes from the Limelight so the robot lines up
     * with the hive (the right stick is ignored). Hold it with a trigger (whileTrue) or race it
     * with a wait; the default teleop driving resumes when it ends.
     */
    public Command alignDrive(Gamepad gamepad, Limelight limelight) {
        return infinite(() -> {
            double forward = -gamepad.left_stick_y;
            double strafe = gamepad.left_stick_x;
            double turn = limelight.turnPower(true, 0.0);
            drive(forward, strafe, turn);
        });
    }

    public void drive(double forward, double strafe, double turn) {
        lastForward = forward;  // Remembered only so periodic() can show them on Panels.
        lastStrafe = strafe;
        lastTurn = turn;
        if (leftFront == null) return; // init() has not run yet.

        double denominator = Math.max(
                Math.abs(forward) + Math.abs(strafe) + Math.abs(turn),
                1.0
        );

        double frontLeftPower = (forward + strafe + turn) / denominator;
        double backLeftPower = (forward - strafe + turn) / denominator;
        double frontRightPower = (forward - strafe - turn) / denominator;
        double backRightPower = (forward + strafe - turn) / denominator;

        leftFront.setPower(frontLeftPower);
        leftBack.setPower(backLeftPower);
        rightFront.setPower(frontRightPower);
        rightBack.setPower(backRightPower);
    }

    public void stopNow() {
        drive(0, 0, 0);
    }

    // Runs every loop automatically (FearOfBot lists this mechanism). Publishes what was last commanded.
    @Override
    public void periodic() {
        panels.addData("Drive forward", lastForward);
        panels.addData("Drive strafe", lastStrafe);
        panels.addData("Drive turn", lastTurn);
    }
}

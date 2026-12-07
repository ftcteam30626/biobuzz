package org.firstinspires.ftc.teamcode.teleOp;

import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;

import dev.nextftc.robot.opmode.NextTeleop;          // Puts this OpMode in the Driver Station's TeleOp list.

/*
 * MECHANISMS TELEOP - BLUE. Controls and behavior are in MechanismsTeleOp; this only picks the alliance.
 * NextFTC OpModes use @NextTeleop instead of @TeleOp. The robot (FearOfBot) is passed in automatically.
 */
@NextTeleop(name = "Blue Mechanisms TeleOp", group = "NextFTC")
public class BlueMechanismsTeleOp extends MechanismsTeleOp {

    public BlueMechanismsTeleOp(FearOfBot robot) {
        super(robot, Limelight.Alliance.BLUE);
    }
}

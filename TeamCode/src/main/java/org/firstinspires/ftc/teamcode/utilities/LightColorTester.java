package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.teleOp.FearOfBot;

import dev.nextftc.hardware.actuators.NextRGBIndicator;
import dev.nextftc.robot.opmode.NextOpMode;
import dev.nextftc.robot.opmode.NextTeleop;
import dev.nextftc.robot.triggers.CommandGamepad;

/*
 * LIGHT COLOR TESTER (NextFTC)
 *
 * Finds out which pulse width gives which color on the goBILDA light, including which one is OFF.
 * The light's PWM range is set to 500-2500 microseconds here, so the number on the screen is the
 * real pulse width.
 *
 * CONTROLS (gamepad 1):
 *   D-PAD UP / DOWN    = +50 / -50 microseconds
 *   D-PAD RIGHT / LEFT = +10 / -10 microseconds
 *   A = 500 (lowest)    B = 1100 (red?)    X = 1500 (green?)    Y = 1620 (blue?)
 *
 * Watch the light and note the number where it is really OFF.
 */
@NextTeleop(name = "Light Color Tester", group = "Tuning")
public class LightColorTester extends NextOpMode {

    private static final double PWM_MIN_US = 500;
    private static final double PWM_MAX_US = 2500;

    private final FearOfBot robot;
    // Tolerance 0 so even a 10 microsecond change is sent to the light.
    private final NextRGBIndicator light = new NextRGBIndicator("light", 0.0);
    private double us = 1500;

    public LightColorTester(FearOfBot robot) {
        super(robot);
        this.robot = robot;

        light.setPwmRange(PWM_MIN_US, PWM_MAX_US);

        CommandGamepad driver = new CommandGamepad(gamepad1);
        driver.dpadUp().onTrue(Commands.instant(() -> us += 50));
        driver.dpadDown().onTrue(Commands.instant(() -> us -= 50));
        driver.dpadRight().onTrue(Commands.instant(() -> us += 10));
        driver.dpadLeft().onTrue(Commands.instant(() -> us -= 10));
        driver.a().onTrue(Commands.instant(() -> us = 500));
        driver.b().onTrue(Commands.instant(() -> us = 1100));
        driver.x().onTrue(Commands.instant(() -> us = 1500));
        driver.y().onTrue(Commands.instant(() -> us = 1620));
    }

    @Override
    public void periodic() {
        us = Math.max(PWM_MIN_US, Math.min(PWM_MAX_US, us));
        light.setColor((us - PWM_MIN_US) / (PWM_MAX_US - PWM_MIN_US));
        robot.panels.addData("Pulse width (us)", us);
        robot.sendTelemetry(telemetry);
    }
}

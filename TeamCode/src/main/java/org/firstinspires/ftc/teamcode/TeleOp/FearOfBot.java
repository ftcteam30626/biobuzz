package org.firstinspires.ftc.teamcode.TeleOp;

import com.bylazar.telemetry.PanelsTelemetry;   // Panels: the laptop screen for numbers and live tuning.
import com.bylazar.telemetry.TelemetryManager;  // The object every mechanism adds its readouts to.
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry; // The Driver Station screen.

import org.firstinspires.ftc.teamcode.Mechanisms.Drivetrain;
import org.firstinspires.ftc.teamcode.Mechanisms.Light;
import org.firstinspires.ftc.teamcode.Mechanisms.Limelight;
import org.firstinspires.ftc.teamcode.Mechanisms.MatchLogger;
import org.firstinspires.ftc.teamcode.Mechanisms.Intake;
import org.firstinspires.ftc.teamcode.Mechanisms.Outtake;
import org.firstinspires.ftc.teamcode.Mechanisms.Transfer;

import java.util.Arrays;
import java.util.HashSet;
import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

/*
 * THE ROBOT
 *
 * This class holds every mechanism on the robot. NextFTC finds it automatically
 * (because it implements NextRobot) and hands it to every NextFTC OpMode.
 * Mechanisms listed in getMechanisms() get their periodic() called every loop.
 *
 * TELEMETRY:
 *   Each mechanism publishes its own readouts to Panels from its periodic(), so the
 *   robot and the OpModes never list them. OpModes call robot.sendTelemetry(telemetry)
 *   once per loop, at the end of periodic(), to send everything to Panels and the Driver Station.
 *
 * To add a new mechanism: make it in the Mechanisms folder, add a field here,
 * and add it to getMechanisms(). Its periodic() handles its own telemetry.
 */
public class FearOfBot implements NextRobot {
    // One of each mechanism. "public final" = OpModes can use them, but can't swap them out.
    public final Drivetrain drivetrain = new Drivetrain();
    public final Outtake outtake = new Outtake();
    public final Intake intake = new Intake();
    public final Transfer transfer = new Transfer();
    public final Limelight limelight = new Limelight();
    public final Light light = new Light();
    public final MatchLogger logger = new MatchLogger(outtake, intake, limelight); // Writes the match CSV files (see MatchLogger).

    // The one Panels manager for the whole robot. OpModes can add their own lines to it too.
    public final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    // Tells NextFTC which mechanisms to run periodic() on every loop.
    @Override
    public Set<Mechanism> getMechanisms() {
        // Set.of(...) would be shorter, but it crashes on the Control Hub's older Android version.
        return new HashSet<>(Arrays.asList(drivetrain, outtake, intake, transfer, limelight, light, logger));
    }

    // The shot that is running (or the last one). Used to ignore X while a shot is still going.
    private Command activeShot = Command.NOOP;

    /**
     * The X-button shot. Bind it with onTrue(). Each press builds and starts a fresh shot at the
     * table RPM for the current hive distance, and is ignored while a shot is running. If the
     * Limelight does not see a hive tag at the moment of the press, no shot starts and the light
     * blinks red instead. Pressing X again while it blinks stops the blink.
     *
     * The shot, in order:
     *   1. pick the table row for the distance (RPM + PIDF)
     *   2. at the same time: open the intake gate, align to the hive (sticks still drive forward
     *      and strafe), and wait for the shooter to reach speed. This step ends only when the
     *      robot is aligned AND the shooter is at speed, so neither is cut short. Outtake.ALIGN_WAIT_MS
     *      is a safety cap: if that much time passes (say the tag drops out of view), the shot goes on anyway.
     *   3. open the shooter gate for Outtake.GATE_OPEN_MS
     *   4. close the intake gate, then the shooter gate (so the shooter gate never closes first),
     *      then turn the light off
     */
    public Command shoot(Gamepad driver) {
        // This instant command runs once per X press. All it does is decide whether to start a shot.
        return Commands.instant(() -> {
            double distanceCm = limelight.hiveDistanceCm();
            if (activeShot.isScheduled()) return; // A shot is already going, so ignore this press.
            if (Double.isNaN(distanceCm)) { // No hive tag in view right now.
                logger.onNoTagPress();
                // First press: tell the driver with a red blink. Pressing X again during the blink stops it.
                if (light.isNoTagBlinking()) light.stopNoTagBlink().schedule();
                else light.blinkNoTag().schedule();
                return;
            }
            light.stopNoTagBlink().schedule(); // A tag is in view, so any leftover no-tag blink is over.

            // Quick guide to the building blocks below:
            //   Groups.sequential(a, b, c)  = do a, then b, then c, one after another.
            //   Groups.parallel(a, b, c)    = do a, b and c at the same time; done when ALL are done.
            //   Groups.deadline(main, x)    = do main and x at the same time; when MAIN finishes, stop x.
            //   Groups.race(a, b)           = do a and b at the same time; when EITHER finishes, stop the other.
            //   Commands.waitUntil(test)    = wait until test is true.
            //   Commands.waitMs(ms)         = wait that many milliseconds.
            activeShot = Groups.sequential(

                    // 0. Log that a shot started (MatchLogger). Only records; changes nothing on the robot.
                    Commands.instant(() -> logger.onShotStart(distanceCm)),

                    // 1-4. Spin up to this distance's speed, line up with the sticks still driving, fire.
                    launchSequence(
                            outtake.prepareShot(distanceCm),
                            drivetrain.alignDrive(driver, limelight)));
            activeShot.schedule(); // Start it. From here the scheduler runs it by itself.
        });
    }

    /**
     * The shot itself, shared by the X button (shoot()) and the autos. Done when the shooter gate
     * has closed again.
     *
     * @param setSpeed sets the shooter's target RPM
     * @param aim      turns the robot toward the hive; runs until the robot is ready to fire. It
     *                 differs by caller: TeleOp keeps the driver's sticks, an auto turns in place.
     */
    public Command launchSequence(Command setSpeed, Command aim) {
        return Groups.sequential(

                // 1. Set the shooter speed. It is its own step so the new target is set before
                //    step 2 checks whether the shooter is at speed.
                setSpeed,

                // 2. Get ready to fire. Three things happen together, but we only move on
                //    once the robot is lined up AND the shooter is at speed.
                //    The race adds a safety timer: if it takes longer than ALIGN_WAIT_MS
                //    (for example the tag went out of view), we move on anyway.
                Groups.race(
                        Groups.deadline(
                                // Main part (step 2 ends when all of these are finished):
                                Groups.parallel(
                                        Commands.waitUntil(outtake::atTargetRpm), // shooter up to speed
                                        Commands.waitUntil(limelight::isAligned), // robot lined up with the hive
                                        intake.gateOpen()),                       // open the intake gate
                                // Runs alongside, and stops when the main part is done:
                                aim),                                             // turns the robot toward the hive
                        Commands.waitMs(Outtake.ALIGN_WAIT_MS)),                  // safety timer

                // 3. Fire: open the shooter gate and hold it open for a moment.
                //    (The logger notes whether the shot was aligned and at speed, or went on after the safety timer.)
                Commands.instant(() -> logger.onGateOpen(limelight.isAligned(), outtake.atTargetRpm())),
                outtake.gateOpen(),
                Commands.waitMs(Outtake.GATE_OPEN_MS),

                // 4. Clean up: close the intake gate first, then the shooter gate,
                //    then turn the light off (the shot is over).
                intake.gateClose(),
                outtake.gateClose(),
                Commands.instant(logger::onGateClose), // Writes this shot's row to the log.
                light.clear());
    }

    /**
     * The no-Limelight shot (B = close, Y = far). Same steps as shoot(), but the RPM is fixed and
     * nothing is read from the Limelight, so it works when the camera is down. The driver lines the
     * robot up by hand. Bind it with onTrue(). Ignored while another shot is running.
     *
     * The shot, in order:
     *   1. set the shooter to the fixed RPM and open the intake gate
     *   2. wait for the shooter to reach speed (capped by Outtake.ALIGN_WAIT_MS)
     *   3. open the shooter gate for Outtake.GATE_OPEN_MS
     *   4. close the intake gate, then the shooter gate, then turn the light off
     */
    public Command fixedShoot(double rpm) {
        return Commands.instant(() -> {
            if (activeShot.isScheduled()) return; // A shot is already going, so ignore this press.
            light.stopNoTagBlink().schedule();    // Clear any leftover no-tag blink.

            activeShot = Groups.sequential(
                    Commands.instant(() -> outtake.setTargetRpm(rpm)),
                    intake.gateOpen(),
                    Groups.race(
                            Commands.waitUntil(outtake::atTargetRpm),
                            Commands.waitMs(Outtake.ALIGN_WAIT_MS)), // safety timer
                    outtake.gateOpen(),
                    Commands.waitMs(Outtake.GATE_OPEN_MS),
                    intake.gateClose(),
                    outtake.gateClose(),
                    light.clear());
            activeShot.schedule();
        });
    }

    /**
     * Sends the readouts that the mechanisms and the OpMode have already added to Panels,
     * and to the Driver Station. Call once per loop, at the end of an OpMode's periodic().
     */
    public void sendTelemetry(Telemetry telemetry) {
        panels.update(telemetry);
    }
}

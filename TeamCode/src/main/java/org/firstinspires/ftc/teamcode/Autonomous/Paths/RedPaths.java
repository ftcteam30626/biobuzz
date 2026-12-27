package org.firstinspires.ftc.teamcode.Autonomous.Paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static org.firstinspires.ftc.teamcode.Autonomous.Points.RedPoints.*;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

/*
 * RED ALLIANCE PATHS: how to get from one point to another. Any red auto can use them.
 *
 * Paths are named "fromToTo". To add one: add the points to RedPoints, then one line here.
 *   lineTo(a, b)                       straight line, heading turns from a's to b's
 *   line(a, b) / curve(a, control, b)  followed by .constant(heading) to hold one heading
 */
public class RedPaths {

    // Finish the turn toward the check spot before the end of the path.
    private static final double AUDIENCE_CHECK_HEADING_END_T = 0.85;

    // ---- Audience CELL ----

    public final Path startToAudienceLaunch = lineTo(START, AUDIENCE_LAUNCH);

    public final Path audienceLaunchToGarden =
            curve(AUDIENCE_LAUNCH, GARDEN_CONTROL, GARDEN).constant(GARDEN.heading());

    public final Path gardenToAudienceCheck = line(GARDEN, AUDIENCE_CHECK).heading(
            linearHeading(GARDEN.heading(), AUDIENCE_CHECK.heading(), AUDIENCE_CHECK_HEADING_END_T));

    // ---- No TIP: wall FLOWER ----

    public final Path audienceCheckToWallFlower =
            curve(AUDIENCE_CHECK, WALL_FLOWER_CONTROL, WALL_FLOWER).constant(WALL_FLOWER.heading());

    public final Path wallFlowerToRetryLaunch = lineTo(WALL_FLOWER, RETRY_LAUNCH);

    // ---- Rear CELL ----

    public final Path audienceCheckToRearLaunch =
            curve(AUDIENCE_CHECK, REAR_LAUNCH_CONTROL, REAR_LAUNCH).heading(
                    linearHeading(AUDIENCE_CHECK.heading(), REAR_LAUNCH.heading(), 1.0));

    // Starts facing 90, so turn there first.
    public final Path rearLaunchToRearFlower =
            lineTo(REAR_LAUNCH.withHeading(Math.toRadians(90)), REAR_FLOWER);

    public final Path rearFlowerToRetreat = lineTo(REAR_FLOWER, REAR_FLOWER_RETREAT);

    public final Path retreatToRearLaunch =
            line(REAR_FLOWER_RETREAT, REAR_LAUNCH).constant(REAR_LAUNCH.heading());

    // Starts facing 180, so turn there first.
    public final Path rearLaunchToWallPollen =
            curve(REAR_LAUNCH.withHeading(Math.toRadians(180)), WALL_POLLEN_CONTROL, WALL_POLLEN)
                    .constant(WALL_POLLEN.heading());

    public final Path wallPollenToRearCheck = lineTo(WALL_POLLEN, REAR_CHECK);

    // ---- Helpers ----

    // Straight line, heading turns evenly from the first point's heading to the second's.
    public static Path lineTo(Pose from, Pose to) {
        return line(from, to).heading(linearHeading(from.heading(), to.heading(), 1.0));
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
}

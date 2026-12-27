package org.firstinspires.ftc.teamcode.Autonomous.Points;

import com.pedropathing.math.Pose;

/*
 * RED ALLIANCE POINTS: where things are.
 *
 * Units: inches. Heading is in radians. (0, 0) is the audience-side corner by the red ALLIANCE AREA.
 * Names follow the game manual: the red HIVE has an AUDIENCE CELL (tags 34-37, up at the start of
 * the MATCH) and a REAR CELL (tags 30-33). Change a number here to move a spot.
 */
public final class RedPoints {

    private RedPoints() {}

    // Where the auto starts.
    public static final Pose START = new Pose(55, 8.6, Math.toRadians(90));

    // ---- Audience CELL ----

    // LAUNCH the pre-loaded POLLEN from here.
    public static final Pose AUDIENCE_LAUNCH = new Pose(55, 26, Math.toRadians(90));

    // Smooths the curve into the GARDEN so all 4 POLLEN are picked up.
    public static final Pose GARDEN_CONTROL = new Pose(56.3, 5.7);

    // Intake the 4 GARDEN POLLEN here.
    public static final Pose GARDEN = new Pose(7.6, 8.2, Math.toRadians(180));

    // Look for the AprilTags here to see whether the audience CELL tipped.
    public static final Pose AUDIENCE_CHECK = new Pose(25.6, 23.7, Math.toRadians(60));

    // ---- No TIP: red alliance wall FLOWER ----

    public static final Pose WALL_FLOWER_CONTROL = new Pose(27.1, 50);

    public static final Pose WALL_FLOWER = new Pose(11.7, 47, Math.toRadians(180));

    // LAUNCH from here after the wall FLOWER (placeholder: same spot as REAR_LAUNCH).
    public static final Pose RETRY_LAUNCH = new Pose(39.7, 118.4, Math.toRadians(270));

    // ---- Rear CELL ----

    public static final Pose REAR_LAUNCH_CONTROL = new Pose(20, 122.5);

    public static final Pose REAR_LAUNCH = new Pose(39.7, 118.4, Math.toRadians(300));

    // Intake 4 POLLEN from the rear wall FLOWER here.
    public static final Pose REAR_FLOWER = new Pose(46.8, 129.9, Math.toRadians(90));

    // Back straight out of the rear FLOWER to here.
    public static final Pose REAR_FLOWER_RETREAT = new Pose(46.8, 123.6, Math.toRadians(90));

    public static final Pose WALL_POLLEN_CONTROL = new Pose(40.8, 137.5);

    // POLLEN lined up along the perimeter wall.
    public static final Pose WALL_POLLEN = new Pose(8.5, 133.2, Math.toRadians(180));

    // Look for the AprilTags here to see whether the rear CELL tipped.
    public static final Pose REAR_CHECK = new Pose(39.7, 118.4, Math.toRadians(300));

    // ---- PARK (partially inside the red LOADING ZONE) ----

    public static final Pose PARK_REAR_SIDE = new Pose(11, 119.5, Math.toRadians(270));

    public static final Pose PARK_AUDIENCE_SIDE = new Pose(11, 95.5, Math.toRadians(270));
}

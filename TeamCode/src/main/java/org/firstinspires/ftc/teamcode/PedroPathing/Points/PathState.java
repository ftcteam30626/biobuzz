package org.firstinspires.ftc.teamcode.PedroPathing.Points;

// Every step of the red auto, in order. The current one shows as "Path state" in telemetry.
public enum PathState {
    // Garden hive
    START, // Begin the drive to the garden hive shoot spot
    DRIVE_TO_GARDEN_SHOOT, // On arrival: shoot
    GARDEN_SHOOTING, // Wait for the shot, then drive to the garden
    DRIVE_TO_GARDEN,
    GARDEN_COLLECT, // Wait in the garden, then drive to the recheck spot
    DRIVE_TO_GARDEN_RECHECK,
    GARDEN_HIVE_CHECK, // Tipped -> flower hive, standing -> retry

    // Hive 1 retry
    RETRY_SHOOT, // Shoot at hive 1 again
    RETRY_SHOOTING, // Wait for the shot, then drive to the garden flower
    DRIVE_TO_GARDEN_FLOWER,
    GARDEN_FLOWER_COLLECT, // Wait at the flower, then drive to the new shooting position
    DRIVE_TO_NEW_SHOOT, // On arrival: shoot
    NEW_SHOOT_SHOOTING, // Wait for the shot, then park south

    // Flower hive
    START_FLOWER_HIVE, // Begin the drive to the flower hive shoot spot
    DRIVE_TO_FLOWER_HIVE,
    FLOWER_HIVE_PAUSE, // Wait, then turn to 90
    TURN_TO_HIVE_FLOWER,
    DRIVE_TO_HIVE_FLOWER,
    HIVE_FLOWER_COLLECT, // Wait at the flower, then retreat
    RETREAT_FROM_HIVE_FLOWER,
    DRIVE_BACK_TO_FLOWER_HIVE, // On arrival: turn to 270
    TURN_TO_FLOWER_HIVE, // When turned: shoot
    FLOWER_HIVE_SHOOTING, // Wait for the shot, then turn to 180
    TURN_TO_FENCE_POLLEN,

    // Fence pollen, then flower hive recheck
    DRIVE_TO_FENCE_POLLEN,
    FENCE_POLLEN_COLLECT, // Wait at the fence, then drive to the recheck spot
    DRIVE_TO_FLOWER_RECHECK,
    FLOWER_RECHECK_PAUSE, // Wait, then start the hive check

    // Final hive check
    FLOWER_HIVE_CHECK, // Tipped -> park north, standing -> shoot
    FLOWER_RECHECK_SHOOTING, // Wait for the shot, then park north

    // End
    DONE // Final path (parking) may still be finishing; no more steps
}

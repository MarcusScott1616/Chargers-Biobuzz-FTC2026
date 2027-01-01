package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.TurretCode.TagClusters;

/*
 * Husky Tag Test - hardware setup check for both HuskyLenses.
 *
 * Shows EVERY block each camera sees, with its tag ID, so you can confirm which AprilTags
 * the HuskyLens can track. Point a camera at a tag and check that its ID shows up here.
 *
 * Hardware names (must match the Driver Station robot configuration):
 *   "stationaryHusky" - fixed HuskyLens (distance to the HIVE)
 *   "turretHusky"     - HuskyLens on the turret (aiming)
 */
@Disabled
@TeleOp(name = "Husky Tag Test", group = "Turret")
public class HuskyTest extends OpMode {

    private TagCamera stationary, turret;

    @Override
    public void init() {
        try {
            stationary = TagCamera.init(hardwareMap, "stationaryHusky");
        } catch (Exception e) {
            telemetry.addLine("Notice: 'stationaryHusky' not found (only turretHusky active).");
        }
        try {
            turret = TagCamera.init(hardwareMap, "turretHusky");
        } catch (Exception e) {
            telemetry.addLine("WARNING: 'turretHusky' not found!");
        }

        telemetry.addLine("Husky Tag Test ready. Press PLAY.");
    }

    @Override
    public void loop() {
        if (stationary != null) {
            stationary.update();
            listCamera("STATIONARY", stationary);
        } else {
            telemetry.addLine("STATIONARY: Not connected");
        }

        if (turret != null) {
            turret.update();
            listCamera("TURRET", turret);
        } else {
            telemetry.addLine("TURRET: Not connected");
        }
        telemetry.update();
    }

    /** Print every block this camera sees: tag ID, angles from center, and size in pixels. */
    private void listCamera(String name, TagCamera camera) {
        HuskyLens.Block[] blocks = camera.getBlocks();
        telemetry.addLine(name + ": " + blocks.length + " seen");

        // Which cluster (blue 1, blue 2, red 1, red 2) is in view, based on TagClusters.CLUSTERS.
        TagClusters.Result cluster = TagClusters.identify(blocks);
        if (cluster.name == null) {
            telemetry.addLine("  Cluster: none");
        } else {
            telemetry.addLine(String.format("  Cluster: %s (%d of %d tags, %d%%)",
                    cluster.name, cluster.tagsFound, cluster.tagsInCluster, cluster.percentFound()));
        }

        for (HuskyLens.Block b : blocks) {
            telemetry.addLine(String.format("  ID %d   tx %+.1f   ty %+.1f   %dx%d px",
                    b.id,
                    (b.x - TagCamera.CENTER_X) * TagCamera.DEG_PER_PIXEL_X,
                    (TagCamera.CENTER_Y - b.y) * TagCamera.DEG_PER_PIXEL_Y,
                    b.width, b.height));
        }
    }
}

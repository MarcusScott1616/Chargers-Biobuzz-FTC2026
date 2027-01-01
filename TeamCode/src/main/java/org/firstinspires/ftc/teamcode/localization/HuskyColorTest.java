package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Husky Color Test - Diagnostic OpMode for ground color detection.
 *
 * Tests color detection using the standardized HuskyLens Color Recognition IDs:
 *   ID 1 = Yellow / Pollen
 *   ID 2 = Red Nectar
 *   ID 3 = Blue Nectar
 *
 * HARDWARE CONFIGURATION:
 *   Ensure the camera name in your Robot Configuration matches CAMERA_CONFIG_NAME below.
 *   Default: "groundHusky" (or change to "stationaryHusky" if reusing that camera).
 *
 * CONTROLS & DISPLAY:
 *   - Before PLAY (init_loop) or during PLAY:
 *       D-Pad Up   / X = Select BLUE Nectar (ID 3)
 *       D-Pad Down / A = Select RED Nectar  (ID 2)
 *   - Displays all detected color blocks on telemetry with their ID, bounding box, area,
 *     and angular offset (txDeg, tyDeg).
 *   - Shows the prioritized target (Alliance Nectar if visible, else Pollen).
 */
@Disabled
@TeleOp(name = "Husky Color Test", group = "Vision")
public class HuskyColorTest extends OpMode {

    // Set to your camera's hardware configuration name
    public static final String CAMERA_CONFIG_NAME = "groundHusky";

    // Standardized color ID assignments (must match physical HuskyLens Color Recognition training)
    public static final int POLLEN_ID = 1;
    public static final int REDNECTAR_ID = 2;
    public static final int BLUENECTAR_ID = 3;

    // Default to Blue Nectar until the driver picks Red or Blue
    public int ALLIANCENECTAR_ID = BLUENECTAR_ID;
    private HuskyColorCamera colorCamera;
    private boolean cameraOk = false;

    @Override
    public void init() {
        try {
            colorCamera = HuskyColorCamera.init(hardwareMap, CAMERA_CONFIG_NAME);
            cameraOk = true;
            telemetry.addLine("HuskyLens Color Camera initialized successfully!");
        } catch (Exception e) {
            cameraOk = false;
            telemetry.addData("ERROR", e.getMessage());
            telemetry.addLine("Check that '" + CAMERA_CONFIG_NAME + "' is plugged into an I2C port");
            telemetry.addLine("and configured in the Robot Controller configuration.");
        }

        telemetry.addLine("Select alliance: D-Pad Up / X = BLUE (ID 3) | D-Pad Down / A = RED (ID 2)");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        updateAllianceSelection();

        telemetry.addData("Camera", cameraOk ? "READY (" + CAMERA_CONFIG_NAME + ")" : "NOT FOUND");
        telemetry.addData("Target Alliance", allianceLabel());
        telemetry.addLine("D-Pad Up / X = BLUE (ID 3) | D-Pad Down / A = RED (ID 2)");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (!cameraOk) {
            telemetry.addLine("Camera not available. Restart OpMode after fixing wiring/config.");
            telemetry.update();
            return;
        }

        updateAllianceSelection();
        colorCamera.update();

        telemetry.addLine("=== HUSKYLENS COLOR DETECTION ===");
        telemetry.addData("Target Alliance", allianceLabel());
        telemetry.addData("Total Blobs Seen", colorCamera.getTargetCount());

        // Prioritized target check (Alliance Nectar takes priority over Pollen)
        HuskyColorCamera.ColorTarget bestTarget = colorCamera.getPrioritizedTarget(ALLIANCENECTAR_ID, POLLEN_ID);
        if (bestTarget != null) {
            String name = (bestTarget.id == ALLIANCENECTAR_ID) ? "NECTAR (PRIORITY)" : "POLLEN";
            telemetry.addLine(String.format("--> LOCKED ON: %s <--", name));
            telemetry.addData("  Error tx", String.format("%+.1f° (%s)",
                    bestTarget.txDeg, bestTarget.txDeg > 0 ? "RIGHT" : "LEFT"));
            telemetry.addData("  Error ty", String.format("%+.1f° (%s)",
                    bestTarget.tyDeg, bestTarget.tyDeg > 0 ? "FARTHER" : "CLOSER"));
            telemetry.addData("  Size Area", "%d px (%dx%d)", bestTarget.area, bestTarget.width, bestTarget.height);
        } else {
            telemetry.addLine("--> LOCKED ON: None (searching...)");
        }

        telemetry.addLine("--- ALL VISIBLE TARGETS ---");
        for (HuskyColorCamera.ColorTarget target : colorCamera.getAllTargets()) {
            String label = labelForColorId(target.id);
            telemetry.addLine(String.format("  [%s] tx:%+.1f° ty:%+.1f° area:%d",
                    label, target.txDeg, target.tyDeg, target.area));
        }

        telemetry.update();
    }

    private void updateAllianceSelection() {
        if (gamepad1.dpad_up || gamepad1.x) {
            ALLIANCENECTAR_ID = BLUENECTAR_ID;
        } else if (gamepad1.dpad_down || gamepad1.a) {
            ALLIANCENECTAR_ID = REDNECTAR_ID;
        }
    }

    private String allianceLabel() {
        return (ALLIANCENECTAR_ID == REDNECTAR_ID)
                ? "RED (ID " + REDNECTAR_ID + ")"
                : "BLUE (ID " + BLUENECTAR_ID + ")";
    }

    private String labelForColorId(int id) {
        if (id == POLLEN_ID) return "Pollen (ID 1)";
        if (id == REDNECTAR_ID) return "Red Nectar (ID 2)";
        if (id == BLUENECTAR_ID) return "Blue Nectar (ID 3)";
        return "ID " + id;
    }
}

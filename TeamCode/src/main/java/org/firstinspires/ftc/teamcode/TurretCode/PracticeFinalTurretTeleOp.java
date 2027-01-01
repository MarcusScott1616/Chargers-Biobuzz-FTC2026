package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;

/**
 * PracticeFinalTurretTeleOp - Off-field / shop-floor practice version of FinalTurretTeleOp
 * (Polltheen-only: Nectar turret hardware is disabled until installed).
 *
 * Place the robot directly facing your chosen Hive, 30 inches from the Hive target coordinates,
 * and press PLAY (no Auto run or field start tile needed):
 *   - Pinpoint starts at (targetX, targetY - 30", 90°), so distance = 30.0" and turret angle = 0°
 *   - Left stick forward drives straight toward the Hive (+Y, 90° field heading)
 *   - Saved Autonomous poses and turret zeros are ignored so garage runs always start fresh
 *
 * Pre-PLAY controls (init_loop):
 *   - X / A            : Select BLUE or RED alliance (default BLUE)
 *   - D-Pad Up / Down  : Select Target Hive 1 or 2 (default HIVE 1)
 *   - B                : Toggle Pollen turret physical start (-90° tucked left vs 0° straight ahead)
 */
@Disabled
@TeleOp(name = "Practice Final Turret TeleOp", group = "Turret")
public class PracticeFinalTurretTeleOp extends FinalTurretTeleOp {

    // Practice start offset directly in front of the selected Hive (inches, robot center to target)
    public static final double PRACTICE_DISTANCE_IN = 30.0;

    private boolean startTurretsTuckedRight = true;
    private boolean lastInitB = false;

    @Override
    protected boolean hasNectarTurret() {
        return false;
    }

    @Override
    protected boolean isAutoHiveDefaultEnabled() {
        return false; // Practice stays targeted at whichever Hive the stand-in pose was placed in front of
    }

    @Override
    public void init() {
        super.init();
        PinpointOdometry.clearSavedFieldPose();
        Turret.clearSavedTurretZeros();
        lastInitB = gamepad1.b;
        applyPracticeTurretConfig(false);
        telemetry.addLine("PRACTICE: Place 30\" in front of Hive, facing it. X=BLUE A=RED DPad=Hive B=-90/0");
    }

    @Override
    protected void handleInitBAction() {
        boolean bPressed = gamepad1.b && !lastInitB;
        lastInitB = gamepad1.b;
        if (bPressed) {
            startTurretsTuckedRight = !startTurretsTuckedRight;
            PinpointOdometry.clearSavedFieldPose();
            Turret.clearSavedTurretZeros();
            TwoZoneSwerveDrive.clearSavedPodZeros();
            applyPracticeTurretConfig(true);
        }
    }

    @Override
    protected String getTurretZeroStatus() {
        String mode = startTurretsTuckedRight ? "TUCKED +90°" : "STRAIGHT 0°";
        return String.format(java.util.Locale.US, "%s [B=Toggle] (P:%.0f°)",
                mode, pollen.getMeasuredTurretDeg());
    }

    @Override
    protected double getFieldForwardHeadingDeg() {
        return 90.0; // Practice places robot facing Hive (+Y = 90 deg)
    }

    @Override
    protected String getStartPoseDescription(String activeAlliance) {
        return PinpointOdometry.describePracticeFacingHiveStartPose(
                activeAlliance, targetHiveNumber, PRACTICE_DISTANCE_IN);
    }

    @Override
    protected void applyStartPoseOnPlay() {
        PinpointOdometry.clearSavedFieldPose();
        if (odometry != null) {
            odometry.applyPracticeFacingHiveStartPose(
                    alliance, targetHiveNumber, PRACTICE_DISTANCE_IN, initTimer.seconds());
        }
    }

    @Override
    protected void initTurretStartZeros() {
        Turret.clearSavedTurretZeros();
        applyPracticeTurretConfig(true);
    }

    private void applyPracticeTurretConfig(boolean resetNow) {
        double startDeg = startTurretsTuckedRight ? 90.0 : 0.0;
        pollen.turretStartAngleDeg = startDeg;
        pollen.deployToCenterOnStart = startTurretsTuckedRight;
        if (resetNow) {
            pollen.resetTurretAtStartAngle(false);
        }
    }
}

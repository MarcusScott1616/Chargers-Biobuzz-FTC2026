package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.localization.FieldConstants;

/**
 * AutoFinalTelop - Auto-aim / Auto-shoot version of {@link FinalStationaryNectarTeleOp}
 * with a competition-tunable left/right Hive angle trim (80° / 100°).
 *
 * <p>Why 80° / 100° instead of straight 90°:
 * Straight-on shots risk bouncing back out of the Hive, while angled side-entry shots sink more
 * reliably. When Pinpoint knows which side of the target Hive the robot is on, Nectar's stationary
 * chassis target angle shifts from 90° to {@link #HIVE_LEFT_SIDE_ANGLE_DEG} (80°) or
 * {@link #HIVE_RIGHT_SIDE_ANGLE_DEG} (100°), while Auto-Align (RT / A) and Auto-Shoot (X) wait
 * until the trimmed chassis angle is locked before feeding.
 *
 * <p>Quick field tuning at competition:
 * <ul>
 *   <li>If 80° and 100° trim the opposite direction you want, swap
 *       {@link #HIVE_LEFT_SIDE_ANGLE_DEG} and {@link #HIVE_RIGHT_SIDE_ANGLE_DEG}.</li>
 *   <li>Adjust {@link #CENTER_STRAIGHT_BAND_IN} to widen or narrow the 90° dead-band straight in
 *       front of the Hive.</li>
 * </ul>
 */
@Disabled
@TeleOp(name = "AutoFinalTelop", group = "Turret")
public class AutoFinalTelop extends FinalStationaryNectarTeleOp {

    public static final double NEUTRAL_ANGLE_DEG = 90.0;

    /** Tunable stationary Nectar target angle (deg, + = right) when on the left side of the Hive. */
    public static double HIVE_LEFT_SIDE_ANGLE_DEG = 80.0;

    /** Tunable stationary Nectar target angle (deg, + = right) when on the right side of the Hive. */
    public static double HIVE_RIGHT_SIDE_ANGLE_DEG = 100.0;

    /** Half-width (inches) around target Y where Nectar holds neutral 90 deg before switching 80/100. */
    public static double CENTER_STRAIGHT_BAND_IN = 4.0;

    /**
     * Axis used to determine Left vs Right of the target Hive:
     *   true  (default): compares field Y vs TargetY (side-to-side along the corridor).
     *   false           : compares field X vs TargetX (alliance depth).
     */
    public static boolean USE_DRIVER_LEFT_RIGHT_Y_AXIS = true;

    private double currentTrimAngleDeg = NEUTRAL_ANGLE_DEG;

    @Override
    protected boolean readShooterToggleRaw() {
        return gamepad1.right_bumper;
    }

    @Override
    protected boolean isFireTriggerHeld() {
        return gamepad1.right_trigger > 0.3f;
    }

    @Override
    protected boolean isForceFeedHeld() {
        return false;
    }

    @Override
    protected String getShooterControlTag() {
        return "RB";
    }

    @Override
    protected boolean isAutoShootDefaultEnabled() {
        return true;
    }

    @Override
    protected boolean isAutoAlignOnTrigger() {
        return true;
    }

    @Override
    protected boolean isNectarAimGateRequired(boolean triggerPressed, boolean autoShootActive) {
        return true;
    }

    @Override
    protected void onPlayStart() {
        super.onPlayStart();
        currentTrimAngleDeg = NEUTRAL_ANGLE_DEG;
        if (hasNectarTurret()) {
            nectar.setStationaryTargetAngleDeg(NEUTRAL_ANGLE_DEG);
        }
    }

    @Override
    protected void updateTurrets() {
        double trimDeg = NEUTRAL_ANGLE_DEG;
        if (odometry != null && odometry.isPoseValid()) {
            trimDeg = computeTargetTrimAngleDeg(
                    alliance,
                    odometry.getX(),
                    odometry.getY(),
                    odometry.getTargetX(),
                    odometry.getTargetY());
        }
        if (Math.abs(trimDeg - currentTrimAngleDeg) > 1e-6) {
            currentTrimAngleDeg = trimDeg;
            alignController.reset();
        }
        if (hasNectarTurret()) {
            nectar.setStationaryTargetAngleDeg(trimDeg);
        }
        super.updateTurrets();
    }

    @Override
    protected void appendExtraTelemetry() {
        super.appendExtraTelemetry();
        String sideLabel = getTrimSideLabel(currentTrimAngleDeg);
        String source = (odometry != null && odometry.isPoseValid()) ? "Pinpoint Side" : "Default Center";
        telemetry.addData("Auto Trim (80/100)", "%s %.0f° (%s)",
                sideLabel, currentTrimAngleDeg, source);
    }

    /**
     * Computes Nectar's trimmed target angle ({@link #HIVE_LEFT_SIDE_ANGLE_DEG},
     * {@link #HIVE_RIGHT_SIDE_ANGLE_DEG}, or {@link #NEUTRAL_ANGLE_DEG}) from the robot's field
     * position relative to the target Hive.
     */
    public static double computeTargetTrimAngleDeg(String alliance,
                                                   double robotX, double robotY,
                                                   double targetX, double targetY) {
        if (!Double.isFinite(robotX) || !Double.isFinite(robotY)
                || !Double.isFinite(targetX) || !Double.isFinite(targetY)) {
            return NEUTRAL_ANGLE_DEG;
        }
        boolean blue = FieldConstants.isBlue(alliance);
        double delta = USE_DRIVER_LEFT_RIGHT_Y_AXIS ? (robotY - targetY) : (robotX - targetX);
        double driverLeftOffset = blue ? -delta : delta;
        double band = Math.max(0.0, CENTER_STRAIGHT_BAND_IN);
        if (driverLeftOffset > band) {
            return HIVE_LEFT_SIDE_ANGLE_DEG;
        }
        if (driverLeftOffset < -band) {
            return HIVE_RIGHT_SIDE_ANGLE_DEG;
        }
        return NEUTRAL_ANGLE_DEG;
    }

    private static String getTrimSideLabel(double trimDeg) {
        if (Math.abs(trimDeg - HIVE_LEFT_SIDE_ANGLE_DEG) < 0.05) {
            return "LEFT";
        }
        if (Math.abs(trimDeg - HIVE_RIGHT_SIDE_ANGLE_DEG) < 0.05) {
            return "RIGHT";
        }
        return "CENTER";
    }
}

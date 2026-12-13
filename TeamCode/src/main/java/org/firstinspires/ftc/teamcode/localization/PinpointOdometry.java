package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * PinpointOdometry - wraps the goBILDA Pinpoint Odometry Computer (or an external field pose
 * source such as Pedro Follower in Autonomous) to provide field-centric robot coordinates
 * (X, Y, Heading), smoothed field velocity, and lead-compensated distance/turret aiming.
 */
public class PinpointOdometry {

    private static final double MIN_VEL_DT_SEC = 0.004;
    private static final double MAX_VEL_DT_SEC = 0.25;
    private static final double MAX_VALID_SPEED_IN_PER_SEC = 200.0;
    private static final double VELOCITY_EMA_ALPHA = 0.35;
    private static final double MIN_LEAD_SPEED_IN_PER_SEC = 2.0;

    private final GoBildaPinpointDriver pinpoint;
    private boolean lastUpdateOk = true;

    // Optional external pose source (e.g. Pedro Follower in Auto) when pinpoint == null
    private double extXIn = 0.0;
    private double extYIn = 0.0;
    private double extHeadingDeg = 0.0;
    private boolean extPoseValid = false;

    // Smoothed field-centric velocity tracking (inches/sec)
    private long lastVelTimeNs = 0L;
    private boolean hasLastVelPose = false;
    private double lastVelXIn = 0.0;
    private double lastVelYIn = 0.0;
    private double velXInPerSec = 0.0;
    private double velYInPerSec = 0.0;

    // Shared Auto -> TeleOp pose handoff (in inches and degrees, matching Pedro field frame)
    private static boolean hasSavedAutoPose = false;
    private static double savedXInches = 0.0;
    private static double savedYInches = 0.0;
    private static double savedHeadingDeg = 0.0;

    // Field Landmark coordinates (in inches, on the 144" x 144" FTC field).
    // Hive 1 = near/downfield (starts UP); Hive 2 = far/upfield (starts DOWN).
    public static double RED_HIVE_1_X = 45.0, RED_HIVE_1_Y = 43.0;
    public static double RED_HIVE_2_X = 45.0, RED_HIVE_2_Y = 89.0;
    public static double BLUE_HIVE_1_X = 96.5, BLUE_HIVE_1_Y = 43.0;
    public static double BLUE_HIVE_2_X = 96.5, BLUE_HIVE_2_Y = 89.0;

    // Default alliance start-tile poses when TeleOp starts standalone (without Auto beforehand)
    public static final double BLUE_START_X_IN = 89.185, BLUE_START_Y_IN = 14.518, BLUE_START_HEADING_DEG = 90.0;
    public static final double RED_START_X_IN  = 54.815, RED_START_Y_IN  = 14.518, RED_START_HEADING_DEG  = 90.0;

    private double currentTargetX = RED_HIVE_1_X;
    private double currentTargetY = RED_HIVE_1_Y;

    public PinpointOdometry(GoBildaPinpointDriver pinpoint) {
        this.pinpoint = pinpoint;
    }

    /**
     * Creates a PinpointOdometry instance driven by external pose updates (e.g. Pedro Follower
     * in Autonomous) without owning or resetting the I2C Pinpoint driver.
     */
    public static PinpointOdometry forExternalPose() {
        return new PinpointOdometry(null);
    }

    /**
     * Initializes the Pinpoint driver using pod offsets and configuration from Constants.java.
     */
    public static PinpointOdometry init(HardwareMap hardwareMap, String deviceName) {
        GoBildaPinpointDriver driver = hardwareMap.get(GoBildaPinpointDriver.class, deviceName);
        driver.setOffsets(Constants.xOffset, Constants.yOffset, DistanceUnit.MM);
        driver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        driver.setEncoderDirections(Constants.xPodDirection, Constants.yPodDirection);
        driver.resetPosAndIMU();
        return new PinpointOdometry(driver);
    }

    /**
     * Safely attempts to initialize Pinpoint; returns null if the device is missing or fails.
     */
    public static PinpointOdometry tryInit(HardwareMap hardwareMap, String deviceName) {
        try {
            if (hardwareMap.tryGet(GoBildaPinpointDriver.class, deviceName) == null) {
                return null;
            }
            return init(hardwareMap, deviceName);
        } catch (Exception ignored) {
            return null;
        }
    }

    /** Call once per loop to read fresh sensor data from the Pinpoint computer. */
    public void update() {
        if (pinpoint == null) {
            return;
        }
        try {
            pinpoint.update();
            double x = getX();
            double y = getY();
            double h = getHeadingDeg();
            lastUpdateOk = Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
            if (lastUpdateOk) {
                updateVelocitySample(x, y);
            } else {
                resetVelocityTracking();
            }
        } catch (Exception e) {
            lastUpdateOk = false;
            resetVelocityTracking();
        }
    }

    /** Feeds an external field pose (e.g. from Pedro Follower in Auto) and updates velocity. */
    public void updateExternalPose(double xInches, double yInches, double headingDeg) {
        if (Double.isFinite(xInches) && Double.isFinite(yInches) && Double.isFinite(headingDeg)) {
            extXIn = xInches;
            extYIn = yInches;
            extHeadingDeg = normalizeDegrees(headingDeg);
            extPoseValid = true;
            lastUpdateOk = true;
            updateVelocitySample(extXIn, extYIn);
        } else {
            extPoseValid = false;
            lastUpdateOk = false;
            resetVelocityTracking();
        }
    }

    /** True when the latest reading succeeded and returned finite field coordinates. */
    public boolean isPoseValid() {
        try {
            if (pinpoint == null) {
                return lastUpdateOk && extPoseValid
                        && Double.isFinite(extXIn)
                        && Double.isFinite(extYIn)
                        && Double.isFinite(extHeadingDeg);
            }
            return lastUpdateOk
                    && Double.isFinite(getX())
                    && Double.isFinite(getY())
                    && Double.isFinite(getHeadingDeg());
        } catch (Exception e) {
            return false;
        }
    }

    private void updateVelocitySample(double xIn, double yIn) {
        long nowNs = System.nanoTime();
        if (!hasLastVelPose) {
            lastVelXIn = xIn;
            lastVelYIn = yIn;
            lastVelTimeNs = nowNs;
            hasLastVelPose = true;
            return;
        }
        double dt = (nowNs - lastVelTimeNs) * 1e-9;
        if (dt < MIN_VEL_DT_SEC) {
            return;
        }
        if (dt > MAX_VEL_DT_SEC) {
            lastVelXIn = xIn;
            lastVelYIn = yIn;
            lastVelTimeNs = nowNs;
            velXInPerSec = 0.0;
            velYInPerSec = 0.0;
            return;
        }
        double rawVx = (xIn - lastVelXIn) / dt;
        double rawVy = (yIn - lastVelYIn) / dt;
        lastVelXIn = xIn;
        lastVelYIn = yIn;
        lastVelTimeNs = nowNs;

        if (!Double.isFinite(rawVx) || !Double.isFinite(rawVy)
                || Math.hypot(rawVx, rawVy) > MAX_VALID_SPEED_IN_PER_SEC) {
            velXInPerSec = 0.0;
            velYInPerSec = 0.0;
            return;
        }
        velXInPerSec += VELOCITY_EMA_ALPHA * (rawVx - velXInPerSec);
        velYInPerSec += VELOCITY_EMA_ALPHA * (rawVy - velYInPerSec);
    }

    /** Clears velocity estimation state (call on pose reset / teleport). */
    public void resetVelocityTracking() {
        hasLastVelPose = false;
        lastVelTimeNs = 0L;
        velXInPerSec = 0.0;
        velYInPerSec = 0.0;
    }

    /** Field-centric robot X velocity in inches/sec. */
    public double getVelXInPerSec() { return velXInPerSec; }

    /** Field-centric robot Y velocity in inches/sec. */
    public double getVelYInPerSec() { return velYInPerSec; }

    /** Robot translational ground speed in inches/sec. */
    public double getSpeedInPerSec() { return Math.hypot(velXInPerSec, velYInPerSec); }

    /** Instantaneous X velocity from Pinpoint hardware in inches/sec (falls back to tracked velX). */
    public double getHardwareVelXInPerSec() {
        if (pinpoint != null) {
            try {
                double v = pinpoint.getVelX(DistanceUnit.INCH);
                if (Double.isFinite(v)) {
                    return v;
                }
            } catch (Exception ignored) {}
        }
        return velXInPerSec;
    }

    /** Instantaneous Y velocity from Pinpoint hardware in inches/sec (falls back to tracked velY). */
    public double getHardwareVelYInPerSec() {
        if (pinpoint != null) {
            try {
                double v = pinpoint.getVelY(DistanceUnit.INCH);
                if (Double.isFinite(v)) {
                    return v;
                }
            } catch (Exception ignored) {}
        }
        return velYInPerSec;
    }

    /** Instantaneous ground speed from Pinpoint hardware in inches/sec. */
    public double getHardwareSpeedInPerSec() {
        return Math.hypot(getHardwareVelXInPerSec(), getHardwareVelYInPerSec());
    }

    /** Saves the current field pose (e.g., at the end of Autonomous) for TeleOp handoff. */
    public static void saveFieldPose(double xInches, double yInches, double headingDeg) {
        if (Double.isFinite(xInches) && Double.isFinite(yInches) && Double.isFinite(headingDeg)) {
            savedXInches = xInches;
            savedYInches = yInches;
            savedHeadingDeg = normalizeDegrees(headingDeg);
            hasSavedAutoPose = true;
        }
    }

    public static boolean hasSavedFieldPose() {
        return hasSavedAutoPose;
    }

    public static double getSavedXInches() { return savedXInches; }
    public static double getSavedYInches() { return savedYInches; }
    public static double getSavedHeadingDeg() { return savedHeadingDeg; }

    public static void clearSavedFieldPose() {
        hasSavedAutoPose = false;
    }

    /** Applies the saved Auto field pose to this Pinpoint instance if one was recorded. */
    public boolean applySavedFieldPose() {
        if (!hasSavedAutoPose) return false;
        setPose(savedXInches, savedYInches, savedHeadingDeg);
        return true;
    }

    /** Returns a human-readable label for the TeleOp start pose that will be applied on Play. */
    public static String describeStartPose(String alliance) {
        if (hasSavedAutoPose) {
            return String.format("AUTO END (%.1f, %.1f, %.0f°) [B=Start Tile]",
                    savedXInches, savedYInches, savedHeadingDeg);
        }
        if ("red".equalsIgnoreCase(alliance)) {
            return String.format("RED START TILE (%.1f, %.1f, %.0f°)",
                    RED_START_X_IN, RED_START_Y_IN, RED_START_HEADING_DEG);
        }
        return String.format("BLUE START TILE (%.1f, %.1f, %.0f°)",
                BLUE_START_X_IN, BLUE_START_Y_IN, BLUE_START_HEADING_DEG);
    }

    private static void waitForCalibration(double elapsedSinceInitSec) {
        while (elapsedSinceInitSec < 0.30) {
            try {
                Thread.sleep(20);
                elapsedSinceInitSec += 0.02;
            } catch (InterruptedException ignored) {
                break;
            }
        }
    }

    /** Returns a human-readable label for a practice pose directly facing the chosen Hive. */
    public static String describePracticeFacingHiveStartPose(String alliance, int hiveNumber, double distanceIn) {
        double[] pose = computeFacingHiveStartPose(alliance, hiveNumber, distanceIn);
        return String.format(java.util.Locale.US, "FACING HIVE %d @ %.0f\" (%.1f, %.1f, %.0f°)",
                hiveNumber == 2 ? 2 : 1, distanceIn, pose[0], pose[1], pose[2]);
    }

    /**
     * Waits briefly if needed for Pinpoint's ~250ms resetPosAndIMU() calibration to finish,
     * then configures start pose, target Hive, and refreshes Pinpoint.
     */
    public void applyTeleOpStartPose(String alliance, int hiveNumber, double elapsedSinceInitSec) {
        waitForCalibration(elapsedSinceInitSec);
        applyTeleOpStartPose(alliance, hiveNumber);
    }

    /**
     * Configures start pose (saved Auto pose if present, otherwise the alliance start tile),
     * sets the target Hive, and refreshes Pinpoint.
     */
    public void applyTeleOpStartPose(String alliance, int hiveNumber) {
        if (!applySavedFieldPose()) {
            if ("red".equalsIgnoreCase(alliance)) {
                setPose(RED_START_X_IN, RED_START_Y_IN, RED_START_HEADING_DEG);
            } else {
                setPose(BLUE_START_X_IN, BLUE_START_Y_IN, BLUE_START_HEADING_DEG);
            }
        }
        setTargetByAlliance(alliance, hiveNumber);
        update();
    }

    /**
     * Computes {xInches, yInches, headingDeg} directly facing the chosen Hive straight ahead (+Y)
     * at {@code distanceIn} inches from the target coordinates.
     */
    public static double[] computeFacingHiveStartPose(String alliance, int hiveNumber, double distanceIn) {
        double targetX = getHiveX(alliance, hiveNumber);
        double targetY = getHiveY(alliance, hiveNumber);
        double clampedDist = Double.isFinite(distanceIn) && distanceIn >= 0.0 ? distanceIn : 0.0;
        return new double[]{targetX, targetY - clampedDist, 90.0};
    }

    /**
     * Waits for Pinpoint calibration if needed, applies a custom field pose,
     * selects the target Hive, and refreshes Pinpoint.
     */
    public void applyCustomStartPose(String alliance, int hiveNumber,
                                     double xInches, double yInches, double headingDeg,
                                     double elapsedSinceInitSec) {
        waitForCalibration(elapsedSinceInitSec);
        applyCustomStartPose(alliance, hiveNumber, xInches, yInches, headingDeg);
    }

    /**
     * Applies a custom field pose, selects the target Hive, and refreshes Pinpoint.
     */
    public void applyCustomStartPose(String alliance, int hiveNumber,
                                     double xInches, double yInches, double headingDeg) {
        setPose(xInches, yInches, headingDeg);
        setTargetByAlliance(alliance, hiveNumber);
        update();
    }

    /**
     * Configures Pinpoint to start directly facing the chosen Hive (heading = 90 deg, turret 0 deg)
     * at {@code distanceIn} inches from the target coordinates.
     */
    public void applyPracticeFacingHiveStartPose(String alliance, int hiveNumber,
                                                 double distanceIn, double elapsedSinceInitSec) {
        double[] pose = computeFacingHiveStartPose(alliance, hiveNumber, distanceIn);
        applyCustomStartPose(alliance, hiveNumber, pose[0], pose[1], pose[2], elapsedSinceInitSec);
    }

    /** Returns robot field X in inches. */
    public double getX() {
        return pinpoint != null ? pinpoint.getPosX(DistanceUnit.INCH) : extXIn;
    }

    /** Returns robot field Y in inches. */
    public double getY() {
        return pinpoint != null ? pinpoint.getPosY(DistanceUnit.INCH) : extYIn;
    }

    /** Returns robot heading in degrees [-180, 180]. */
    public double getHeadingDeg() {
        return pinpoint != null ? pinpoint.getHeading(AngleUnit.DEGREES) : extHeadingDeg;
    }

    /** Returns robot heading in radians [-PI, PI]. */
    public double getHeadingRad() {
        return pinpoint != null ? pinpoint.getHeading(AngleUnit.RADIANS) : Math.toRadians(extHeadingDeg);
    }

    public Pose2D getPose() {
        return pinpoint != null ? pinpoint.getPosition() : null;
    }

    public void setPose(Pose2D pose) {
        if (pinpoint != null) {
            pinpoint.setPosition(pose);
        }
        resetVelocityTracking();
    }

    public void setPose(double xInches, double yInches, double headingDeg) {
        if (pinpoint != null) {
            pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xInches, yInches, AngleUnit.DEGREES, headingDeg));
        } else {
            extXIn = xInches;
            extYIn = yInches;
            extHeadingDeg = normalizeDegrees(headingDeg);
            extPoseValid = true;
            lastUpdateOk = true;
        }
        resetVelocityTracking();
    }

    public void reset() {
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU();
        }
        resetVelocityTracking();
    }

    /** Set the field coordinates of the current target (e.g. Hive). */
    public void setTarget(double xInches, double yInches) {
        this.currentTargetX = xInches;
        this.currentTargetY = yInches;
    }

    public double getTargetX() { return currentTargetX; }
    public double getTargetY() { return currentTargetY; }

    /** Returns the target Hive field X coordinate in inches. */
    public static double getHiveX(String alliance, int hiveNumber) {
        if ("red".equalsIgnoreCase(alliance)) {
            return (hiveNumber == 2) ? RED_HIVE_2_X : RED_HIVE_1_X;
        }
        return (hiveNumber == 2) ? BLUE_HIVE_2_X : BLUE_HIVE_1_X;
    }

    /** Returns the target Hive field Y coordinate in inches. */
    public static double getHiveY(String alliance, int hiveNumber) {
        if ("red".equalsIgnoreCase(alliance)) {
            return (hiveNumber == 2) ? RED_HIVE_2_Y : RED_HIVE_1_Y;
        }
        return (hiveNumber == 2) ? BLUE_HIVE_2_Y : BLUE_HIVE_1_Y;
    }

    /** Select target Hive based on alliance and hive index. */
    public void setTargetByAlliance(String alliance, int hiveNumber) {
        setTarget(getHiveX(alliance, hiveNumber), getHiveY(alliance, hiveNumber));
    }

    /** Straight-line Euclidean distance from robot position to current target in inches. */
    public double getDistanceToTarget() {
        return getDistanceTo(currentTargetX, currentTargetY);
    }

    /** Turret angle (+ = right, - = left) needed to point at the current target. */
    public double getTurretAngleToTarget() {
        return getTurretAngleTo(currentTargetX, currentTargetY);
    }

    /** Lead-compensated distance (in) to the current target given estimated ball flight time. */
    public double getLeadDistanceToTarget(double leadSeconds) {
        return getLeadDistanceTo(currentTargetX, currentTargetY, leadSeconds);
    }

    /** Lead-compensated turret angle (deg, + = right) to the current target given estimated ball flight time. */
    public double getLeadTurretAngleToTarget(double leadSeconds) {
        return getLeadTurretAngleTo(currentTargetX, currentTargetY, leadSeconds);
    }

    /** Lead-compensated distance (in) to a field coordinate, shifting virtual target by -velocity * leadSeconds. */
    public double getLeadDistanceTo(double targetX, double targetY, double leadSeconds) {
        double[] vt = computeLeadVirtualTarget(targetX, targetY, leadSeconds);
        return getDistanceTo(vt[0], vt[1]);
    }

    /** Lead-compensated turret angle (deg, + = right) to a field coordinate while moving. */
    public double getLeadTurretAngleTo(double targetX, double targetY, double leadSeconds) {
        double[] vt = computeLeadVirtualTarget(targetX, targetY, leadSeconds);
        return getTurretAngleTo(vt[0], vt[1]);
    }

    private double[] computeLeadVirtualTarget(double targetX, double targetY, double leadSeconds) {
        if (!Double.isFinite(leadSeconds) || leadSeconds <= 0.0 || getSpeedInPerSec() < MIN_LEAD_SPEED_IN_PER_SEC) {
            return new double[]{targetX, targetY};
        }
        double lead = Math.max(0.0, Math.min(1.0, leadSeconds));
        double vx = targetX - velXInPerSec * lead;
        double vy = targetY - velYInPerSec * lead;
        if (Math.hypot(vx - getX(), vy - getY()) < 1.0) {
            return new double[]{targetX, targetY};
        }
        return new double[]{vx, vy};
    }

    /** Straight-line Euclidean distance from robot to given field coordinate in inches. */
    public double getDistanceTo(double targetX, double targetY) {
        double dx = targetX - getX();
        double dy = targetY - getY();
        return Math.hypot(dx, dy);
    }

    /**
     * Relative turret angle (in degrees, + = right, - = left) to point at a field coordinate.
     * Takes robot orientation into account and converts from Counter-Clockwise (standard math/IMU)
     * to Clockwise-positive (Turret servo / camera coordinate system).
     */
    public double getTurretAngleTo(double targetX, double targetY) {
        double dx = targetX - getX();
        double dy = targetY - getY();
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        double robotHeadingDeg = getHeadingDeg();

        // Convert CCW field angle difference to Clockwise-positive Turret coordinates (+ = right, - = left)
        double turretRelativeDeg = robotHeadingDeg - fieldAngleDeg;
        return normalizeDegrees(turretRelativeDeg);
    }

    public static double normalizeDegrees(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }

    public GoBildaPinpointDriver getDriver() {
        return pinpoint;
    }
}

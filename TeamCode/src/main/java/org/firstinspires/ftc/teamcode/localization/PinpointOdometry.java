package org.firstinspires.ftc.teamcode.localization;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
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
    private static final double MAX_VALID_OMEGA_DEG_PER_SEC = 720.0;
    private static final double VELOCITY_EMA_ALPHA = 0.35;
    private static final double OMEGA_EMA_ALPHA = 0.40;
    private static final double MIN_LEAD_SPEED_IN_PER_SEC = 2.0;

    private final GoBildaPinpointDriver pinpoint;
    private GoBildaPinpointDriver.DeviceStatus lastStatus = GoBildaPinpointDriver.DeviceStatus.NOT_READY;
    private boolean lastUpdateOk = true;

    // Optional external pose source (e.g. Pedro Follower in Auto) when pinpoint == null
    private double extXIn = 0.0;
    private double extYIn = 0.0;
    private double extHeadingDeg = 0.0;
    private boolean extPoseValid = false;

    // Smoothed field-centric velocity tracking (inches/sec & deg/sec)
    private long lastVelTimeNs = 0L;
    private boolean hasLastVelPose = false;
    private double lastVelXIn = 0.0;
    private double lastVelYIn = 0.0;
    private double lastVelHeadingDeg = 0.0;
    private double velXInPerSec = 0.0;
    private double velYInPerSec = 0.0;
    private double omegaDegPerSec = 0.0;

    // Shared Auto -> TeleOp pose handoff (in inches and degrees, matching Pedro field frame)
    private static boolean hasSavedAutoPose = false;
    private static double savedXInches = 0.0;
    private static double savedYInches = 0.0;
    private static double savedHeadingDeg = 0.0;

    // Field Landmark coordinates (delegated to FieldConstants for single source of truth).
    public static final double FIELD_SIZE_IN = FieldConstants.FIELD_SIZE_IN;
    public static double RED_HIVE_1_X = FieldConstants.RED_HIVE_1_X, RED_HIVE_1_Y = FieldConstants.RED_HIVE_1_Y;
    public static double RED_HIVE_2_X = FieldConstants.RED_HIVE_2_X, RED_HIVE_2_Y = FieldConstants.RED_HIVE_2_Y;
    public static double BLUE_HIVE_1_X = FieldConstants.BLUE_HIVE_1_X, BLUE_HIVE_1_Y = FieldConstants.BLUE_HIVE_1_Y;
    public static double BLUE_HIVE_2_X = FieldConstants.BLUE_HIVE_2_X, BLUE_HIVE_2_Y = FieldConstants.BLUE_HIVE_2_Y;

    // TUNE: Outer robot extents (inches from robot center to outer bumper / intake edge)
    // Estimated from the 17.5" x 16.5" wheelbase + bumper/intake margin; refine by pushing
    // into the top corner and measuring center-to-wall X/Y.
    public static double ROBOT_FRONT_EXTENT_IN = 9.5;
    public static double ROBOT_REAR_EXTENT_IN  = 9.0;
    public static double ROBOT_LEFT_EXTENT_IN  = 9.0;
    public static double ROBOT_RIGHT_EXTENT_IN = 9.0;

    // Default alliance start-tile poses when TeleOp starts standalone (without Auto beforehand)
    public static final double BLUE_START_X_IN = FieldConstants.BLUE_START_X_IN, BLUE_START_Y_IN = FieldConstants.BLUE_START_Y_IN, BLUE_START_HEADING_DEG = FieldConstants.BLUE_START_HEADING_DEG;
    public static final double RED_START_X_IN  = FieldConstants.RED_START_X_IN,  RED_START_Y_IN  = FieldConstants.RED_START_Y_IN,  RED_START_HEADING_DEG  = FieldConstants.RED_START_HEADING_DEG;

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
        PinpointOdometry odo = new PinpointOdometry(driver);
        odo.lastStatus = GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
        return odo;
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
            lastStatus = pinpoint.getDeviceStatus();
            double x = getX();
            double y = getY();
            double h = getHeadingDeg();
            lastUpdateOk = (lastStatus == GoBildaPinpointDriver.DeviceStatus.READY)
                    && Double.isFinite(x) && Double.isFinite(y) && Double.isFinite(h);
            if (lastUpdateOk) {
                updateVelocitySample(x, y, h);
            } else {
                resetVelocityTracking();
            }
        } catch (Exception e) {
            lastStatus = GoBildaPinpointDriver.DeviceStatus.FAULT_BAD_READ;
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
            updateVelocitySample(extXIn, extYIn, extHeadingDeg);
        } else {
            extPoseValid = false;
            lastUpdateOk = false;
            resetVelocityTracking();
        }
    }

    /** True when the latest reading succeeded, Pinpoint status is READY, and coordinates are finite. */
    public boolean isPoseValid() {
        try {
            if (pinpoint == null) {
                return lastUpdateOk && extPoseValid
                        && Double.isFinite(extXIn)
                        && Double.isFinite(extYIn)
                        && Double.isFinite(extHeadingDeg);
            }
            return lastUpdateOk
                    && lastStatus == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(getX())
                    && Double.isFinite(getY())
                    && Double.isFinite(getHeadingDeg());
        } catch (Exception e) {
            return false;
        }
    }

    /** Returns the latest Pinpoint hardware DeviceStatus (or READY for external pose mode). */
    public GoBildaPinpointDriver.DeviceStatus getDeviceStatus() {
        return pinpoint != null ? lastStatus : GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** Human-readable Pinpoint hardware status string for Driver Station telemetry. */
    public String getStatusLabel() {
        if (pinpoint == null) {
            return extPoseValid ? "EXTERNAL_OK" : "NOT CONFIGURED";
        }
        return lastStatus != null ? lastStatus.name() : "UNKNOWN";
    }

    private void updateVelocitySample(double xIn, double yIn, double headingDeg) {
        long nowNs = System.nanoTime();
        if (!hasLastVelPose) {
            lastVelXIn = xIn;
            lastVelYIn = yIn;
            lastVelHeadingDeg = headingDeg;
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
            lastVelHeadingDeg = headingDeg;
            lastVelTimeNs = nowNs;
            velXInPerSec = 0.0;
            velYInPerSec = 0.0;
            omegaDegPerSec = 0.0;
            return;
        }
        double rawVx = (xIn - lastVelXIn) / dt;
        double rawVy = (yIn - lastVelYIn) / dt;
        double rawOmega = normalizeDegrees(headingDeg - lastVelHeadingDeg) / dt;
        lastVelXIn = xIn;
        lastVelYIn = yIn;
        lastVelHeadingDeg = headingDeg;
        lastVelTimeNs = nowNs;

        if (!Double.isFinite(rawVx) || !Double.isFinite(rawVy)
                || Math.hypot(rawVx, rawVy) > MAX_VALID_SPEED_IN_PER_SEC) {
            velXInPerSec = 0.0;
            velYInPerSec = 0.0;
        } else {
            velXInPerSec += VELOCITY_EMA_ALPHA * (rawVx - velXInPerSec);
            velYInPerSec += VELOCITY_EMA_ALPHA * (rawVy - velYInPerSec);
        }

        if (!Double.isFinite(rawOmega) || Math.abs(rawOmega) > MAX_VALID_OMEGA_DEG_PER_SEC) {
            omegaDegPerSec = 0.0;
        } else {
            omegaDegPerSec += OMEGA_EMA_ALPHA * (rawOmega - omegaDegPerSec);
        }
    }

    /** Clears velocity estimation state (call on pose reset / teleport). */
    public void resetVelocityTracking() {
        hasLastVelPose = false;
        lastVelTimeNs = 0L;
        lastVelHeadingDeg = 0.0;
        velXInPerSec = 0.0;
        velYInPerSec = 0.0;
        omegaDegPerSec = 0.0;
    }

    /** Field-centric robot X velocity in inches/sec. */
    public double getVelXInPerSec() { return velXInPerSec; }

    /** Field-centric robot Y velocity in inches/sec. */
    public double getVelYInPerSec() { return velYInPerSec; }

    /** Robot translational ground speed in inches/sec. */
    public double getSpeedInPerSec() { return Math.hypot(velXInPerSec, velYInPerSec); }

    /** Smoothed finite-difference angular velocity in deg/sec (CCW positive). */
    public double getOmegaDegPerSec() { return omegaDegPerSec; }

    /** Instantaneous X velocity from Pinpoint hardware in inches/sec (falls back to tracked velX). */
    public double getHardwareVelXInPerSec() {
        if (pinpoint != null) {
            try {
                double v = pinpoint.getVelX(DistanceUnit.INCH);
                if (Double.isFinite(v) && Math.abs(v) <= MAX_VALID_SPEED_IN_PER_SEC) {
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
                if (Double.isFinite(v) && Math.abs(v) <= MAX_VALID_SPEED_IN_PER_SEC) {
                    return v;
                }
            } catch (Exception ignored) {}
        }
        return velYInPerSec;
    }

    /** Instantaneous heading angular velocity in deg/sec (CCW positive), preferring Pinpoint hardware. */
    public double getBestOmegaDegPerSec() {
        if (pinpoint != null) {
            try {
                double w = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);
                if (Double.isFinite(w) && Math.abs(w) <= MAX_VALID_OMEGA_DEG_PER_SEC) {
                    return w;
                }
            } catch (Exception ignored) {}
        }
        return omegaDegPerSec;
    }

    /** Best low-lag field X velocity (prefers Pinpoint hardware velocity when valid). */
    public double getBestVelXInPerSec() {
        return getHardwareVelXInPerSec();
    }

    /** Best low-lag field Y velocity (prefers Pinpoint hardware velocity when valid). */
    public double getBestVelYInPerSec() {
        return getHardwareVelYInPerSec();
    }

    /** Instantaneous ground speed from best available velocity source in inches/sec. */
    public double getHardwareSpeedInPerSec() {
        return Math.hypot(getBestVelXInPerSec(), getBestVelYInPerSec());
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

    private void waitForCalibration(double elapsedSinceInitSec) {
        if (pinpoint == null) {
            return;
        }
        double elapsed = Math.max(0.0, elapsedSinceInitSec);
        while (elapsed < 0.65) {
            update();
            if (elapsed >= 0.30
                    && lastStatus != GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                    && lastStatus != GoBildaPinpointDriver.DeviceStatus.NOT_READY) {
                break;
            }
            try {
                Thread.sleep(20);
                elapsed += 0.02;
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
            lastStatus = GoBildaPinpointDriver.DeviceStatus.CALIBRATING;
            lastUpdateOk = false;
        }
        resetVelocityTracking();
    }

    /**
     * Re-zeros Pinpoint X and Y to the top scoring-side field corner while preserving
     * Pinpoint's IMU heading (Red corner: X=0, Y=144; Blue corner: X=144, Y=144).
     * Projects the robot's outer extents at the current heading so corner contact is accurate
     * regardless of which way the robot is facing.
     *
     * @param alliance "red" or "blue"
     * @return true if Pinpoint pose was valid and updated, false otherwise
     */
    public boolean zeroInTopScoringCorner(String alliance) {
        if (!isPoseValid()) {
            return false;
        }
        double headingDeg = getHeadingDeg();
        double headingRad = Math.toRadians(headingDeg);
        double[] center = computeTopScoringCornerCenter(alliance, headingRad);
        setPose(center[0], center[1], headingDeg);
        update();
        return true;
    }

    /** Computes {centerX, centerY} in inches when pressed into the top scoring-side corner at headingRad. */
    public static double[] computeTopScoringCornerCenter(String alliance, double headingRad) {
        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);

        double[] forwardExtents = {ROBOT_FRONT_EXTENT_IN, ROBOT_FRONT_EXTENT_IN, -ROBOT_REAR_EXTENT_IN, -ROBOT_REAR_EXTENT_IN};
        double[] rightExtents   = {ROBOT_RIGHT_EXTENT_IN, -ROBOT_LEFT_EXTENT_IN, ROBOT_RIGHT_EXTENT_IN, -ROBOT_LEFT_EXTENT_IN};

        double minDx = Double.POSITIVE_INFINITY;
        double maxDx = Double.NEGATIVE_INFINITY;
        double maxDy = Double.NEGATIVE_INFINITY;

        for (int i = 0; i < 4; i++) {
            double f = forwardExtents[i];
            double r = rightExtents[i];
            double dx = f * cos + r * sin;
            double dy = f * sin - r * cos;
            if (dx < minDx) minDx = dx;
            if (dx > maxDx) maxDx = dx;
            if (dy > maxDy) maxDy = dy;
        }

        double centerX = "red".equalsIgnoreCase(alliance) ? (0.0 - minDx) : (FIELD_SIZE_IN - maxDx);
        double centerY = FIELD_SIZE_IN - maxDy;
        return new double[]{centerX, centerY};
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
        return FieldConstants.getHiveX(alliance, hiveNumber);
    }

    /** Returns the target Hive field Y coordinate in inches. */
    public static double getHiveY(String alliance, int hiveNumber) {
        return FieldConstants.getHiveY(alliance, hiveNumber);
    }

    /** Select target Hive based on alliance and hive index. */
    public void setTargetByAlliance(String alliance, int hiveNumber) {
        setTarget(getHiveX(alliance, hiveNumber), getHiveY(alliance, hiveNumber));
    }

    /**
     * Selects Hive 1 or Hive 2 automatically from current robot field Y (with midpoint hysteresis)
     * and updates target coordinates.
     *
     * @return chosen Hive number (1 or 2)
     */
    public int updateTargetByY(String alliance, int currentHiveNumber) {
        int chosen = FieldConstants.chooseHiveForY(
                alliance, getY(), currentHiveNumber, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN);
        setTargetByAlliance(alliance, chosen);
        return chosen;
    }

    /** Computes a turret exit's field {x, y} coordinates given robot-frame mount offsets (inches). */
    public double[] getTurretFieldPos(double mountForwardIn, double mountRightIn) {
        double rx = getX();
        double ry = getY();
        if (mountForwardIn == 0.0 && mountRightIn == 0.0) {
            return new double[]{rx, ry};
        }
        double hRad = Math.toRadians(getHeadingDeg());
        double cos = Math.cos(hRad);
        double sin = Math.sin(hRad);
        double tx = rx + mountForwardIn * cos + mountRightIn * sin;
        double ty = ry + mountForwardIn * sin - mountRightIn * cos;
        return new double[]{tx, ty};
    }

    /** Computes field velocity {vx, vy} (in/s) of a mounted turret including robot rotation omega. */
    public double[] getTurretFieldVelocity(double mountForwardIn, double mountRightIn) {
        double vx = getBestVelXInPerSec();
        double vy = getBestVelYInPerSec();
        if (mountForwardIn == 0.0 && mountRightIn == 0.0) {
            return new double[]{vx, vy};
        }
        double hRad = Math.toRadians(getHeadingDeg());
        double omegaRad = Math.toRadians(getBestOmegaDegPerSec());
        double cos = Math.cos(hRad);
        double sin = Math.sin(hRad);
        double tvx = vx + (-mountForwardIn * sin + mountRightIn * cos) * omegaRad;
        double tvy = vy + ( mountForwardIn * cos + mountRightIn * sin) * omegaRad;
        return new double[]{tvx, tvy};
    }

    /** Straight-line Euclidean distance from robot position to current target in inches. */
    public double getDistanceToTarget() {
        return getDistanceTo(currentTargetX, currentTargetY);
    }

    /** Straight-line Euclidean distance from a mounted turret position to current target in inches. */
    public double getDistanceToTargetFrom(double mountForwardIn, double mountRightIn) {
        double[] pos = getTurretFieldPos(mountForwardIn, mountRightIn);
        return Math.hypot(currentTargetX - pos[0], currentTargetY - pos[1]);
    }

    /** Turret angle (+ = right, - = left) needed to point at the current target. */
    public double getTurretAngleToTarget() {
        return getTurretAngleTo(currentTargetX, currentTargetY);
    }

    /** Turret angle (+ = right, - = left) from a mounted turret position to current target. */
    public double getTurretAngleToTargetFrom(double mountForwardIn, double mountRightIn) {
        double[] pos = getTurretFieldPos(mountForwardIn, mountRightIn);
        double dx = currentTargetX - pos[0];
        double dy = currentTargetY - pos[1];
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        return normalizeDegrees(getHeadingDeg() - fieldAngleDeg);
    }

    /** Lead-compensated distance (in) to the current target given estimated ball flight time. */
    public double getLeadDistanceToTarget(double leadSeconds) {
        return getLeadDistanceTo(currentTargetX, currentTargetY, leadSeconds);
    }

    /** Lead-compensated distance (in) from a mounted turret position to current target. */
    public double getLeadDistanceToTargetFrom(double leadSeconds, double mountForwardIn, double mountRightIn) {
        double[] pos = getTurretFieldPos(mountForwardIn, mountRightIn);
        double[] vt = computeLeadVirtualTargetFrom(currentTargetX, currentTargetY, leadSeconds, mountForwardIn, mountRightIn, pos);
        return Math.hypot(vt[0] - pos[0], vt[1] - pos[1]);
    }

    /** Lead-compensated turret angle (deg, + = right) to the current target given estimated ball flight time. */
    public double getLeadTurretAngleToTarget(double leadSeconds) {
        return getLeadTurretAngleTo(currentTargetX, currentTargetY, leadSeconds);
    }

    /** Lead-compensated turret angle (deg, + = right) from a mounted turret position to current target. */
    public double getLeadTurretAngleToTargetFrom(double leadSeconds, double mountForwardIn, double mountRightIn) {
        double[] pos = getTurretFieldPos(mountForwardIn, mountRightIn);
        double[] vt = computeLeadVirtualTargetFrom(currentTargetX, currentTargetY, leadSeconds, mountForwardIn, mountRightIn, pos);
        double dx = vt[0] - pos[0];
        double dy = vt[1] - pos[1];
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        return normalizeDegrees(getHeadingDeg() - fieldAngleDeg);
    }

    /** Lead-compensated distance (in) to a field coordinate, shifting virtual target by -velocity * leadSeconds. */
    public double getLeadDistanceTo(double targetX, double targetY, double leadSeconds) {
        double[] pos = getTurretFieldPos(0.0, 0.0);
        double[] vt = computeLeadVirtualTargetFrom(targetX, targetY, leadSeconds, 0.0, 0.0, pos);
        return Math.hypot(vt[0] - pos[0], vt[1] - pos[1]);
    }

    /** Lead-compensated turret angle (deg, + = right) to a field coordinate while moving. */
    public double getLeadTurretAngleTo(double targetX, double targetY, double leadSeconds) {
        double[] pos = getTurretFieldPos(0.0, 0.0);
        double[] vt = computeLeadVirtualTargetFrom(targetX, targetY, leadSeconds, 0.0, 0.0, pos);
        double dx = vt[0] - pos[0];
        double dy = vt[1] - pos[1];
        double fieldAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        return normalizeDegrees(getHeadingDeg() - fieldAngleDeg);
    }

    private double[] computeLeadVirtualTargetFrom(double targetX, double targetY, double leadSeconds,
                                                  double mountForwardIn, double mountRightIn, double[] originPos) {
        double[] vel = getTurretFieldVelocity(mountForwardIn, mountRightIn);
        double speed = Math.hypot(vel[0], vel[1]);
        if (!Double.isFinite(leadSeconds) || leadSeconds <= 0.0 || speed < MIN_LEAD_SPEED_IN_PER_SEC) {
            return new double[]{targetX, targetY};
        }
        double lead = Math.max(0.0, Math.min(1.0, leadSeconds));
        double vx = targetX - vel[0] * lead;
        double vy = targetY - vel[1] * lead;
        if (Math.hypot(vx - originPos[0], vy - originPos[1]) < 1.0) {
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

package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

import java.util.HashMap;
import java.util.Locale;
import java.util.Map;

/*
 * Turret - a single turret that aims at an AprilTag cluster, calculates distance,
 * and runs a flywheel + hood to shoot a ball into the HIVE.
 *
 * This replaces NectarTurret and PollenTurret - both were 95% identical. The only
 * difference between Nectar and Pollen is the hardware names and the shot table.
 * Use Turret.nectar() and Turret.pollen() for convenience.
 *
 * Every loop, update(alliance) does three jobs:
 *   1. CLUSTER:  use TagClusters to find which group of AprilTags the camera sees,
 *                filtered by our alliance ("red" or "blue").
 *   2. AIM:      nudge the turret SERVO until one of the cluster's tags is centered
 *                in the turret's HuskyLens.
 *   3. DISTANCE: the STATIONARY HuskyLens's up/down angle to a cluster tag (ty) + trig
 *                = how far away the HIVE is.
 *   4. SHOT:     look the distance up in the shot table -> hood angle + flywheel RPM.
 *
 * CAMERAS: the OpMode calls update() on each TagCamera ONCE per loop, BEFORE this
 * class's update().
 *   distanceCam = the stationary HuskyLens (shared by both turrets)
 *   aimCam      = the HuskyLens on this turret (null = this turret has no aim camera)
 *
 * This is a SKELETON. Anything marked "TUNE:" is a guess or a placeholder.
 */
public class Turret {

    // ======================= SHOT TABLES =======================
    // {distance in, hood angle deg, flywheel RPM} - from TurretSim.
    // TUNE: these are a STARTING POINT. Use TurretTestTeleOp's manual mode: park at each
    // distance, adjust RPM + hood until shots stay in, and write the real numbers here.

    /** Nectar (big 3.6 in blue ball), 6 in launch height (front turret). */
    public static final double[][] NECTAR_SHOT_TABLE = {
            // distance, angle, rpm  (simulated with hood clamped to 12..42 deg, <= ~4800 RPM)
            { 36, 19.0, 4800},   //
            { 48, 19.0, 2900},   //
            { 60, 20.5, 3100},   // 62%
            { 72, 27.5, 3900},   // 84%
            { 84, 40.5, 3750},   // 90%
            { 96, 36.5, 4050},   // 88%
            {108, 33.5, 4325},   // 81%
            {120, 32.0, 4425},   // 59%
            {132, 30.5, 4625},   // 40% - this far out, drive closer!
    };

    /** Pollen (small 2.8 in yellow ball), 8 in launch height (back turret). */
    public static final double[][] POLLEN_SHOT_TABLE = {
            // distance, angle, rpm  (simulated with hood clamped to 12..42 deg, <= ~4800 RPM)
            { 36, 42.0, 2900},   // 0% - too close for <= 42 deg hood (needs >= 53 in @ <=5000 RPM)
            { 48, 19, 2900},   // 6% - too close for <= 42 deg hood (needs >= 53 in @ <=5000 RPM)
            { 60, 27, 3000},   // 74%
            { 72, 32.5, 3400},   // 92%
            { 84, 38.0, 3900},   // 94%
            { 96, 34.0, 4225},   // 92%
            {108, 31.0, 4500},   // 84%
            {120, 30.0, 4550},   // 67%
            {132, 29.0, 4625},   // 47% - this far out, drive closer!
    };

    // ======================= CAMERA / DISTANCE =======================

    // Measured on the robot: turns the turret HuskyLens "ty" into a ground distance:
    //     distance = (tag height - camera height) / tan(camera tilt + ty)
    public double cameraHeightIn = 15.0;       // floor to the center of the turret-mounted HuskyLens lens
    public double cameraTiltDeg  = 29.0;       // camera upward pitch angle from horizontal
    public double tagHeightIn    = 50.0;       // floor to the CENTER of the AprilTag on the HIVE
    public double distanceOffsetIn = 0.0;      // + = the shot distance is farther than camera-to-tag

    // ======================= AIMING (turret left/right, CRServo + OctoQuad) =======================

    public double  aimToleranceDeg        = 2.0;         // "close enough" to shoot
    public double  aimOffsetDeg           = 0.0;         // TUNE: aim left/right of the tag if shots drift sideways

    // CRServo + REV Through-Bore Encoder (via OctoQuad) closed-loop pan control:
    public int     turretEncoderChannel   = -1;          // OctoQuad channel (4=Nectar, 5=Pollen)
    public double  turretGearRatio        = 90.0 / 33.0; // 33T encoder/servo shaft -> 90T turret
    public boolean turretEncoderReversed  = false;       // flip if turning turret RIGHT makes measured angle DECREASE
    public boolean turretServoReversed    = false;       // flip if positive pan power turns turret LEFT instead of RIGHT
    public double  turretStartAngleDeg    = 90.0;        // starts parallel to bumpers (+90 deg right) inside perimeter
    public double  turretLimitDeg         = 150.0;       // max travel either side of straight ahead (0 deg)
    public boolean deployToCenterOnStart  = true;        // swing from +90 to 0 deg on start when no tag/odometry yet

    // Smooth CRServo approach curve (with settle/wake hysteresis and velocity lead):
    public double  panMaxPower            = 0.70;        // max CRServo power when |error| >= panRampEndDeg
    public double  panCreepPower          = 0.16;        // min CRServo power outside tolerance to overcome stiction
    public double  panRampEndDeg          = 18.0;        // error angle (deg) where full panMaxPower begins
    public double  panRampExponent        = 1.35;        // >1 softens deceleration near target
    public double  panWakeDeg             = 2.6;         // wake threshold after settling inside aimToleranceDeg
    public double  panLeadTimeSec         = 0.035;       // lookahead (s) to compensate for I2C/servo lag
    public double  panServoCacheThreshold = 0.005;       // min delta before sending new CRServo PWM write

    // Angular Servo fallback fields (used only if hardware is configured as Servo instead of CRServo):
    public double  aimKP = 0.2;
    public double  aimKD = 0.02;
    public double  turretServoCenter      = 0.5;
    public double  turretDegPerServoUnit  = 300;         // (servo travel deg) x (gear ratio)

    // ======================= FLYWHEEL =======================

    // goBILDA 5203 6000 RPM (1:1 gearbox): 28 ticks per motor turn, flywheel 1:1.
    public static final double TICKS_PER_REV  = 28;
    public static final double MOTOR_FREE_RPM = 6000;

    // TUNE: flywheel PIDF. F does most of the work, P + anti-windup I eliminate steady-state droop.
    public double flyKF = 1.0 / 5200.0;
    public double flyKP = 0.0015;
    public double flyKI = 0.0005;
    public double flyKD = 0.0;
    public boolean flywheelReversed = true;        // true = REVERSE (default), false = FORWARD
    public double rpmTolerance = 150;              // "at speed" if within this many RPM
    public double idleRpm      = 1500;             // TUNE: keep spinning between shots

    // Flywheel spin-up ramp (softer at higher RPMs to avoid peak current / voltage brownouts).
    public double flyLowSlewPerSec    = 2.2;       // power/sec upward ramp at low power/RPM
    public double flyHighSlewPerSec   = 0.70;      // gentler power/sec upward ramp at high RPM (> 0.45 power)
    public double flyHighRpmThreshold = 2500.0;    // RPM where ramp begins softening toward flyHighSlewPerSec

    // ======================= HOOD & GEAR RATIO =======================

    // Plan A: goBILDA 300-deg servo in angular Servo mode (500-2500 us PWM),
    // mechanically indexed with servo at 0.50 when hood is at hoodBaseDeg (halfway).
    // TUNE: hood angle = the angle the ball LEAVES at (0 = flat, 90 = straight up).
    public double hoodMinDeg  = 12.0;          // min launch angle (soft limit)
    public double hoodMaxDeg  = 42.0;          // max launch angle (soft limit)
    public double hoodInitDeg = 12.0;          // starting hood angle on init() (27 = halfway)

    /**
     * Gear ratio between the servo and the hood:
     *   gearRatio = (hood gear teeth) / (servo gear teeth)
     * For example, if the servo gear has 20T and the hood sector has 60T:
     *   gearRatio = 60.0 / 20.0 = 3.0
     * (the servo must turn 3 degrees to move the hood 1 degree).
     */
    public double hoodGearRatio      = 21.0 / 12.0; // 12T servo gear -> 21T hood gear (1.75:1)
    public double hoodServoTotalDeg  = 300.0;  // total servo travel deg (0.0 to 1.0) — goBILDA 300 deg servo
    public double hoodPwmMinUs       = 500.0;  // goBILDA 300 deg servo min PWM pulse (us)
    public double hoodPwmMaxUs       = 2500.0; // goBILDA 300 deg servo max PWM pulse (us)
    public boolean hoodServoReversed = false;  // flip if increasing servo position lowers the hood
    public double hoodBaseDeg        = 27.0;   // reference hood angle at hoodServoAtBase (halfway of 12..42)
    public double hoodServoAtBase    = 0.50;   // servo position (0..1) when hood is at hoodBaseDeg (centered)
    public double hoodServoMinPos    = 0.0;    // raw servo position lower safety limit (0.0..1.0)
    public double hoodServoMaxPos    = 1.0;    // raw servo position upper safety limit (0.0..1.0)

    // ======================= TAG TIMEOUT =======================

    // If the camera loses the tag for longer than this, clear the stale distance so the
    // turret doesn't keep shooting at a position it drove away from.
    public double tagTimeoutSeconds = 0.5;

    // ======================= HARDWARE NAMES =======================

    private final String turretServoName;
    private final String flywheelMotorName;
    private final String hoodServoName;

    // ======================= SHOT TABLE =======================

    /** {distance in, hood angle deg, flywheel RPM}. Sorted by distance; blended between rows. */
    public double[][] shotTable;

    // ======================= STATE (internal) =======================

    // Shared Auto -> TeleOp OctoQuad zero tick offset (0 deg = straight ahead), keyed by turretServoName
    private static final Map<String, Integer> savedZeroTicks = new HashMap<>();

    private CRServo turretCRServo;
    private Servo turretServo, hoodServo;
    private SwerveDriveV2.SteeringEncoder turretEncoder;
    private DcMotorEx flywheel;
    private TagCamera distanceCam;     // stationary camera, for distance
    private TagCamera aimCam;          // turret camera, for aiming (null if this turret has none)
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime lastTagSeenTimer = new ElapsedTime();

    private boolean flywheelOn  = false;
    private boolean manualMode  = false;
    private double  manualRpm   = 3000, manualHoodDeg = 27.0;

    private boolean tagVisible   = false;
    private String  clusterName  = null;     // which cluster is in view ("blue 1", "red 2", etc.)
    private double  aimErrorDeg  = 0, lastAimError = 0;
    private double  turretCmdDeg = 0;        // legacy servo angle (or latest target angle)
    private int     zeroOffsetTicks = 0;     // raw encoder ticks corresponding to 0 deg (straight ahead)
    private double  measuredTurretDeg = 0;   // encoder-measured turret angle (0 = ahead, + = right)
    private double  lastMeasuredTurretDeg = 0;
    private double  turretVelDegPerSec = 0;
    private double  targetTurretDeg = 0;
    private double  currentPanPower = 0;
    private double  lastSentPanPower = Double.NaN;
    private boolean panSettled = false;
    private String  panStateLabel = "IDLE";
    private boolean needsDeployToCenter = false;
    private boolean safetyTripped = false;
    private double  manualPanPower = Double.NaN;
    private double  distanceIn   = -1;       // -1 = never seen a tag
    private double  targetRpm = 0, currentRpm = 0, currentFlyPower = 0, targetHoodDeg = 27.0;
    private double  hoodServoPos = 0.50;
    private double  flyIntegral = 0, lastFlyError = 0;
    private double  maxFlywheelPower = 1.0;
    private double  calibrationPower = Double.NaN;

    private PinpointOdometry odometry = null;
    private boolean odometryPrimary = false;
    private boolean usingOdometryFallback = false;
    private Turret master = null;

    /** Enable shoot-on-the-move velocity lead compensation when using Pinpoint / odometry. */
    public boolean velocityLeadEnabled = true;
    /** Multiplier on estimated ball flight time (1.0 = full ballistic velocity lead). */
    public double velocityLeadScale = 1.0;
    private double lastLeadTimeSec = 0.0;

    /** Slave this turret's aim to a master turret (e.g. Pollen follows Nectar). */
    public void setMasterTurret(Turret master) {
        this.master = master;
    }

    // ======================= CONSTRUCTION =======================

    /**
     * @param turretServoName   servo / CRServo that spins the turret left/right
     * @param flywheelMotorName goBILDA 5203 6000 RPM motor, 1:1 to the flywheel
     * @param hoodServoName     servo that sets the hood angle
     * @param shotTable         {distance in, hood deg, RPM} rows, sorted by distance
     */
    public Turret(String turretServoName, String flywheelMotorName, String hoodServoName,
                  double[][] shotTable) {
        this(turretServoName, flywheelMotorName, hoodServoName, -1, shotTable);
    }

    public Turret(String turretServoName, String flywheelMotorName, String hoodServoName,
                  int turretEncoderChannel, double[][] shotTable) {
        this.turretServoName      = turretServoName;
        this.flywheelMotorName    = flywheelMotorName;
        this.hoodServoName        = hoodServoName;
        this.turretEncoderChannel = turretEncoderChannel;
        this.shotTable            = shotTable;
    }

    /** Convenience: create the Nectar turret (big blue ball, front/intake side turret). */
    public static Turret nectar() {
        return new Turret("nectarTurret", "nectarFlywheel", "nectarHood",
                SwerveDriveV2.NECTAR_ENCODER_CHANNEL, NECTAR_SHOT_TABLE);
    }

    /** Convenience: create the Pollen turret (small yellow ball, rear turret). */
    public static Turret pollen() {
        Turret t = new Turret("pollenTurret", "pollenFlywheel", "pollenHood",
                SwerveDriveV2.POLLEN_ENCODER_CHANNEL, POLLEN_SHOT_TABLE);
        t.hoodServoReversed = true; // increasing hood angle requires reversed servo travel on Pollen
        return t;
    }

    // ======================= INIT =======================

    /**
     * Initializes hardware, restoring a saved Auto turret zero if present (useful in TeleOp).
     *
     * @param distanceCam the stationary camera (used for distance)
     * @param aimCam      the camera on this turret (used for aiming), or null if there isn't one
     */
    public void init(HardwareMap hardwareMap, TagCamera distanceCam, TagCamera aimCam) {
        init(hardwareMap, distanceCam, aimCam, true);
    }

    /**
     * Initializes hardware with explicit control over whether Auto's saved turret zero is restored.
     * Autos and standalone bench tests pass {@code restoreSavedZero = false}.
     */
    public void init(HardwareMap hardwareMap, TagCamera distanceCam, TagCamera aimCam,
                     boolean restoreSavedZero) {
        this.distanceCam = distanceCam;
        this.aimCam      = aimCam;

        turretCRServo = hardwareMap.tryGet(CRServo.class, turretServoName);
        if (turretCRServo != null) {
            turretCRServo.setDirection(CRServo.Direction.FORWARD);
            turretServo = null;
            sendPanPower(0.0);
        } else {
            turretServo = hardwareMap.tryGet(Servo.class, turretServoName);
        }

        turretEncoder = null;
        if (turretEncoderChannel >= 0) {
            OctoQuad octoquad = hardwareMap.tryGet(OctoQuad.class, SwerveDriveV2.OCTOQUAD_NAME);
            if (octoquad != null) {
                octoquad.setCachingMode(OctoQuad.CachingMode.AUTO);
                turretEncoder = new SwerveDriveV2.OctoQuadEncoder(octoquad, turretEncoderChannel);
            }
        }

        initEncoderOrigin(restoreSavedZero);
        if (turretServo != null) {
            turretCmdDeg = 0;
            setTurretAngle(turretCmdDeg);                   // start pointing straight ahead on legacy Servo
        }

        flywheel = hardwareMap.get(DcMotorEx.class, flywheelMotorName);
        flywheel.setDirection(flywheelReversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);     // our own PIDF below
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        hoodServo = hardwareMap.tryGet(Servo.class, hoodServoName);
        configureServoPwmRange(hoodServo, hoodPwmMinUs, hoodPwmMaxUs);
        targetHoodDeg = Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg);
        setHoodAngle(targetHoodDeg);

        loopTimer.reset();
        lastTagSeenTimer.reset();
    }

    /** Attach a custom CRServo + SteeringEncoder directly (for unit tests without HardwareMap). */
    public void attachPanForTest(CRServo crServo, SwerveDriveV2.SteeringEncoder encoder,
                                 boolean restoreSavedZero) {
        this.turretCRServo = crServo;
        this.turretServo = null;
        this.turretEncoder = encoder;
        initEncoderOrigin(restoreSavedZero);
    }

    /** Attach a mock/custom flywheel motor directly (for unit tests without HardwareMap). */
    public void attachFlywheelForTest(DcMotorEx flywheel) {
        this.flywheel = flywheel;
    }

    private void initEncoderOrigin(boolean restoreSavedZero) {
        manualPanPower = Double.NaN;
        panSettled = false;
        safetyTripped = false;
        turretVelDegPerSec = 0;

        if (turretEncoder != null) {
            Integer saved = restoreSavedZero ? savedZeroTicks.get(turretServoName) : null;
            if (saved != null) {
                zeroOffsetTicks = saved;
                measuredTurretDeg = readRawAngleDeg();
                lastMeasuredTurretDeg = measuredTurretDeg;
                targetTurretDeg = Range.clip(measuredTurretDeg, -turretLimitDeg, turretLimitDeg);
                turretCmdDeg = targetTurretDeg;
                needsDeployToCenter = false;
                panStateLabel = "RESTORED";
            } else {
                zeroEncoderAtAngle(turretStartAngleDeg, false);
                needsDeployToCenter = deployToCenterOnStart;
                targetTurretDeg = deployToCenterOnStart ? 0.0 : turretStartAngleDeg;
                turretCmdDeg = targetTurretDeg;
                panStateLabel = deployToCenterOnStart ? "READY(+90)" : "IDLE";
            }
        } else {
            measuredTurretDeg = 0.0;
            lastMeasuredTurretDeg = 0.0;
            targetTurretDeg = 0.0;
            turretCmdDeg = 0.0;
            needsDeployToCenter = false;
            panStateLabel = turretCRServo != null ? "NO ENCODER" : "SERVO";
        }
    }

    /** Returns true if a saved Auto->TeleOp zero exists for the given turret name. */
    public static boolean hasSavedTurretZero(String turretServoName) {
        return savedZeroTicks.containsKey(turretServoName);
    }

    /** Returns true if any turret zero has been saved from Autonomous. */
    public static boolean hasAnySavedTurretZero() {
        return !savedZeroTicks.isEmpty();
    }

    /** Clears all saved Auto->TeleOp turret zeros (call when resetting robot back to +90 deg start). */
    public static void clearSavedTurretZeros() {
        savedZeroTicks.clear();
    }

    /**
     * Captures the current OctoQuad position as {@link #turretStartAngleDeg} (+90 deg by default).
     * Call on start() so any hand tucking against the bumper during init_loop() is captured cleanly.
     *
     * @param saveForNextOpMode true in Autonomous so TeleOp inherits the same encoder zero
     */
    public void resetTurretAtStartAngle(boolean saveForNextOpMode) {
        if (turretEncoder != null) {
            zeroEncoderAtAngle(turretStartAngleDeg, saveForNextOpMode);
            needsDeployToCenter = deployToCenterOnStart;
            targetTurretDeg = deployToCenterOnStart ? 0.0 : turretStartAngleDeg;
            turretCmdDeg = targetTurretDeg;
            panStateLabel = deployToCenterOnStart ? "DEPLOY 0°" : "IDLE";
        }
    }

    /**
     * Sets the current physical turret angle to {@code knownAngleDeg} (e.g., 0.0 when aimed ahead,
     * or +90.0 when tucked parallel to the right bumper).
     */
    public void zeroEncoderAtAngle(double knownAngleDeg) {
        zeroEncoderAtAngle(knownAngleDeg, false);
    }

    /** Same as {@link #zeroEncoderAtAngle(double)}, optionally saving zero statically across OpModes. */
    public void zeroEncoderAtAngle(double knownAngleDeg, boolean saveStatic) {
        if (turretEncoder == null) {
            turretCmdDeg = knownAngleDeg;
            return;
        }
        int raw = turretEncoder.getPosition();
        int dir = turretEncoderReversed ? -1 : 1;
        zeroOffsetTicks = raw - (int) Math.round(dir * knownAngleDeg * ticksPerTurretDeg());
        measuredTurretDeg = knownAngleDeg;
        lastMeasuredTurretDeg = knownAngleDeg;
        turretVelDegPerSec = 0.0;
        targetTurretDeg = Range.clip(knownAngleDeg, -turretLimitDeg, turretLimitDeg);
        turretCmdDeg = targetTurretDeg;
        panSettled = false;
        safetyTripped = false;
        needsDeployToCenter = false;
        if (saveStatic) {
            savedZeroTicks.put(turretServoName, zeroOffsetTicks);
        }
    }

    private double ticksPerTurretDeg() {
        return (SwerveDriveV2.ENCODER_TICKS_PER_REV * turretGearRatio) / 360.0;
    }

    private double readRawAngleDeg() {
        int raw = turretEncoder.getPosition();
        int dir = turretEncoderReversed ? -1 : 1;
        return (dir * (raw - zeroOffsetTicks)) / ticksPerTurretDeg();
    }

    // ======================= UPDATE (call once per loop) =======================

    /**
     * Call once every loop, AFTER the OpMode has called update() on the cameras.
     * @param alliance "red" or "blue" - only that alliance's clusters are considered.
     *                 null = consider all clusters (useful for testing).
     */
    public void update(String alliance) {
        double dt = loopTimer.seconds();
        loopTimer.reset();

        readCameras(alliance);
        aim(dt);
        runShot(dt);
    }

    // ---------- 1: find the cluster, read aim error and distance ----------

    private void readCameras(String alliance) {
        tagVisible  = false;
        clusterName = null;

        if (odometryPrimary && tryUseOdometry()) {
            return;
        }

        // Find which cluster of tags is visible, filtered by alliance.
        // Try the aim camera first; fall back to the distance camera.
        int[] targetTagIds = null;

        if (aimCam != null) {
            TagClusters.Result cluster = TagClusters.identify(aimCam.getBlocks(), alliance);
            if (cluster.name != null) {
                clusterName  = cluster.name;
                targetTagIds = cluster.tagIds;
            }
        }
        if (targetTagIds == null && distanceCam != null) {
            TagClusters.Result cluster = TagClusters.identify(distanceCam.getBlocks(), alliance);
            if (cluster.name != null) {
                clusterName  = cluster.name;
                targetTagIds = cluster.tagIds;
            }
        }

        if (targetTagIds == null) {
            // No cluster in view. Try odometry fallback if available; otherwise expire stale distance.
            if (!tryUseOdometry() && lastTagSeenTimer.seconds() > tagTimeoutSeconds) {
                distanceIn = -1;
                usingOdometryFallback = false;
            }
            return;
        }

        usingOdometryFallback = false;

        // Aim: from the camera on this turret. tx = how far left/right the tag is.
        if (aimCam != null) {
            TagCamera.Tag tag = aimCam.findFirstTag(targetTagIds);
            if (tag != null) {
                tagVisible  = true;
                aimErrorDeg = tag.txDeg - aimOffsetDeg;
                lastTagSeenTimer.reset();
            }
        }

        // Distance: from the camera (turretHusky or stationary camera). ty = how far up/down the tag is.
        if (distanceCam != null) {
            TagCamera.Tag far = distanceCam.findFirstTag(targetTagIds);
            if (far != null) {
                double angleToTag = Math.toRadians(cameraTiltDeg + far.tyDeg);
                if (angleToTag > 0.01) {
                    distanceIn = (tagHeightIn - cameraHeightIn) / Math.tan(angleToTag) + distanceOffsetIn;
                    lastTagSeenTimer.reset();
                }
            }
        }
    }

    /** Updates distance and aim error from Pinpoint odometry when valid (with velocity lead). */
    private boolean tryUseOdometry() {
        if (odometry == null || !odometry.isPoseValid()) {
            return false;
        }
        double staticDist = odometry.getDistanceToTarget();
        if (!Double.isFinite(staticDist)) {
            return false;
        }
        double leadSec = computeLeadTimeSec(staticDist);
        double odoDist = odometry.getLeadDistanceToTarget(leadSec);
        double odoAngle = odometry.getLeadTurretAngleToTarget(leadSec);
        if (!Double.isFinite(odoDist) || !Double.isFinite(odoAngle)) {
            return false;
        }
        lastLeadTimeSec = leadSec;
        distanceIn = odoDist + distanceOffsetIn;
        usingOdometryFallback = true;
        aimErrorDeg = odoAngle - Range.clip(odoAngle, -turretLimitDeg, turretLimitDeg);
        lastTagSeenTimer.reset();
        return true;
    }

    /** Estimates ball flight time (s) from distance, calibrated against TurretSim ShotPhysics. */
    private double computeLeadTimeSec(double staticDistIn) {
        if (!velocityLeadEnabled || velocityLeadScale <= 0.0) {
            return 0.0;
        }
        double estFlightSec = Range.clip(0.08 + staticDistIn / 330.0, 0.15, 0.70);
        return estFlightSec * velocityLeadScale;
    }

    /** Returns the desired turret angle from odometry (including active velocity lead). */
    private double getDesiredOdometryAngleDeg() {
        return odometry.getLeadTurretAngleToTarget(lastLeadTimeSec);
    }

    /** Returns the desired target angle for this turret (for slaving or telemetry). */
    public double getDesiredTurretDeg() {
        if (master != null && master.isTagVisible()) {
            return Range.clip(master.getDesiredTurretDeg(), -turretLimitDeg, turretLimitDeg);
        }
        if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
            return Range.clip(getDesiredOdometryAngleDeg(), -turretLimitDeg, turretLimitDeg);
        }
        if (tagVisible) {
            return hasTurretEncoder()
                    ? Range.clip(measuredTurretDeg + aimErrorDeg, -turretLimitDeg, turretLimitDeg)
                    : targetTurretDeg;
        }
        return targetTurretDeg;
    }

    // ---------- 2: turn the turret (CRServo + OctoQuad closed-loop, or legacy Servo) ----------

    private void updateTurretMeasurement(double dt) {
        if (turretEncoder == null) {
            return;
        }
        double deg = readRawAngleDeg();
        if (dt >= 0.004 && dt <= 0.25) {
            double instVel = (deg - lastMeasuredTurretDeg) / dt;
            turretVelDegPerSec = 0.6 * turretVelDegPerSec + 0.4 * instVel;
            lastMeasuredTurretDeg = deg;
        } else if (dt > 0.25) {
            turretVelDegPerSec = 0.0;
            lastMeasuredTurretDeg = deg;
        }
        measuredTurretDeg = deg;
        if (Math.abs(measuredTurretDeg) > turretLimitDeg + 35.0) {
            safetyTripped = true;
        }
    }

    private void aim(double dt) {
        updateTurretMeasurement(dt);

        if (turretCRServo != null) {
            aimWithCRServo();
            return;
        }

        // Legacy angular Servo path (if robot config uses Servo instead of CRServo)
        if (master != null) {
            if (master.isTagVisible()) {
                tagVisible = true;
                aimErrorDeg = master.getAimErrorDeg();
                setTurretAngle(master.getTurretDeg());
                lastAimError = 0;
                return;
            } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
                tagVisible = false;
                setTurretAngle(getDesiredOdometryAngleDeg());
                lastAimError = 0;
                return;
            }
        }

        if (!tagVisible) {               // no tag or no aim camera: hold still or use odometry fallback
            if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
                setTurretAngle(getDesiredOdometryAngleDeg());
            }
            lastAimError = 0;
            return;
        }

        double error = aimErrorDeg;
        double derivative = dt > 0 ? (error - lastAimError) / dt : 0;
        double change = Math.abs(error) < aimToleranceDeg ? 0
                : aimKP * error + aimKD * derivative;
        lastAimError = error;

        turretCmdDeg = Range.clip(turretCmdDeg + change, -turretLimitDeg, turretLimitDeg);
        setTurretAngle(turretCmdDeg);
    }

    private void aimWithCRServo() {
        // Manual joystick pan override (e.g. Left Stick X in PollenTurretTeleOp)
        if (!Double.isNaN(manualPanPower)) {
            panSettled = false;
            needsDeployToCenter = false;
            if (Math.abs(measuredTurretDeg) <= turretLimitDeg + 15.0) {
                safetyTripped = false;
            }
            double hwPower = turretServoReversed ? -manualPanPower : manualPanPower;
            sendPanPower(hwPower);
            targetTurretDeg = hasTurretEncoder()
                    ? Range.clip(measuredTurretDeg, -turretLimitDeg, turretLimitDeg) : turretCmdDeg;
            turretCmdDeg = targetTurretDeg;
            panStateLabel = "MANUAL STICK";
            return;
        }

        if (safetyTripped) {
            sendPanPower(0.0);
            panStateLabel = "LIMIT TRIP";
            return;
        }

        double errorDeg;
        boolean hasTarget = false;

        if (master != null) {
            if (master.isTagVisible()) {
                tagVisible = true;
                aimErrorDeg = master.getAimErrorDeg();
                needsDeployToCenter = false;
                if (hasTurretEncoder()) {
                    targetTurretDeg = Range.clip(master.getDesiredTurretDeg(), -turretLimitDeg, turretLimitDeg);
                    errorDeg = targetTurretDeg - measuredTurretDeg;
                    hasTarget = true;
                } else {
                    errorDeg = 0.0;
                }
            } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
                tagVisible = false;
                needsDeployToCenter = false;
                if (hasTurretEncoder()) {
                    targetTurretDeg = Range.clip(getDesiredOdometryAngleDeg(), -turretLimitDeg, turretLimitDeg);
                    errorDeg = targetTurretDeg - measuredTurretDeg;
                    hasTarget = true;
                } else {
                    errorDeg = 0.0;
                }
            } else if (needsDeployToCenter && hasTurretEncoder()) {
                targetTurretDeg = 0.0;
                errorDeg = targetTurretDeg - measuredTurretDeg;
                hasTarget = true;
            } else {
                errorDeg = 0.0;
            }
        } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
            needsDeployToCenter = false;
            if (hasTurretEncoder()) {
                targetTurretDeg = Range.clip(getDesiredOdometryAngleDeg(), -turretLimitDeg, turretLimitDeg);
                errorDeg = targetTurretDeg - measuredTurretDeg;
                hasTarget = true;
            } else {
                errorDeg = 0.0;
            }
        } else if (tagVisible) {
            needsDeployToCenter = false;
            if (hasTurretEncoder()) {
                targetTurretDeg = Range.clip(measuredTurretDeg + aimErrorDeg, -turretLimitDeg, turretLimitDeg);
                errorDeg = targetTurretDeg - measuredTurretDeg;
            } else {
                errorDeg = aimErrorDeg;
            }
            hasTarget = true;
        } else if (needsDeployToCenter && hasTurretEncoder()) {
            targetTurretDeg = 0.0;
            errorDeg = targetTurretDeg - measuredTurretDeg;
            hasTarget = true;
        } else {
            errorDeg = 0.0;
        }

        if (!hasTarget) {
            panSettled = false;
            sendPanPower(0.0);
            panStateLabel = "HOLD (No Tag)";
            return;
        }

        turretCmdDeg = targetTurretDeg;
        double logicalPower = calculateCRServoPanPower(errorDeg);
        if (needsDeployToCenter && panSettled && Math.abs(measuredTurretDeg - targetTurretDeg) <= aimToleranceDeg) {
            needsDeployToCenter = false;
        }

        double hwPower = turretServoReversed ? -logicalPower : logicalPower;
        sendPanPower(hwPower);

        if (panSettled) {
            panStateLabel = "SETTLED";
        } else if (logicalPower == 0.0) {
            panStateLabel = "COAST";
        } else if (needsDeployToCenter) {
            panStateLabel = "DEPLOY 0°";
        } else if (Math.abs(errorDeg) >= panRampEndDeg) {
            panStateLabel = "MAX";
        } else {
            panStateLabel = "TRACK";
        }
    }

    private double calculateCRServoPanPower(double errorDeg) {
        double absDeg = Math.abs(errorDeg);
        double wakeDeg = Math.max(panWakeDeg, aimToleranceDeg + 0.5);
        if (panSettled) {
            if (absDeg <= wakeDeg) {
                return 0.0;
            }
            panSettled = false;
        }
        if (absDeg <= aimToleranceDeg) {
            panSettled = true;
            return 0.0;
        }

        // Predictive lookahead: if real OctoQuad velocity is known, use it; else estimate from last power
        double velDegPerSec;
        if (hasTurretEncoder()) {
            velDegPerSec = turretVelDegPerSec;
        } else {
            double lastLogicalPower = turretServoReversed ? -currentPanPower : currentPanPower;
            velDegPerSec = lastLogicalPower * (360.0 / turretGearRatio);
        }
        double predictedError = errorDeg - velDegPerSec * panLeadTimeSec;
        if (predictedError * errorDeg <= 0.0) {
            return 0.0;
        }

        double span = Math.max(1.0, panRampEndDeg - aimToleranceDeg);
        double t = Range.clip((Math.abs(predictedError) - aimToleranceDeg) / span, 0.0, 1.0);
        double mag = panCreepPower + Math.pow(t, panRampExponent) * (panMaxPower - panCreepPower);
        return Math.signum(errorDeg) * Range.clip(mag, 0.0, 1.0);
    }

    private void sendPanPower(double power) {
        if (turretCRServo == null) {
            currentPanPower = 0.0;
            return;
        }
        double clamped = Range.clip(power, -1.0, 1.0);
        if (Double.isNaN(lastSentPanPower)
                || (clamped == 0.0 && lastSentPanPower != 0.0)
                || Math.abs(clamped - lastSentPanPower) >= panServoCacheThreshold) {
            turretCRServo.setPower(clamped);
            lastSentPanPower = clamped;
        }
        currentPanPower = clamped;
    }

    /**
     * Commands a turret angle (deg, 0 = ahead, + = right).
     * Drives the angular Servo directly in legacy mode, or updates targetTurretDeg in CRServo mode.
     */
    public void setTurretAngle(double deg) {
        turretCmdDeg = Range.clip(deg, -turretLimitDeg, turretLimitDeg);
        targetTurretDeg = turretCmdDeg;
        if (turretServo != null) {
            double units = turretCmdDeg / turretDegPerServoUnit;
            turretServo.setPosition(
                    Range.clip(turretServoCenter + (turretServoReversed ? -units : units), 0, 1));
        }
    }

    // ---------- 3: hood + flywheel ----------

    private void runShot(double dt) {
        if (manualMode) {
            targetHoodDeg = manualHoodDeg;
            targetRpm = flywheelOn ? manualRpm : 0;
        } else if (distanceIn > 0) {
            double[] shot = lookUp(distanceIn);
            targetHoodDeg = shot[0];
            targetRpm = flywheelOn ? shot[1] : 0;
        } else {
            targetRpm = flywheelOn ? idleRpm : 0;      // haven't seen a tag yet
        }
        setHoodAngle(targetHoodDeg);

        if (flywheel == null) {
            return;
        }

        // Flywheel speed from the encoder: ticks per second -> RPM.
        currentRpm = flywheel.getVelocity() / TICKS_PER_REV * 60;
        if (!Double.isNaN(calibrationPower)) {
            currentFlyPower = Range.clip(calibrationPower, 0, 1);
            flywheel.setPower(currentFlyPower);
            flyIntegral = 0;
            lastFlyError = 0;
            return;
        }
        if (targetRpm <= 0) {
            currentFlyPower = 0;
            flywheel.setPower(0);
            flyIntegral = 0;
            lastFlyError = 0;
            return;
        }
        double safeDt = Range.clip(dt, 0.0, 0.05);
        double powerCap = Range.clip(maxFlywheelPower, 0.0, 1.0);
        double error = targetRpm - currentRpm;
        double derivative = safeDt > 0 ? (error - lastFlyError) / safeDt : 0;
        lastFlyError = error;

        // Slower upward slew above initial spin-up when targeting higher RPMs to avoid brownouts.
        double highFrac = currentFlyPower < 0.45
                ? 0.0
                : Range.clip((Math.max(currentRpm, targetRpm) - flyHighRpmThreshold) / 2300.0, 0.0, 1.0);
        double maxUpRate = flyLowSlewPerSec + highFrac * (flyHighSlewPerSec - flyLowSlewPerSec);
        double maxStep = safeDt > 0 ? maxUpRate * safeDt : 0.02;

        // Conditional integration anti-windup: freeze integral when saturated or slew-limited.
        double rawUnclamped = flyKF * targetRpm + flyKP * error + flyKI * flyIntegral + flyKD * derivative;
        double desiredPower = Range.clip(rawUnclamped, 0.0, powerCap);
        boolean slewLimited = desiredPower > currentFlyPower + maxStep;
        boolean saturatedHigh = (rawUnclamped >= powerCap || slewLimited) && error > 0;
        boolean saturatedLow = rawUnclamped <= 0.0 && error < 0;
        if (!saturatedHigh && !saturatedLow) {
            flyIntegral = Range.clip(flyIntegral + error * safeDt, -1000, 1000);
            rawUnclamped = flyKF * targetRpm + flyKP * error + flyKI * flyIntegral + flyKD * derivative;
            desiredPower = Range.clip(rawUnclamped, 0.0, powerCap);
            slewLimited = desiredPower > currentFlyPower + maxStep;
        }

        double nextPower = slewLimited ? currentFlyPower + maxStep : desiredPower;
        currentFlyPower = Range.clip(nextPower, 0.0, powerCap);   // never run backwards to slow down
        flywheel.setPower(currentFlyPower);
    }

    /** Public wrapper to query {hood deg, RPM} from shotTable at a given distance (in). */
    public double[] lookUpShot(double distance) {
        return lookUp(distance);
    }

    /** Find {hood deg, RPM} for a distance by blending the two nearest rows of shotTable. */
    private double[] lookUp(double distance) {
        double[][] t = shotTable;
        if (distance <= t[0][0]) return new double[]{t[0][1], t[0][2]};
        for (int i = 1; i < t.length; i++) {
            if (distance <= t[i][0]) {
                double f = (distance - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
                return new double[]{t[i - 1][1] + f * (t[i][1] - t[i - 1][1]),
                                    t[i - 1][2] + f * (t[i][2] - t[i - 1][2])};
            }
        }
        double[] last = t[t.length - 1];
        return new double[]{last[1], last[2]};
    }

    public void setHoodAngle(double deg) {
        targetHoodDeg = Range.clip(deg, hoodMinDeg, hoodMaxDeg);

        // Degrees the hood moves relative to the reference base angle:
        double deltaHoodDeg = targetHoodDeg - hoodBaseDeg;

        // Degrees the servo shaft must rotate, accounting for gear ratio:
        double deltaServoDeg = deltaHoodDeg * hoodGearRatio;

        // Convert servo degrees to servo position units (0.0 to 1.0):
        double deltaUnits = deltaServoDeg / hoodServoTotalDeg;

        double servoPos = hoodServoAtBase + (hoodServoReversed ? -deltaUnits : deltaUnits);
        double minPos = Range.clip(hoodServoMinPos, 0.0, 1.0);
        double maxPos = Range.clip(hoodServoMaxPos, minPos, 1.0);
        hoodServoPos = Range.clip(servoPos, minPos, maxPos);
        if (hoodServo != null) {
            hoodServo.setPosition(hoodServoPos);
        }
    }

    /** Expand REV Hub PWM pulse limits (e.g. 500-2500 us) so goBILDA 300-deg servos use full range. */
    public static void configureServoPwmRange(Servo servo, double minUs, double maxUs) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(minUs, maxUs));
        }
    }

    public void setHoodGearRatio(double ratio) {
        this.hoodGearRatio = ratio;
    }

    public double getHoodGearRatio() {
        return hoodGearRatio;
    }

    // ======================= PUBLIC API =======================

    /**
     * True when it's safe to feed a ball: flywheel at speed, and aimed.
     * With OctoQuad encoders, checks that the measured turret angle matches target within tolerance.
     */
    public boolean readyToShoot() {
        boolean aimed;
        if (manualMode) {
            aimed = true;
        } else if (master != null) {
            if (master.isTagVisible()) {
                aimed = hasTurretEncoder()
                        ? !needsDeployToCenter && Math.abs(targetTurretDeg - measuredTurretDeg) <= aimToleranceDeg
                        : Math.abs(master.getAimErrorDeg()) < aimToleranceDeg;
            } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
                aimed = hasTurretEncoder()
                        ? !needsDeployToCenter && Math.abs(targetTurretDeg - measuredTurretDeg) <= aimToleranceDeg
                        : Math.abs(turretCmdDeg - getDesiredOdometryAngleDeg()) < aimToleranceDeg;
            } else {
                aimed = false;
            }
        } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
            aimed = hasTurretEncoder()
                    ? !needsDeployToCenter && Math.abs(targetTurretDeg - measuredTurretDeg) <= aimToleranceDeg
                    : Math.abs(turretCmdDeg - getDesiredOdometryAngleDeg()) < aimToleranceDeg;
        } else if (aimCam != null) {
            aimed = tagVisible && !needsDeployToCenter && Math.abs(aimErrorDeg) <= aimToleranceDeg;
        } else {
            aimed = true;
        }
        boolean hasValidDistance = manualMode || distanceIn > 0;
        return isAtTargetRpm() && aimed && hasValidDistance;
    }

    /** True when the flywheel is enabled and within {@link #rpmTolerance} of its goal RPM. */
    public boolean isAtTargetRpm() {
        return flywheelOn && targetRpm > 0
                && Math.abs(targetRpm - currentRpm) <= rpmTolerance;
    }

    /** Attach Pinpoint odometry computer to provide geometric localization for shooting and aim. */
    public void setOdometry(PinpointOdometry odometry) {
        this.odometry = odometry;
    }

    /**
     * When true, Pinpoint odometry is primary and AprilTag cameras are used only as fallback.
     * When false (default), AprilTag cameras are primary and Pinpoint is fallback.
     */
    public void setOdometryPrimary(boolean primary) {
        this.odometryPrimary = primary;
    }

    public boolean isOdometryPrimary() {
        return odometryPrimary;
    }

    public boolean isUsingOdometryFallback() {
        return usingOdometryFallback;
    }

    /** True when the distance is farther than the last row in the shot table (low accuracy). */
    public boolean isTooFar() {
        return distanceIn > 0 && shotTable.length > 0
                && distanceIn > shotTable[shotTable.length - 1][0];
    }

    // ======================= AUTO-SHOOTING CONSTRAINTS =======================
    /** Maximum distance (inches) for reliable auto-shots into the hive basket (~8 ft). */
    public static double MAX_AUTO_SHOOT_DISTANCE_IN = 96.0;

    /** Minimum distance (inches) to prevent shooting inside or under the hive rim. */
    public static double MIN_AUTO_SHOOT_DISTANCE_IN = 32.0;

    /** Maximum turret rotation angle (degrees) relative to robot forward to prevent oblique/rim shots. */
    public static double MAX_AUTO_TURRET_ANGLE_DEG  = 45.0;

    /**
     * Checks if target distance and turret alignment satisfy the auto-shooting window
     * (without requiring flywheel speed yet, so TeleOp can prioritize turret spin-up).
     */
    public boolean isInShootGeometry() {
        if (manualMode) return true;
        boolean distOk = distanceIn >= MIN_AUTO_SHOOT_DISTANCE_IN
                      && distanceIn <= MAX_AUTO_SHOOT_DISTANCE_IN
                      && !isTooFar();
        double activeAngleDeg = getTurretDeg();
        boolean turretAngleOk = Math.abs(activeAngleDeg) <= MAX_AUTO_TURRET_ANGLE_DEG;
        boolean aimOk = (usingOdometryFallback && odometry != null && odometry.isPoseValid())
                ? Math.abs(activeAngleDeg - getDesiredOdometryAngleDeg()) <= aimToleranceDeg
                : (aimCam == null || (tagVisible && Math.abs(aimErrorDeg) <= aimToleranceDeg));
        return distOk && turretAngleOk && aimOk;
    }

    /**
     * Checks if the turret is in an ideal range and orientation to ensure
     * shots accurately land and stay inside the hive basket.
     */
    public boolean inIdealShootingWindow() {
        return isInShootGeometry() && readyToShoot();
    }

    public void setFlywheelOn(boolean on) { flywheelOn = on; }
    public boolean isFlywheelOn()         { return flywheelOn; }
    /** Cap maximum flywheel power [0..1] (e.g., to prioritize battery energy to swerve while driving). */
    public void setMaxFlywheelPower(double maxPower) { maxFlywheelPower = Range.clip(maxPower, 0.0, 1.0); }
    public double getMaxFlywheelPower()              { return maxFlywheelPower; }
    /** Temporarily override flywheel PIDF with raw open-loop power [0..1] for calibration. */
    public void setCalibrationPower(double power) { calibrationPower = Range.clip(power, 0.0, 1.0); }
    public void clearCalibrationPower()           { calibrationPower = Double.NaN; }
    /** Manually command CRServo pan power [-1, 1] (+ = right), bypassing closed-loop aim. */
    public void setManualPanPower(double power)   { manualPanPower = Range.clip(power, -1.0, 1.0); }
    public void clearManualPanPower()             { manualPanPower = Double.NaN; }
    public void setManualMode(boolean on) { manualMode = on; }
    public boolean isManualMode()         { return manualMode; }
    public void setManualShot(double rpm, double hoodDeg) {
        manualRpm     = Range.clip(rpm, 0, MOTOR_FREE_RPM);
        manualHoodDeg = Range.clip(hoodDeg, hoodMinDeg, hoodMaxDeg);
    }
    public double getManualRpm()     { return manualRpm; }
    public double getManualHoodDeg() { return manualHoodDeg; }

    public String  getServoName()            { return turretServoName; }
    public boolean hasAimCamera()            { return aimCam != null; }
    public boolean isTagVisible()            { return tagVisible; }
    /** Which cluster the turret is currently locked onto, or null if none. */
    public String  getClusterName()          { return clusterName; }
    public double  getAimErrorDeg()          { return aimErrorDeg; }
    public double  getDistanceIn()           { return distanceIn; }
    public double  getLeadTimeSec()          { return usingOdometryFallback ? lastLeadTimeSec : 0.0; }
    public double  getTargetRpm()            { return targetRpm; }
    public double  getCurrentRpm()           { return currentRpm; }
    public double  getFlywheelPower()        { return currentFlyPower; }
    public double  getTargetHoodDeg()        { return targetHoodDeg; }
    public boolean hasHoodServo()            { return hoodServo != null; }
    public double  getHoodServoPosition()    { return hoodServoPos; }
    /** Short telemetry status for the hood servo ("Srv 0.50" or "NO SERVO"). */
    public String  getHoodServoStatus() {
        return hoodServo != null ? String.format(Locale.US, "Srv %.2f", hoodServoPos) : "NO SERVO";
    }
    public boolean hasTurretEncoder()        { return turretEncoder != null; }
    public int     getTurretRawTicks()       { return turretEncoder != null ? turretEncoder.getPosition() : 0; }
    public double  getMeasuredTurretDeg()    { return measuredTurretDeg; }
    public double  getTargetTurretDeg()      { return targetTurretDeg; }
    public double  getTurretPanPower()       { return currentPanPower; }
    public String  getTurretPanState()       { return panStateLabel; }
    public boolean isTurretSettled()         { return panSettled; }
    public boolean isTurretSafetyTripped()   { return safetyTripped; }
    /** Current turret angle in degrees (measured via OctoQuad encoder when present, else commanded). */
    public double  getTurretDeg()            { return turretEncoder != null ? measuredTurretDeg : turretCmdDeg; }

    public void stop() {
        flywheelOn = false;
        currentFlyPower = 0;
        manualPanPower = Double.NaN;
        sendPanPower(0.0);
        if (flywheel != null) {
            flywheel.setPower(0);
        }
    }
}

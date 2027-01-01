package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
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
            { 36, 27, 2850},   // mostly untested
            { 48, 19.0, 2900},   // mostly untested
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
            { 36, 27, 3150},   // mostly untested
            { 48, 27, 3200},   // mostly untested
            { 60, 30, 3350},   // 74%
            { 72, 33, 3400},   // 92%
            { 84, 38.0, 3500},   // 94%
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
    public double cameraSideOffsetIn = 0.0;    // lateral camera mount offset from shooter (+ = right)
    public double cameraAimTrimDeg = 0.0;      // fixed yaw trim on top of side-mount parallax
    public double mountForwardIn = 0.0;        // turret center offset from robot center (+ = forward)
    public double mountRightIn   = 0.0;        // turret center offset from robot center (+ = right)
    public int    targetHiveNumber = 0;        // 0 = any alliance Hive, 1 or 2 = restrict to that Hive

    // ======================= AIMING (turret left/right, CRServo + OctoQuad) =======================

    public double  aimToleranceDeg        = 2.5;         // "close enough" to shoot (also pan settle band)
    public double  aimOffsetDeg           = 0.0;         // TUNE: aim left/right of the tag if shots drift sideways

    // CRServo + REV Through-Bore Encoder (via OctoQuad) closed-loop pan control:
    public int     turretEncoderChannel   = -1;          // OctoQuad channel (4=Nectar, 5=Pollen)
    public double  turretGearRatio        = 90.0 / 33.0; // 33T encoder/servo shaft -> 90T turret
    public boolean turretEncoderReversed  = false;       // flip if turning turret RIGHT makes measured angle DECREASE
    public boolean turretServoReversed    = false;       // flip if positive pan power turns turret LEFT instead of RIGHT
    public double  turretStartAngleDeg    = 90.0;        // starts parallel to bumpers (+90 deg right) turning R->L to 0 deg
    public double  turretLimitDeg         = 140.0;       // max travel either side of straight ahead (0 deg; ±140° = 280° total wrap)
    public boolean deployToCenterOnStart  = true;        // swing right-to-left (+90 to 0 deg) on start when no tag/odometry yet

    // Smooth Two-Zone CRServo approach curve (matching TwoZoneSwerveDrive, with settle/wake hysteresis):
    public double  panMaxPower            = 0.65;        // max CRServo power in fast zone (|error| >= panRampEndDeg)
    public double  panApproachPower       = 0.36;        // max CRServo power entering approach zone (< panRampEndDeg)
    public double  panCreepPower          = 0.22;        // min CRServo power outside tolerance to overcome stiction
    public double  panRampEndDeg          = 25.0;        // error angle (deg) where fast zone transitions into approach ramp
    public double  panRampExponent        = 1.0;         // >=1 softens deceleration near target
    public double  panWakeDeg             = 5.0;         // Schmitt-trigger wake threshold after settling (prevents hunting)
    public double  panLeadTimeSec         = 0.025;       // lookahead (s) inside close braking window to counter servo/I2C lag
    public double  panServoCacheThreshold = 0.005;       // min delta before sending new CRServo PWM write
    public double  panStallTimeoutSec     = 1.20;        // cut pan power if >=0.25 command produces <3 deg motion
    public double  panStallMinMoveDeg     = 3.0;         // minimum encoder movement to reset stall watchdog
    public double  panWrongWayTripDeg     = 6.0;         // cut pan power if >=0.25 command moves encoder away from target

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
    public boolean flywheelVoltageCompEnabled = true;
    public double flywheelNominalVoltage      = 12.5;
    public double flywheelRecoverySlewBypassFrac = 0.72; // bypass spin-up slew limit once near target RPM
    public double flywheelBangBangBandRpm        = 220.0; // instant full recovery torque when spun up and below band
    public double panOmegaFeedforwardGain      = 1.0 / 180.0; // turret power per deg/s of chassis CCW spin
    public double panOmegaMaxFeedforward       = 0.35;

    // ======================= HOOD & GEAR RATIO =======================

    // Plan A: goBILDA 300-deg servo in angular Servo mode (500-2500 us PWM),
    // mechanically indexed with servo at 0.50 when hood is at hoodBaseDeg (halfway).
    // TUNE: hood angle = the angle the ball LEAVES at (0 = flat, 90 = straight up).
    public double hoodMinDeg  = 12.0;          // min launch angle (soft limit)
    public double hoodMaxDeg  = 42.0;          // max launch angle (soft limit)
    public double hoodInitDeg = 27.0;          // starting hood angle on init() (27 = halfway)
    public boolean fixedHood  = false;         // true = physical hood locked at hoodInitDeg (never drive hoodServo)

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
    private double  flywheelRpmOffset = 0.0;
    private double  hoodAngleOffsetDeg = 0.0;
    private double  calculatedRpm = 0.0;
    private double  calculatedHoodDeg = 27.0;
    private boolean manualPanSoftLimit = false;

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
    private String  safetyTripReason = "LIMIT TRIP";
    private final ElapsedTime panWatchdogTimer = new ElapsedTime();
    private double  panWatchdogStartDeg = 0;
    private boolean panWatchdogArmed = false;
    private boolean panHoldAtStart = false;
    private boolean returnToCenter = false;
    private double  manualPanPower = Double.NaN;
    private double  distanceIn   = -1;       // -1 = never seen a tag
    private double  targetRpm = 0, currentRpm = 0, currentFlyPower = 0, targetHoodDeg = 27.0;
    private double  hoodServoPos = 0.50;
    private double  flyIntegral = 0, lastFlyError = 0;
    private double  maxFlywheelPower = 1.0;
    private double  calibrationPower = Double.NaN;
    private boolean flywheelSpunUp = false;
    private double  lastSentFlyPower = Double.NaN;
    private double  lastSentHoodPos = Double.NaN;
    private VoltageSensor voltageSensor = null;
    private double  cachedVoltage = 12.5;
    private static final double FLY_POWER_CACHE_THRESHOLD = 0.003;
    private static final double HOOD_SERVO_CACHE_THRESHOLD = 0.002;

    private PinpointOdometry odometry = null;
    private boolean odometryPrimary = false;
    private boolean usingOdometryFallback = false;
    private Turret master = null;
    private boolean stationaryPan = false;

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
        Turret t = new Turret("nectarTurret", "nectarFlywheel", "nectarHood",
                SwerveDriveV2.NECTAR_ENCODER_CHANNEL, NECTAR_SHOT_TABLE);
        t.mountForwardIn = 6.0; // front of robot (+6" from center)
        t.flywheelReversed = false; // FORWARD motor direction (matches Pollen)
        return t;
    }

    /**
     * Convenience: stationary Nectar shooter (flywheel + mechanically fixed hood, bolted facing
     * +90 deg RIGHT of robot forward with no pan servo or pan encoder; driver/auto-align aims robot).
     */
    public static Turret stationaryNectar() {
        Turret t = new Turret("nectarStationary", "nectarFlywheel", "nectarHood", -1, NECTAR_SHOT_TABLE);
        t.mountForwardIn = 3.5;       // ~6 in back from robot front (~9.5 in extent), centered in X (0 in right)
        t.mountRightIn = 0.0;
        t.stationaryPan = true;
        t.fixedHood = true;
        t.hoodInitDeg = 42.0;         // fixed physical launch angle estimate (update once measured on robot)
        t.turretStartAngleDeg = 90.0; // static shooter fixed facing +90 deg RIGHT of robot forward
        t.deployToCenterOnStart = false;
        t.turretLimitDeg = 0.0;
        t.aimToleranceDeg = 3.5;      // practical chassis-turn aim window for stationary right shooter
        t.flywheelReversed = false;   // FORWARD motor direction (matches Pollen)
        return t;
    }

    /** Default Pollen start angle (deg, + = right) tucked parallel to frame, trimmed from 90 to 85 to counter overshoot. */
    public static final double POLLEN_START_ANGLE_DEG = 85.0;

    /** Convenience: create the Pollen turret (small yellow ball, rear turret). */
    public static Turret pollen() {
        Turret t = new Turret("pollenTurret", "pollenFlywheel", "pollenHood",
                SwerveDriveV2.POLLEN_ENCODER_CHANNEL, POLLEN_SHOT_TABLE);
        t.mountForwardIn = -4.0;                  // 13.5" back from ~9.5" front bumper -> -4.0" behind center
        t.turretStartAngleDeg = POLLEN_START_ANGLE_DEG; // starts tucked +85 deg RIGHT, turning right-to-left (+85 -> 0 forward)
        t.flywheelReversed = false;               // FORWARD motor direction for Pollen flywheel
        t.turretServoReversed = false; // -hwPower turns CCW/left (+90 -> 0), +hwPower turns CW/right
        t.turretEncoderReversed = true;// REV Through-Bore on OctoQuad Ch5 decreases ticks on CW (+angle), matching SwerveDriveV2
        t.hoodServoReversed = true;    // increasing hood angle requires reversed servo travel on Pollen
        t.hoodGearRatio = (21.0 / 12.0) * 3.0; // 3x scale (5.25:1) so servo moves 3x further per deg without overshooting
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

        if (stationaryPan || turretServoName == null) {
            turretCRServo = null;
            turretServo = null;
            turretEncoder = null;
        } else {
            turretCRServo = hardwareMap.tryGet(CRServo.class, turretServoName);
            if (turretCRServo != null) {
                turretCRServo.setDirection(CRServo.Direction.FORWARD);
                if (turretCRServo instanceof PwmControl) {
                    ((PwmControl) turretCRServo).setPwmEnable();
                }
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
                    try {
                        if (turretEncoderChannel >= 4
                                && octoquad.getChannelBankConfig() != OctoQuad.ChannelBankConfig.ALL_QUADRATURE) {
                            octoquad.setChannelBankConfig(OctoQuad.ChannelBankConfig.ALL_QUADRATURE);
                        }
                    } catch (Exception ignored) { }
                    turretEncoder = new SwerveDriveV2.OctoQuadEncoder(octoquad, turretEncoderChannel);
                }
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

        try {
            if (hardwareMap.voltageSensor.iterator().hasNext()) {
                voltageSensor = hardwareMap.voltageSensor.iterator().next();
                double v = voltageSensor.getVoltage();
                if (Double.isFinite(v) && v >= 8.0 && v <= 15.0) {
                    cachedVoltage = v;
                }
            }
        } catch (Exception ignored) {
            voltageSensor = null;
        }

        if (fixedHood || hoodServoName == null) {
            hoodServo = null;
            targetHoodDeg = Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg);
            hoodServoPos = 0.50;
        } else {
            hoodServo = hardwareMap.tryGet(Servo.class, hoodServoName);
            configureServoPwmRange(hoodServo, hoodPwmMinUs, hoodPwmMaxUs);
            targetHoodDeg = Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg);
            setHoodAngle(targetHoodDeg);
        }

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
        safetyTripReason = "LIMIT TRIP";
        panHoldAtStart = false;
        returnToCenter = false;
        turretVelDegPerSec = 0;

        if (stationaryPan) {
            double fixedDeg = turretStartAngleDeg;
            measuredTurretDeg = fixedDeg;
            lastMeasuredTurretDeg = fixedDeg;
            targetTurretDeg = fixedDeg;
            turretCmdDeg = fixedDeg;
            needsDeployToCenter = false;
            panStateLabel = formatFixedPanLabel();
            resetPanWatchdog();
            return;
        }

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
                panStateLabel = deployToCenterOnStart
                        ? String.format(Locale.US, "READY(%+.0f)", turretStartAngleDeg)
                        : "IDLE";
            }
        } else {
            measuredTurretDeg = 0.0;
            lastMeasuredTurretDeg = 0.0;
            targetTurretDeg = 0.0;
            turretCmdDeg = 0.0;
            needsDeployToCenter = false;
            panStateLabel = turretCRServo != null ? "NO ENCODER" : "SERVO";
        }
        resetPanWatchdog();
    }

    /** Clears a stall/limit safety trip and resets the stall watchdog. */
    public void clearSafetyTrip() {
        safetyTripped = false;
        safetyTripReason = "LIMIT TRIP";
        panSettled = false;
        resetPanWatchdog();
    }

    /** Attaches a VoltageSensor directly (for unit tests without HardwareMap). */
    public void attachVoltageSensorForTest(VoltageSensor sensor) {
        this.voltageSensor = sensor;
    }
    /** Returns true if a saved Auto->TeleOp zero exists for the given turret name. */
    public static boolean hasSavedTurretZero(String turretServoName) {
        return savedZeroTicks.containsKey(turretServoName);
    }

    /** Returns true if any turret zero has been saved from Autonomous. */
    public static boolean hasAnySavedTurretZero() {
        return !savedZeroTicks.isEmpty();
    }

    /** Clears all saved Auto->TeleOp turret zeros (call when resetting robot back to start angle). */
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
        if (stationaryPan) {
            double fixedDeg = turretStartAngleDeg;
            measuredTurretDeg = fixedDeg;
            targetTurretDeg = fixedDeg;
            turretCmdDeg = fixedDeg;
            needsDeployToCenter = false;
            panStateLabel = formatFixedPanLabel();
            return;
        }
        if (turretEncoder != null) {
            zeroEncoderAtAngle(turretStartAngleDeg, saveForNextOpMode);
            needsDeployToCenter = deployToCenterOnStart;
            targetTurretDeg = deployToCenterOnStart ? 0.0 : turretStartAngleDeg;
            turretCmdDeg = targetTurretDeg;
            panStateLabel = deployToCenterOnStart ? "DEPLOY 0°" : "IDLE";
            resetPanWatchdog();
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
        if (stationaryPan) {
            double fixedDeg = turretStartAngleDeg;
            measuredTurretDeg = fixedDeg;
            targetTurretDeg = fixedDeg;
            turretCmdDeg = fixedDeg;
            needsDeployToCenter = false;
            safetyTripped = false;
            panStateLabel = formatFixedPanLabel();
            return;
        }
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
        safetyTripReason = "LIMIT TRIP";
        needsDeployToCenter = false;
        panHoldAtStart = false;
        returnToCenter = false;
        resetPanWatchdog();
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

        if (voltageSensor != null) {
            try {
                double v = voltageSensor.getVoltage();
                if (Double.isFinite(v) && v >= 8.0 && v <= 15.0) {
                    cachedVoltage = 0.8 * cachedVoltage + 0.2 * v;
                }
            } catch (Exception ignored) {}
        }

        readCameras(alliance);
        aim(dt);
        runShot(dt);
    }

    // ---------- 1: find the cluster, read aim error and distance ----------

    private void readCameras(String alliance) {
        tagVisible  = false;
        clusterName = null;
        lastLeadTimeSec = 0.0;

        if (odometryPrimary && tryUseOdometry()) {
            return;
        }

        // Find which cluster of tags is visible, filtered by alliance (and targetHiveNumber if set).
        // Try the aim camera first; fall back to the distance camera.
        int[] targetTagIds = null;

        if (aimCam != null) {
            TagClusters.Result cluster = TagClusters.identify(aimCam.getBlocks(), alliance, targetHiveNumber);
            if (cluster.name != null) {
                clusterName  = cluster.name;
                targetTagIds = cluster.tagIds;
            }
        }
        if (targetTagIds == null && distanceCam != null) {
            TagClusters.Result cluster = TagClusters.identify(distanceCam.getBlocks(), alliance, targetHiveNumber);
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

        // Aim: from the camera on this turret. tx = how far left/right the tag is.
        if (aimCam != null) {
            TagCamera.Tag tag = aimCam.findFirstTag(targetTagIds);
            if (tag != null) {
                tagVisible = true;
                if (cameraSideOffsetIn != 0.0) {
                    double effDist = distanceIn > 0 ? distanceIn : 60.0;
                    aimOffsetDeg = Math.toDegrees(Math.atan2(-cameraSideOffsetIn, effDist)) + cameraAimTrimDeg;
                }
                double rawAimErr = tag.txDeg - aimOffsetDeg;
                rawAimErr += computeVisionLeadDeltaDeg(rawAimErr);
                aimErrorDeg = rawAimErr;
                lastTagSeenTimer.reset();
            }
        }
    }

    /** Computes angular velocity-lead correction (deg) during Vision tracking when Pinpoint velocity is valid. */
    private double computeVisionLeadDeltaDeg(double rawAimErrDeg) {
        if (!velocityLeadEnabled || velocityLeadScale <= 0.0 || odometry == null || !odometry.isPoseValid()) {
            return 0.0;
        }
        double dist = distanceIn > 0 ? distanceIn : 60.0;
        double leadSec = computeLeadTimeSec(dist);
        if (leadSec <= 0.0) {
            return 0.0;
        }
        double[] vel = odometry.getTurretFieldVelocity(mountForwardIn, mountRightIn);
        if (Math.hypot(vel[0], vel[1]) < 2.0) {
            return 0.0;
        }
        double turretAbsDeg = hasTurretEncoder() ? (measuredTurretDeg + rawAimErrDeg) : (turretCmdDeg + rawAimErrDeg);
        // Field angle of target: robotHeadingDeg - turretRelativeDeg (CCW from +X)
        double targetFieldRad = Math.toRadians(odometry.getHeadingDeg() - turretAbsDeg);
        double ux = Math.cos(targetFieldRad);
        double uy = Math.sin(targetFieldRad);
        // Component of turret velocity perpendicular to target line-of-sight (+90 deg CCW from u)
        double vPerp = -vel[0] * uy + vel[1] * ux;
        lastLeadTimeSec = leadSec;
        return Range.clip(Math.toDegrees(Math.atan2(vPerp * leadSec, Math.max(12.0, dist))), -25.0, 25.0);
    }

    /** Updates distance and aim error from Pinpoint odometry when valid (with 2-pass velocity lead). */
    private boolean tryUseOdometry() {
        if (odometry == null || !odometry.isPoseValid()) {
            return false;
        }
        double staticDist = odometry.getDistanceToTargetFrom(mountForwardIn, mountRightIn);
        if (!Double.isFinite(staticDist)) {
            return false;
        }
        // Two-pass flight-time refinement so lead uses the lead-compensated distance.
        double leadSec = computeLeadTimeSec(staticDist);
        double passOneDist = odometry.getLeadDistanceToTargetFrom(leadSec, mountForwardIn, mountRightIn);
        if (Double.isFinite(passOneDist)) {
            leadSec = computeLeadTimeSec(passOneDist);
        }
        double odoDist = odometry.getLeadDistanceToTargetFrom(leadSec, mountForwardIn, mountRightIn);
        double odoAngle = odometry.getLeadTurretAngleToTargetFrom(leadSec, mountForwardIn, mountRightIn);
        if (!Double.isFinite(odoDist) || !Double.isFinite(odoAngle)) {
            return false;
        }
        lastLeadTimeSec = leadSec;
        distanceIn = odoDist + distanceOffsetIn;
        usingOdometryFallback = true;
        if (stationaryPan) {
            aimErrorDeg = FieldConstants.normalizeDeg180(odoAngle - turretStartAngleDeg);
        } else {
            aimErrorDeg = hasTurretEncoder() ? (odoAngle - measuredTurretDeg) : (odoAngle - turretCmdDeg);
        }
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
        return odometry.getLeadTurretAngleToTargetFrom(lastLeadTimeSec, mountForwardIn, mountRightIn);
    }

    /** Computes {slaveDistIn, slaveAngleDeg} from master's vision target accounting for mount parallax. */
    private double[] computeSlaveFromMaster() {
        double masterDist = master.getDistanceIn();
        double masterDeg = master.getDesiredUnclippedTurretDeg();
        if (masterDist <= 0 || (mountForwardIn == master.mountForwardIn && mountRightIn == master.mountRightIn)) {
            return new double[]{masterDist, masterDeg};
        }
        double mRad = Math.toRadians(masterDeg);
        double targetFwd = master.mountForwardIn + masterDist * Math.cos(mRad);
        double targetRight = master.mountRightIn + masterDist * Math.sin(mRad);
        double df = targetFwd - mountForwardIn;
        double dr = targetRight - mountRightIn;
        double slaveDist = Math.hypot(df, dr);
        double slaveDeg = Math.toDegrees(Math.atan2(dr, df));
        return new double[]{slaveDist, slaveDeg};
    }

    /** Returns the desired UNCLIPPED target angle for this turret (used by readyToShoot limit checks). */
    public double getDesiredUnclippedTurretDeg() {
        if (master != null && master.isTagVisible()) {
            return computeSlaveFromMaster()[1];
        }
        if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
            return getDesiredOdometryAngleDeg();
        }
        if (tagVisible) {
            if (stationaryPan) return FieldConstants.normalizeDeg180(turretStartAngleDeg + aimErrorDeg);
            return hasTurretEncoder() ? (measuredTurretDeg + aimErrorDeg) : targetTurretDeg;
        }
        return targetTurretDeg;
    }

    /** Returns the desired target angle for this turret, clipped to soft limits. */
    public double getDesiredTurretDeg() {
        if (stationaryPan) {
            return turretStartAngleDeg;
        }
        return Range.clip(getDesiredUnclippedTurretDeg(), -turretLimitDeg, turretLimitDeg);
    }

    private String formatFixedPanLabel() {
        double deg = FieldConstants.normalizeDeg180(turretStartAngleDeg);
        if (Math.abs(deg) < 0.05) {
            return "FIXED 0°";
        }
        return String.format(Locale.US, "FIXED %+.0f°", deg);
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
            safetyTripReason = "LIMIT TRIP";
        }
    }

    private void resetPanWatchdog() {
        panWatchdogArmed = false;
        panWatchdogTimer.reset();
        panWatchdogStartDeg = measuredTurretDeg;
    }

    private void aim(double dt) {
        if (stationaryPan) {
            double fixedDeg = turretStartAngleDeg;
            measuredTurretDeg = fixedDeg;
            targetTurretDeg = fixedDeg;
            turretCmdDeg = fixedDeg;
            needsDeployToCenter = false;
            safetyTripped = false;
            currentPanPower = 0.0;
            lastAimError = 0.0;
            panStateLabel = formatFixedPanLabel();
            if (!usingOdometryFallback && master != null && master.isTagVisible()) {
                double[] slaveTarget = computeSlaveFromMaster();
                if (slaveTarget[0] > 0) {
                    distanceIn = slaveTarget[0];
                }
                tagVisible = true;
                aimErrorDeg = FieldConstants.normalizeDeg180(slaveTarget[1] - fixedDeg);
            }
            return;
        }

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
        // Manual joystick pan override (e.g. Left Stick X in PollenTurretTeleOp / ManualDualControllerTeleOp)
        if (!Double.isNaN(manualPanPower)) {
            panSettled = false;
            needsDeployToCenter = false;
            if (Math.abs(measuredTurretDeg) <= turretLimitDeg + 15.0) {
                safetyTripped = false;
                safetyTripReason = "LIMIT TRIP";
            }
            resetPanWatchdog();
            double cmdPower = manualPanPower;
            String label = Math.abs(cmdPower) > 1e-4 ? "MANUAL STICK" : "MANUAL HOLD";
            if (manualPanSoftLimit && hasTurretEncoder() && cmdPower != 0.0) {
                if (measuredTurretDeg >= turretLimitDeg && cmdPower > 0.0) {
                    cmdPower = 0.0;
                    label = "MANUAL LIM+";
                } else if (measuredTurretDeg <= -turretLimitDeg && cmdPower < 0.0) {
                    cmdPower = 0.0;
                    label = "MANUAL LIM-";
                }
            }
            double hwPower = turretServoReversed ? -cmdPower : cmdPower;
            sendPanPower(hwPower);
            targetTurretDeg = hasTurretEncoder()
                    ? Range.clip(measuredTurretDeg, -turretLimitDeg, turretLimitDeg) : turretCmdDeg;
            turretCmdDeg = targetTurretDeg;
            panStateLabel = label;
            return;
        }

        if (safetyTripped) {
            sendPanPower(0.0);
            panStateLabel = safetyTripReason;
            return;
        }

        if (panHoldAtStart) {
            panSettled = false;
            resetPanWatchdog();
            sendPanPower(0.0);
            panStateLabel = "HOLD (Wall Clear)";
            return;
        }

        double errorDeg;
        boolean hasTarget = false;

        if (returnToCenter && hasTurretEncoder()) {
            needsDeployToCenter = false;
            targetTurretDeg = 0.0;
            errorDeg = targetTurretDeg - measuredTurretDeg;
            hasTarget = true;
        } else if (master != null) {
            if (master.isTagVisible()) {
                double[] slaveTarget = computeSlaveFromMaster();
                if (slaveTarget[0] > 0) {
                    distanceIn = slaveTarget[0];
                }
                tagVisible = true;
                needsDeployToCenter = false;
                if (hasTurretEncoder()) {
                    targetTurretDeg = Range.clip(slaveTarget[1], -turretLimitDeg, turretLimitDeg);
                    errorDeg = targetTurretDeg - measuredTurretDeg;
                    aimErrorDeg = slaveTarget[1] - measuredTurretDeg;
                    hasTarget = true;
                } else {
                    aimErrorDeg = master.getAimErrorDeg();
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
            resetPanWatchdog();
            sendPanPower(0.0);
            panStateLabel = "HOLD (No Tag)";
            return;
        }

        turretCmdDeg = targetTurretDeg;
        double logicalPower = calculateCRServoPanPower(errorDeg);
        if (needsDeployToCenter && panSettled && Math.abs(measuredTurretDeg - targetTurretDeg) <= aimToleranceDeg) {
            needsDeployToCenter = false;
        }

        if (!hasTurretEncoder() || Math.abs(logicalPower) < 0.25) {
            resetPanWatchdog();
        } else if (!panWatchdogArmed) {
            panWatchdogTimer.reset();
            panWatchdogStartDeg = measuredTurretDeg;
            panWatchdogArmed = true;
        } else {
            double deltaDeg = measuredTurretDeg - panWatchdogStartDeg;
            if (deltaDeg * Math.signum(logicalPower) <= -panWrongWayTripDeg) {
                safetyTripped = true;
                safetyTripReason = "WRONG DIR / REV?";
                sendPanPower(0.0);
                panStateLabel = safetyTripReason;
                return;
            } else if (deltaDeg * Math.signum(logicalPower) >= panStallMinMoveDeg) {
                panWatchdogTimer.reset();
                panWatchdogStartDeg = measuredTurretDeg;
            } else if (panWatchdogTimer.seconds() >= panStallTimeoutSec) {
                safetyTripped = true;
                safetyTripReason = "STALL / NO ENC";
                sendPanPower(0.0);
                panStateLabel = safetyTripReason;
                return;
            }
        }

        double hwPower = turretServoReversed ? -logicalPower : logicalPower;
        sendPanPower(hwPower);

        if (panSettled) {
            panStateLabel = "SETTLED";
        } else if (logicalPower == 0.0) {
            panStateLabel = "COAST";
        } else if (returnToCenter) {
            panStateLabel = "CENTER 0°";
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

        // Predictive lookahead only inside close braking window to compensate servo/I2C lag
        // without causing stop-start chatter during slews.
        double velDegPerSec;
        if (hasTurretEncoder()) {
            velDegPerSec = turretVelDegPerSec;
        } else {
            double lastLogicalPower = turretServoReversed ? -currentPanPower : currentPanPower;
            velDegPerSec = lastLogicalPower * (360.0 / turretGearRatio);
        }
        double predictedError = errorDeg - velDegPerSec * panLeadTimeSec;
        if (absDeg <= Math.min(10.0, panRampEndDeg * 0.5)
                && velDegPerSec * errorDeg > 0.0
                && predictedError * errorDeg <= 0.0) {
            // Coast to zero power without latching panSettled early so it cannot freeze in the wake band.
            return 0.0;
        }

        double effectiveErrorDeg = (velDegPerSec * errorDeg > 0.0)
                ? Math.abs(predictedError)
                : absDeg;
        double mag;
        if (effectiveErrorDeg >= panRampEndDeg) {
            mag = panMaxPower;
        } else {
            double span = Math.max(1.0, panRampEndDeg - aimToleranceDeg);
            double t = Range.clip((effectiveErrorDeg - aimToleranceDeg) / span, 0.0, 1.0);
            double approachMax = Math.min(panMaxPower, panApproachPower);
            mag = panCreepPower + Math.pow(t, panRampExponent) * (approachMax - panCreepPower);
        }
        double power = Math.signum(errorDeg) * Range.clip(mag, 0.0, 1.0);

        // Rotational feedforward when chassis spins while tracking a field target
        if (hasTurretEncoder() && odometry != null && odometry.isPoseValid() && panOmegaFeedforwardGain > 0.0) {
            double omegaDegPerSec = odometry.getBestOmegaDegPerSec();
            if (Math.abs(omegaDegPerSec) > 8.0) {
                double ff = Range.clip(omegaDegPerSec * panOmegaFeedforwardGain,
                        -panOmegaMaxFeedforward, panOmegaMaxFeedforward);
                power = Range.clip(power + ff, -1.0, 1.0);
            }
        }
        return power;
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
            if (clamped != 0.0 && (Double.isNaN(lastSentPanPower) || lastSentPanPower == 0.0)
                    && turretCRServo instanceof PwmControl) {
                ((PwmControl) turretCRServo).setPwmEnable();
            }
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
        if (distanceIn > 0) {
            double[] shot = lookUp(distanceIn);
            calculatedHoodDeg = shot[0];
            calculatedRpm = shot[1];
        } else {
            calculatedHoodDeg = hoodInitDeg;
            calculatedRpm = idleRpm;      // haven't seen a tag / valid odometry yet
        }
        if (manualMode) {
            targetHoodDeg = fixedHood ? Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg) : manualHoodDeg;
            targetRpm = flywheelOn ? manualRpm : 0;
        } else {
            targetHoodDeg = fixedHood
                    ? Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg)
                    : Range.clip(calculatedHoodDeg + hoodAngleOffsetDeg, hoodMinDeg, hoodMaxDeg);
            targetRpm = flywheelOn
                    ? Range.clip(calculatedRpm + flywheelRpmOffset, 0.0, MOTOR_FREE_RPM)
                    : 0;
        }
        setHoodAngle(targetHoodDeg);

        if (flywheel == null) {
            return;
        }

        // Flywheel speed from the encoder: ticks per second -> RPM (light EMA reduces quantization noise).
        double rawRpm = flywheel.getVelocity() / TICKS_PER_REV * 60.0;
        if (!flywheelOn || targetRpm <= 0 || currentRpm == 0.0) {
            currentRpm = rawRpm;
        } else {
            currentRpm = 0.5 * currentRpm + 0.5 * rawRpm;
        }

        if (!Double.isNaN(calibrationPower)) {
            currentFlyPower = Range.clip(calibrationPower, 0, 1);
            sendFlywheelPower(currentFlyPower);
            flyIntegral = 0;
            lastFlyError = 0;
            flywheelSpunUp = false;
            return;
        }
        if (targetRpm <= 0) {
            currentFlyPower = 0;
            sendFlywheelPower(0);
            flyIntegral = 0;
            lastFlyError = 0;
            flywheelSpunUp = false;
            return;
        }

        if (currentRpm >= targetRpm - rpmTolerance) {
            flywheelSpunUp = true;
        } else if (currentRpm < targetRpm * 0.5) {
            flywheelSpunUp = false;
        }

        double safeDt = Range.clip(dt, 0.0, 0.05);
        double powerCap = Range.clip(maxFlywheelPower, 0.0, 1.0);
        double error = targetRpm - currentRpm;
        double derivative = safeDt > 0 ? (error - lastFlyError) / safeDt : 0;
        lastFlyError = error;

        double voltScale = (flywheelVoltageCompEnabled && cachedVoltage >= 8.0 && cachedVoltage <= 15.0)
                ? (flywheelNominalVoltage / cachedVoltage)
                : 1.0;
        double effectiveKF = flyKF * voltScale;

        // Post-shot recovery bypasses the spin-up brownout slew cap once spun up near speed.
        boolean recoveryBypass = flywheelSpunUp && currentRpm >= targetRpm * flywheelRecoverySlewBypassFrac;
        if (recoveryBypass && error > flywheelBangBangBandRpm) {
            currentFlyPower = powerCap;
            sendFlywheelPower(currentFlyPower);
            return;
        }

        // Slower upward slew during initial spin-up to avoid peak current / voltage brownouts.
        double highFrac = currentFlyPower < 0.45
                ? 0.0
                : Range.clip((Math.max(currentRpm, targetRpm) - flyHighRpmThreshold) / 2300.0, 0.0, 1.0);
        double maxUpRate = flyLowSlewPerSec + highFrac * (flyHighSlewPerSec - flyLowSlewPerSec);
        double maxStep = recoveryBypass ? 1.0 : (safeDt > 0 ? maxUpRate * safeDt : 0.02);

        // Conditional integration anti-windup: freeze integral when saturated or slew-limited.
        double rawUnclamped = effectiveKF * targetRpm + flyKP * error + flyKI * flyIntegral + flyKD * derivative;
        double desiredPower = Range.clip(rawUnclamped, 0.0, powerCap);
        boolean slewLimited = desiredPower > currentFlyPower + maxStep;
        boolean saturatedHigh = (rawUnclamped >= powerCap || slewLimited) && error > 0;
        boolean saturatedLow = rawUnclamped <= 0.0 && error < 0;
        if (!saturatedHigh && !saturatedLow) {
            flyIntegral = Range.clip(flyIntegral + error * safeDt, -1000, 1000);
            rawUnclamped = effectiveKF * targetRpm + flyKP * error + flyKI * flyIntegral + flyKD * derivative;
            desiredPower = Range.clip(rawUnclamped, 0.0, powerCap);
            slewLimited = desiredPower > currentFlyPower + maxStep;
        }

        double nextPower = slewLimited ? currentFlyPower + maxStep : desiredPower;
        currentFlyPower = Range.clip(nextPower, 0.0, powerCap);   // never run backwards to slow down
        sendFlywheelPower(currentFlyPower);
    }

    private void sendFlywheelPower(double power) {
        if (flywheel == null) return;
        double clamped = Range.clip(power, 0.0, 1.0);
        if (Double.isNaN(lastSentFlyPower)
                || (clamped == 0.0 && lastSentFlyPower != 0.0)
                || Math.abs(clamped - lastSentFlyPower) >= FLY_POWER_CACHE_THRESHOLD) {
            flywheel.setPower(clamped);
            lastSentFlyPower = clamped;
        }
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
        if (fixedHood) {
            targetHoodDeg = Range.clip(hoodInitDeg, hoodMinDeg, hoodMaxDeg);
            return;
        }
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
            if (Double.isNaN(lastSentHoodPos) || Math.abs(hoodServoPos - lastSentHoodPos) >= HOOD_SERVO_CACHE_THRESHOLD) {
                hoodServo.setPosition(hoodServoPos);
                lastSentHoodPos = hoodServoPos;
            }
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
        } else if (safetyTripped) {
            aimed = false;
        } else if (master != null && !usingOdometryFallback) {
            if (master.isTagVisible()) {
                double desiredDeg = computeSlaveFromMaster()[1];
                aimed = stationaryPan
                        ? Math.abs(FieldConstants.normalizeDeg180(desiredDeg - turretStartAngleDeg)) <= aimToleranceDeg
                        : (hasTurretEncoder()
                                ? !needsDeployToCenter && Math.abs(desiredDeg - measuredTurretDeg) <= aimToleranceDeg
                                : Math.abs(master.getAimErrorDeg()) < aimToleranceDeg);
            } else {
                aimed = false;
            }
        } else if (usingOdometryFallback && odometry != null && odometry.isPoseValid()) {
            double desiredDeg = getDesiredOdometryAngleDeg();
            aimed = isAimedAtDesiredDeg(desiredDeg);
        } else if (aimCam != null) {
            double desiredDeg = getDesiredUnclippedTurretDeg();
            boolean withinLimit = stationaryPan || !hasTurretEncoder() || Math.abs(desiredDeg) <= turretLimitDeg + aimToleranceDeg;
            aimed = tagVisible && !needsDeployToCenter && withinLimit && Math.abs(aimErrorDeg) <= aimToleranceDeg;
        } else if (master != null) {
            aimed = false;
        } else {
            aimed = true;
        }
        boolean hasValidDistance = manualMode || distanceIn > 0;
        return isAtTargetRpm() && aimed && hasValidDistance;
    }

    private boolean isAimedAtDesiredDeg(double desiredDeg) {
        if (stationaryPan) {
            return Math.abs(FieldConstants.normalizeDeg180(desiredDeg - turretStartAngleDeg)) <= aimToleranceDeg;
        }
        return hasTurretEncoder()
                ? !needsDeployToCenter && Math.abs(desiredDeg - measuredTurretDeg) <= aimToleranceDeg
                : Math.abs(turretCmdDeg - desiredDeg) < aimToleranceDeg;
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

    /** Optional per-turret min/max auto-shoot distance overrides (NaN = use static class defaults). */
    public double minAutoShootDistanceIn = Double.NaN;
    public double maxAutoShootDistanceIn = Double.NaN;

    /**
     * Checks if target distance and turret alignment satisfy the auto-shooting window
     * (without requiring flywheel speed yet, so TeleOp can prioritize turret spin-up).
     */
    public boolean isInShootGeometry() {
        if (manualMode) return true;
        double minDist = Double.isFinite(minAutoShootDistanceIn) ? minAutoShootDistanceIn : MIN_AUTO_SHOOT_DISTANCE_IN;
        double maxDist = Double.isFinite(maxAutoShootDistanceIn) ? maxAutoShootDistanceIn : MAX_AUTO_SHOOT_DISTANCE_IN;
        boolean distOk = distanceIn >= minDist
                      && distanceIn <= maxDist
                      && !isTooFar();
        double activeAngleDeg = getTurretDeg();
        boolean turretAngleOk = stationaryPan || Math.abs(activeAngleDeg) <= MAX_AUTO_TURRET_ANGLE_DEG;
        double desiredDeg = getDesiredUnclippedTurretDeg();
        boolean aimOk = (usingOdometryFallback && odometry != null && odometry.isPoseValid())
                ? Math.abs(stationaryPan
                        ? FieldConstants.normalizeDeg180(desiredDeg - turretStartAngleDeg)
                        : (activeAngleDeg - desiredDeg)) <= aimToleranceDeg
                : ((aimCam == null && master == null) || (tagVisible && Math.abs(aimErrorDeg) <= aimToleranceDeg));
        return distOk && turretAngleOk && aimOk;
    }

    /** Restricts AprilTag cluster matching to Hive 1 or 2 (0 = any alliance Hive). */
    public void setTargetHiveNumber(int hiveNumber) {
        this.targetHiveNumber = hiveNumber;
    }

    public int getTargetHiveNumber() {
        return targetHiveNumber;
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
    /** Enforces +/-turretLimitDeg soft bounds during manual stick pan when OctoQuad encoder is present. */
    public void setManualPanSoftLimit(boolean enabled) { manualPanSoftLimit = enabled; }
    public boolean isManualPanSoftLimit()              { return manualPanSoftLimit; }
    /** Hold CRServo pan at 0 power at start (e.g. while clearing the Auto wall before deploying). */
    public void setPanHoldAtStart(boolean hold)   { panHoldAtStart = hold; }
    public boolean isPanHeldAtStart()             { return panHoldAtStart; }
    /** Unwind/center turret pan back to 0 deg straight ahead (e.g. during Auto park). */
    public void setReturnToCenter(boolean center) { returnToCenter = center; }
    public boolean isReturningToCenter()          { return returnToCenter; }
    public void setManualMode(boolean on) { manualMode = on; }
    public boolean isManualMode()         { return manualMode; }
    public void setFlywheelRpmOffset(double offsetRpm) {
        flywheelRpmOffset = Range.clip(offsetRpm, -MOTOR_FREE_RPM, MOTOR_FREE_RPM);
    }
    public double getFlywheelRpmOffset()               { return flywheelRpmOffset; }
    public void setHoodAngleOffsetDeg(double offsetDeg){ hoodAngleOffsetDeg = offsetDeg; }
    public double getHoodAngleOffsetDeg()              { return hoodAngleOffsetDeg; }
    public double getCalculatedRpm()                   { return calculatedRpm; }
    public double getCalculatedHoodDeg()               { return calculatedHoodDeg; }
    public void setManualShot(double rpm, double hoodDeg) {
        manualRpm     = Range.clip(rpm, 0, MOTOR_FREE_RPM);
        manualHoodDeg = Range.clip(hoodDeg, hoodMinDeg, hoodMaxDeg);
    }
    public double getManualRpm()     { return manualRpm; }
    public double getManualHoodDeg() { return manualHoodDeg; }

    public String  getServoName()            { return turretServoName; }
    public boolean isStationaryPan()         { return stationaryPan; }
    public void    setStationaryPan(boolean stationary) { this.stationaryPan = stationary; }

    /**
     * Updates the stationary shooter angle (e.g., dynamically trimmed 80°/100° Nectar side angle).
     * Syncs measured/target/commanded pan state immediately so readCameras(), aim(), and readiness
     * gates use the updated angle within the same loop.
     */
    public void setStationaryTargetAngleDeg(double deg) {
        double normalized = FieldConstants.normalizeDeg180(deg);
        this.turretStartAngleDeg = normalized;
        if (stationaryPan) {
            this.measuredTurretDeg = normalized;
            this.targetTurretDeg = normalized;
            this.turretCmdDeg = normalized;
            this.panStateLabel = formatFixedPanLabel();
        }
    }

    public boolean isFixedHood()             { return fixedHood; }
    public void    setFixedHood(boolean fixed) { this.fixedHood = fixed; }
    public boolean hasAimCamera()            { return aimCam != null; }
    public boolean isTagVisible()            { return tagVisible; }
    /** Which cluster the turret is currently locked onto, or null if none. */
    public String  getClusterName()          { return clusterName; }
    public double  getAimErrorDeg()          { return aimErrorDeg; }
    public double  getDistanceIn()           { return distanceIn; }
    public double  getLeadTimeSec()          { return lastLeadTimeSec; }
    public double  getTargetRpm()            { return targetRpm; }
    public double  getCurrentRpm()           { return currentRpm; }
    public double  getFlywheelPower()        { return currentFlyPower; }
    public double  getTargetHoodDeg()        { return targetHoodDeg; }
    public boolean hasHoodServo()            { return hoodServo != null; }
    public double  getHoodServoPosition()    { return hoodServoPos; }
    /** Short telemetry status for the hood servo ("FIXED 42°", "Srv 0.50", or "NO SERVO"). */
    public String  getHoodServoStatus() {
        if (fixedHood) {
            return String.format(Locale.US, "FIXED %.0f°", targetHoodDeg);
        }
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
        flywheelSpunUp = false;
        currentFlyPower = 0;
        manualPanPower = Double.NaN;
        sendPanPower(0.0);
        sendFlywheelPower(0.0);
    }
}

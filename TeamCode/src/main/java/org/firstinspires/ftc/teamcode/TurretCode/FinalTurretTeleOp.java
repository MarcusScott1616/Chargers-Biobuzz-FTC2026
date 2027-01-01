package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.LoopCacheHelper;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

/*
 * Final TeleOp - Integrated Swerve Drive, Pinpoint-Primary Localization (Switchable to Vision), and Intake.
 *
 * GAMEPAD 1:
 *   Left Stick       Field-Centric Drive (strafe X/Y, Alliance-Station forward: Red=0 deg, Blue=180 deg)
 *   Right Stick      Rotate robot
 *   Back / Guide     Reset Field-Centric Yaw (keeps Pinpoint field pose)
 *   B Button         Zero Pinpoint X/Y in Top Scoring Corner (keeps IMU heading)
 *   Left Trigger     Intake ON (0.70)
 *   Left Bumper      Reverse Intake (-0.70)
 *   Right Bumper     Toggle Shooter (Flywheels) ON / OFF
 *   X Button         Toggle Auto-Shoot ON / OFF (turn off for risky manual shots)
 *   Y Button         Toggle Primary Localization: PINPOINT <-> VISION (AprilTags)
 *   Right Trigger    Hold for Continuous Manual Feed (always feeds while ready, even from far away)
 *   D-Pad Up/Down    Hold 1s for Hive 1 (Up) or Hive 2 (Down) camera tracking
 *   D-Pad Left/Right Adjust swerve drive speed cap (-5% / +5%, starts at 90%).
 *
 * Before PLAY (init_loop):
 *   Press X for BLUE alliance or A for RED alliance (defaults to BLUE).
 *   If Auto ran beforehand, press B to clear Auto end pose and use the Alliance Start Tile instead.
 *
 * TARGETING:
 *   - Primary (default): goBILDA Pinpoint odometry computes distance and turret aim to the target Hive.
 *   - Secondary / Switchable: Press Y any time during the match to switch primary localization
 *     between Pinpoint Odometry and HuskyLens AprilTag vision (with automatic fallback if one fails).
 */
/*
 * ═══════════════════════════════════════════════════════════════════════════════
 *  ROBOT HARDWARE CONFIGURATION  (Driver Hub → Configure Robot)
 * ═══════════════════════════════════════════════════════════════════════════════
 *
 *  PHYSICAL LAYOUT
 *  ─────────────────────────────────────────────────────────────────────────────
 *  Nectar Turret — FRONT of robot (intake side), flywheel height: 6 in off ground
 *  Pollen Turret — REAR  of robot,                flywheel height: 8 in off ground
 *  HuskyLens     — Mounted on Nectar turret, height: 15 in, upward tilt: 29°
 *
 *  CONTROL HUB  (REV Robotics Control Hub)
 *  ─────────────────────────────────────────────────────────────────────────────
 *  Motors (DcMotorEx unless noted):
 *    Port 0 → "yellowMotor"      Swerve pod drive (FORWARD)
 *    Port 1 → "redMotor"         Swerve pod drive (FORWARD)
 *    Port 2 → "blueMotor"        Swerve pod drive (FORWARD)
 *    Port 3 → "greenMotor"       Swerve pod drive (FORWARD)
 *
 *  Servos (CRServo):
 *    Port 0 → "yellowServo"      Yellow pod steering (CRServo, REVERSE)
 *    Port 1 → "redServo"         Red pod steering   (CRServo, REVERSE)
 *    Port 2 → "blueServo"        Blue pod steering  (CRServo, REVERSE)
 *    Port 3 → "greenServo"       Green pod steering (CRServo, REVERSE)
 *
 *  I2C:
 *    Bus 0 → "pinpoint"          goBILDA Pinpoint Odometry Computer
 *    I2C   → "octoquad"          Digital Chicken Labs OctoQuad (8-ch quadrature interface)
 *      Ch 0 → Red pod steering encoder    (REV Through-Bore)
 *      Ch 1 → Blue pod steering encoder   (REV Through-Bore)
 *      Ch 2 → Green pod steering encoder  (REV Through-Bore)
 *      Ch 3 → Yellow pod steering encoder (REV Through-Bore)
 *      Ch 4 → Nectar turret pan encoder   (REV Through-Bore)
 *      Ch 5 → Pollen turret pan encoder   (REV Through-Bore)
 *
 *  EXPANSION HUB  (REV Robotics Expansion Hub)
 *  ─────────────────────────────────────────────────────────────────────────────
 *  Motors (DcMotorEx unless noted):
 *    Port 0 → "nectarFlywheel"   Nectar turret flywheel — 6 in height (goBILDA 5203 6000 RPM)
 *    Port 1 → "pollenFlywheel"   Pollen turret flywheel — 8 in height (goBILDA 5203 6000 RPM)
 *    Port 2 → "intakeMotor"      Intake roller          (DcMotor, BRAKE)
 *    Port 3 → "indexMotor"       Ball feeder / indexer  (DcMotor)
 *
 *  Servos:
 *    Port 1 → "nectarTurret"     Nectar turret pan servo  (front, intake side) Continuous
 *    Port 2 → "nectarHood"       Nectar hood angle servo  (front, intake side) goBILDA 300° Servo
 *    Port 3 → "pollenTurret"     Pollen turret pan servo  (rear) Continuous
 *    Port 4 → "pollenHood"       Pollen hood angle servo  (rear) goBILDA 300° Servo
 *
 *  I2C:
 *    Bus 3 → "turretHusky"       Turret-mounted HuskyLens on Nectar turret (aim & distance)
 *    (stationaryHusky is unavailable / removed)
 * ═══════════════════════════════════════════════════════════════════════════════
 */
@Disabled
@TeleOp(name = "Final Turret TeleOp", group = "Turret")
public class FinalTurretTeleOp extends OpMode {

    private static final double INTAKE_POWER = 0.70;
    protected static final String DEFAULT_ALLIANCE = "blue";
    private static final float STICK_DEADZONE = 0.05f;
    // Energy budget sharing: prioritize swerve when sprinting, turret when attempting to shoot.
    private static final double DRIVE_DEMAND_DEADBAND       = 0.15;
    private static final double SWERVE_PRIORITY_FLY_CAP_MIN = 0.55; // flywheel cap at full stick drive
    private static final double SHOOT_PRIORITY_DRIVE_SCALE  = 0.60; // swerve drive scale cap while shooting

    protected final TwoZoneSwerveDrive swerveDrive = new TwoZoneSwerveDrive();
    protected final Turret nectar = createNectarTurret();
    protected final Turret pollen = Turret.pollen();
    protected final TurretAutoLogic feeder = new TurretAutoLogic();
    private final LoopCacheHelper loopCache = new LoopCacheHelper();
    private DcMotor intakeMotor;
    private double lastIntakePower = Double.NaN;

    protected TagCamera turretCam;
    protected PinpointOdometry odometry;

    protected String alliance = null;   // "blue" or "red", chosen in init_loop()
    protected int targetHiveNumber = 1; // 1 or 2
    protected boolean autoHiveSelection = true; // true = pick Hive 1/2 automatically from field Y
    protected boolean preferPinpoint = true;    // Primary localization: true = Pinpoint, false = Vision (Y toggles)
    private boolean lastRightBumper = false;
    private boolean lastBackGuide = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean lastB = false;
    public static final double HIVE_SWITCH_HOLD_SEC = 1.0;
    private final HoldTrigger dpadUpHold = new HoldTrigger();
    private final HoldTrigger dpadDownHold = new HoldTrigger();

    /** Tracks a sustained press for at least {@code holdSeconds}, firing once per hold. */
    public static final class HoldTrigger {
        private boolean holding = false;
        private boolean fired = false;
        private long pressStartNs = 0L;

        public void reset(boolean currentlyPressed) {
            holding = currentlyPressed;
            fired = currentlyPressed;
            pressStartNs = 0L;
        }

        public boolean update(boolean pressed, double holdSeconds, long nowNs) {
            if (!pressed) {
                holding = false;
                fired = false;
                return false;
            }
            if (!holding) {
                holding = true;
                fired = false;
                pressStartNs = nowNs;
                return false;
            }
            if (!fired && (nowNs - pressStartNs) >= (long) (holdSeconds * 1_000_000_000L)) {
                fired = true;
                return true;
            }
            return false;
        }
    }
    private boolean shooterOn = false;        // Toggle with Right Bumper
    private boolean autoShootEnabled = true;  // Toggle with X button (turn off for risky manual play)
    private final ElapsedTime cornerZeroTimer = new ElapsedTime();
    private boolean hasCornerZeroed = false;
    private String cornerZeroBanner = "";
    protected final ElapsedTime initTimer = new ElapsedTime();
    private static final double CORNER_ZERO_BANNER_SEC = 2.5;

    private float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    /** Factory method for the Nectar shooter (overridden by stationary-Nectar TeleOps). */
    protected Turret createNectarTurret() {
        return Turret.nectar();
    }

    /** Whether Nectar turret hardware (flywheel, pan/hood servos) is present in this OpMode. */
    protected boolean hasNectarTurret() {
        return true;
    }

    /** Primary turret used for localization telemetry and shoot-window status. */
    protected Turret getPrimaryTurret() {
        return hasNectarTurret() ? nectar : pollen;
    }

    /** Whether PLAY starts with automatic Y-based Hive selection enabled (disabled in stand-in Practice). */
    protected boolean isAutoHiveDefaultEnabled() {
        return true;
    }

    /** Whether PLAY starts with Auto-Shoot (X) enabled by default. */
    protected boolean isAutoShootDefaultEnabled() {
        return true;
    }

    /** Whether Nectar's stationary chassis aim gate is required before feeding. */
    protected boolean isNectarAimGateRequired(boolean triggerPressed, boolean autoShootActive) {
        return true;
    }

    protected void onTargetHiveChanged(int hiveNumber) {}

    protected void onPlayStart() {}

    protected void handlePlayButtons() {}

    /** Raw button supplying Shooter ON/OFF toggle (RB on gamepad1 by default). */
    protected boolean readShooterToggleRaw() {
        return gamepad1.right_bumper;
    }

    /** Raw button supplying Auto-Shoot ON/OFF toggle (X on gamepad1 by default). */
    protected boolean readAutoShootToggleRaw() {
        return gamepad1.x;
    }

    /** Whether firing trigger is held (RT on gamepad1 by default). */
    protected boolean isFireTriggerHeld() {
        return gamepad1.right_trigger > 0.3;
    }

    /** Whether operator is holding a force-feed override that feeds regardless of RPM readiness. */
    protected boolean isForceFeedHeld() {
        return false;
    }

    /** Telemetry tag for the shooter toggle button. */
    protected String getShooterControlTag() {
        return "RB";
    }

    /** Allows subclasses to force shooterOn directly if needed telemetry stays synced. */
    protected boolean isShooterOnState() {
        return shooterOn;
    }

    protected boolean isAutoAlignActive(boolean triggerPressed) {
        return false;
    }

    protected float resolveRotateCommand(float strafeX, float strafeY, float manualRotate,
                                         boolean triggerPressed, double driveScale) {
        return manualRotate;
    }

    protected void appendExtraTelemetry() {}

    protected void appendShooterControlTelemetry() {
        telemetry.addData("Shooter (" + getShooterControlTag() + ")", shooterOn ? "ON (Spinning)" : "OFF");
        telemetry.addData("Auto-Shoot (X)", autoShootEnabled ? "ENABLED (Auto in Zone)" : "OFF (Manual RT)");
    }

    protected void updateTurrets() {
        if (hasNectarTurret()) {
            nectar.update(alliance);
        }
        pollen.update(alliance);
    }

    @Override
    public void init() {
        // Primary: Pinpoint Odometry; Secondary/Switchable: HuskyLens AprilTag camera
        odometry = PinpointOdometry.tryInit(hardwareMap, "pinpoint");
        turretCam = TagCamera.tryInit(hardwareMap, "turretHusky");
        preferPinpoint = (odometry != null);

        // Turrets & Feeder
        boolean useNectar = hasNectarTurret();
        initTurretsAndFeeder(useNectar);

        // Swerve Drivetrain
        swerveDrive.init(hardwareMap);
        if (odometry != null) {
            swerveDrive.setPinpoint(odometry.getDriver());
            swerveDrive.setAutoUpdatePinpoint(false);
        }

        // Intake Motor
        intakeMotor = useNectar
                ? hardwareMap.get(DcMotor.class, "intakeMotor")
                : hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        if (intakeMotor != null) {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            setIntakePower(0.0);
        }

        loopCache.init(hardwareMap);
        initTimer.reset();
        telemetry.addLine("Ready. Choose alliance: X = BLUE, A = RED");
    }

    /** Runs repeatedly before PLAY. Pick the alliance (and optionally Hive) here. */
    @Override
    public void init_loop() {
        loopCache.refresh();
        if (gamepad1.x) alliance = "blue";
        if (gamepad1.a) alliance = "red";
        if (gamepad1.dpad_up) targetHiveNumber = 1;
        if (gamepad1.dpad_down) targetHiveNumber = 2;
        handleInitBAction();
        if (odometry != null) odometry.update();

        String activeAlliance = getActiveAlliance();
        telemetry.addData("Alliance", alliance == null ? "NOT SET (press X=blue or A=red, default BLUE)" : alliance.toUpperCase());
        telemetry.addData("Target Hive", "HIVE " + targetHiveNumber + " (D-Pad Up=1, Down=2)");
        telemetry.addData("Primary Loc", preferPinpoint
                ? ("PINPOINT (" + (odometry != null ? odometry.getStatusLabel() : "MISSING") + ")")
                : "VISION (Pinpoint Missing!)");
        telemetry.addData("Camera", turretCam != null ? "READY (Y switches in match)" : "NOT FOUND");
        telemetry.addData("Turret Zero", getTurretZeroStatus());
        telemetry.addData("Swerve Zero", TwoZoneSwerveDrive.hasSavedPodZeros()
                ? "AUTO SAVED [B=Reset Pods]"
                : "MANUAL (Align Wheels Straight)");
        telemetry.addData("Start Pose", getStartPoseDescription(activeAlliance));
        telemetry.addLine("Press PLAY when ready.");
        telemetry.update();
    }

    protected void initTurretsAndFeeder(boolean useNectar) {
        if (useNectar) {
            nectar.init(hardwareMap, turretCam, turretCam);
            pollen.init(hardwareMap, turretCam, null);   // Pollen shares distance from turretCam when in vision mode
            pollen.setMasterTurret(nectar);
            nectar.setOdometry(odometry);
            nectar.setOdometryPrimary(preferPinpoint);
            feeder.init(hardwareMap);
        } else {
            pollen.init(hardwareMap, turretCam, turretCam, false); // Standalone Pollen handles aim & distance
            feeder.tryInit(hardwareMap);
        }
        pollen.setOdometry(odometry);
        pollen.setOdometryPrimary(preferPinpoint);
    }

    protected String getActiveAlliance() {
        return alliance != null ? alliance : DEFAULT_ALLIANCE;
    }

    protected void handleInitBAction() {
        if (gamepad1.b) {
            PinpointOdometry.clearSavedFieldPose();
            Turret.clearSavedTurretZeros();
            TwoZoneSwerveDrive.clearSavedPodZeros();
            swerveDrive.resetEncoders();
            if (hasNectarTurret()) {
                nectar.resetTurretAtStartAngle(false);
            }
            pollen.resetTurretAtStartAngle(false);
        }
    }

    protected String getTurretZeroStatus() {
        if (Turret.hasAnySavedTurretZero()) {
            return String.format(java.util.Locale.US, "AUTO SAVED [B=Reset %+.0f°]", pollen.turretStartAngleDeg);
        }
        if (hasNectarTurret()) {
            String nectarLabel = nectar.isStationaryPan()
                    ? nectar.getTurretPanState()
                    : String.format(java.util.Locale.US, "%.0f°", nectar.getMeasuredTurretDeg());
            return String.format(java.util.Locale.US, "START %+.0f° (N:%s P:%+.0f°)",
                    pollen.turretStartAngleDeg, nectarLabel, pollen.getMeasuredTurretDeg());
        }
        return String.format(java.util.Locale.US, "START %+.0f° (P:%+.0f°)",
                pollen.turretStartAngleDeg, pollen.getMeasuredTurretDeg());
    }

    protected String getStartPoseDescription(String activeAlliance) {
        return PinpointOdometry.describeStartPose(activeAlliance);
    }

    /** Called once when the driver presses PLAY. */
    @Override
    public void start() {
        if (alliance == null) {
            alliance = DEFAULT_ALLIANCE;
            telemetry.log().add("WARNING: No alliance selected! Defaulting to " + DEFAULT_ALLIANCE.toUpperCase());
        }
        applyStartPoseOnPlay();
        swerveDrive.enablePwm();
        swerveDrive.restoreSavedOrResetEncoders();
        swerveDrive.resetMatchSpeed(false, false, gamepad1.dpad_left, gamepad1.dpad_right);
        initTurretStartZeros();
        if (hasNectarTurret()) {
            nectar.clearSafetyTrip();
        }
        pollen.clearSafetyTrip();
        autoHiveSelection = isAutoHiveDefaultEnabled();
        if (autoHiveSelection && odometry != null && odometry.isPoseValid()) {
            targetHiveNumber = FieldConstants.chooseHiveForY(
                    alliance, odometry.getY(), 0, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN);
        }
        applyTargetHiveSelection(targetHiveNumber);
        if (odometry != null && odometry.isPoseValid()) {
            swerveDrive.setFieldForwardHeadingDeg(getFieldForwardHeadingDeg());
        } else {
            swerveDrive.resetYaw();
        }
        shooterOn = false;
        autoShootEnabled = isAutoShootDefaultEnabled();
        hasCornerZeroed = false;
        cornerZeroBanner = "";

        lastRightBumper = readShooterToggleRaw();
        lastBackGuide = gamepad1.back || gamepad1.guide;
        lastX = readAutoShootToggleRaw();
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        boolean pureUp = gamepad1.dpad_up && !gamepad1.dpad_down && !gamepad1.dpad_left && !gamepad1.dpad_right;
        boolean pureDown = gamepad1.dpad_down && !gamepad1.dpad_up && !gamepad1.dpad_left && !gamepad1.dpad_right;
        dpadUpHold.reset(pureUp);
        dpadDownHold.reset(pureDown);
        onPlayStart();
    }

    /** Match field-centric forward heading: Red=0 deg (+X), Blue=180 deg (-X). */
    protected double getFieldForwardHeadingDeg() {
        return FieldConstants.getAllianceStationForwardHeadingDeg(alliance);
    }

    private void applyTargetHiveSelection(int hiveNumber) {
        boolean changed = (hiveNumber != targetHiveNumber);
        targetHiveNumber = hiveNumber;
        if (odometry != null) odometry.setTargetByAlliance(alliance, hiveNumber);
        applyVisionHiveFilter(hiveNumber);
        if (changed) {
            onTargetHiveChanged(hiveNumber);
        }
    }

    private void applyVisionHiveFilter(int hiveFilter) {
        if (hasNectarTurret()) nectar.setTargetHiveNumber(hiveFilter);
        pollen.setTargetHiveNumber(hiveFilter);
    }

    private void setLocalizationPrimary(boolean usePinpoint) {
        preferPinpoint = usePinpoint;
        if (hasNectarTurret()) {
            nectar.setOdometryPrimary(preferPinpoint);
        }
        pollen.setOdometryPrimary(preferPinpoint);
    }

    private void setIntakePower(double power) {
        if (intakeMotor != null && (Double.isNaN(lastIntakePower) || power != lastIntakePower)) {
            intakeMotor.setPower(power);
            lastIntakePower = power;
        }
    }

    protected void applyStartPoseOnPlay() {
        if (odometry != null) {
            odometry.applyTeleOpStartPose(alliance, targetHiveNumber, initTimer.seconds());
        }
    }

    protected void initTurretStartZeros() {
        if (hasNectarTurret() && !Turret.hasSavedTurretZero(nectar.getServoName())) {
            nectar.resetTurretAtStartAngle(false);
        }
        if (!Turret.hasSavedTurretZero(pollen.getServoName())) {
            pollen.resetTurretAtStartAngle(false);
        }
    }

    @Override
    public void loop() {
        loopCache.refresh();

        // ----- Odometry update, Swerve Speed (DPad L/R), & Target Hive (Auto Y vs DPad U/D Camera) -----
        if (odometry != null) {
            odometry.update();
        }
        swerveDrive.updateSpeedFromDpad(false, false, gamepad1.dpad_left, gamepad1.dpad_right);

        long nowNs = System.nanoTime();
        boolean pureUp   = gamepad1.dpad_up && !gamepad1.dpad_down && !gamepad1.dpad_left && !gamepad1.dpad_right;
        boolean pureDown = gamepad1.dpad_down && !gamepad1.dpad_up && !gamepad1.dpad_left && !gamepad1.dpad_right;
        boolean dpadUpHeld   = dpadUpHold.update(pureUp, HIVE_SWITCH_HOLD_SEC, nowNs);
        boolean dpadDownHeld = dpadDownHold.update(pureDown, HIVE_SWITCH_HOLD_SEC, nowNs);

        if (dpadUpHeld || dpadDownHeld) {
            autoHiveSelection = false;
            applyTargetHiveSelection(dpadUpHeld ? 1 : 2);
            if (turretCam != null) {
                setLocalizationPrimary(false); // switch to Camera AprilTag tracking for chosen Hive
            }
        }

        if (autoHiveSelection && preferPinpoint) {
            if (odometry != null && odometry.isPoseValid()) {
                int nextHive = FieldConstants.chooseHiveForY(
                        alliance, odometry.getY(), targetHiveNumber, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN);
                if (nextHive != targetHiveNumber) {
                    applyTargetHiveSelection(nextHive);
                } else {
                    applyVisionHiveFilter(nextHive);
                }
            } else {
                applyVisionHiveFilter(0); // Pinpoint unavailable in Auto mode -> accept either visible alliance Hive
            }
        }

        // ----- Yaw Reset (Back/Guide), Corner Zero (B), & Subclass Controls -----
        boolean backGuideHeld = gamepad1.back || gamepad1.guide;
        boolean backGuidePressed = backGuideHeld && !lastBackGuide;
        lastBackGuide = backGuideHeld;

        if (backGuidePressed) {
            swerveDrive.resetYaw();
        }

        boolean bPressed = gamepad1.b && !lastB;
        lastB = gamepad1.b;
        if (bPressed) {
            if (odometry != null && odometry.zeroInTopScoringCorner(alliance)) {
                hasCornerZeroed = true;
                cornerZeroTimer.reset();
                cornerZeroBanner = String.format(java.util.Locale.US,
                        "ZEROED TOP CORNER -> (%.1f, %.1f) H:%.1f°",
                        odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
            } else {
                hasCornerZeroed = true;
                cornerZeroTimer.reset();
                cornerZeroBanner = "CORNER ZERO FAILED (Pinpoint Unavailable)";
            }
        }
        handlePlayButtons();

        float strafeX = deadzone(gamepad1.left_stick_x);
        float strafeY = deadzone(-gamepad1.left_stick_y);
        float manualRotate = deadzone(gamepad1.right_stick_x);
        boolean triggerPressed = isFireTriggerHeld();
        boolean forceFeedHeld = isForceFeedHeld();
        double effectiveRotateDemand = Math.max(Math.abs(manualRotate),
                isAutoAlignActive(triggerPressed) ? 0.35 : 0.0);
        double driveDemand = Math.min(1.0, Math.max(Math.hypot(strafeX, strafeY), effectiveRotateDemand));

        // ----- Intake controls (Left Trigger: 70% Intake, Left Bumper: 70% Reverse) -----
        if (gamepad1.left_trigger > 0.3) {
            setIntakePower(INTAKE_POWER);
        } else if (gamepad1.left_bumper) {
            setIntakePower(-INTAKE_POWER);
        } else {
            setIntakePower(0.0);
        }

        // ----- Shooter Toggle (RB), Auto-Shoot (X), Localization Toggle (Y) -----
        boolean useNectar = hasNectarTurret();
        Turret primaryTurret = getPrimaryTurret();

        boolean shooterRaw = readShooterToggleRaw();
        boolean rbPressed = shooterRaw && !lastRightBumper;
        lastRightBumper = shooterRaw;
        if (rbPressed) {
            shooterOn = !shooterOn;
            if (!shooterOn && feeder.isBusy()) {
                feeder.cancel();
            }
        }

        boolean autoShootRaw = readAutoShootToggleRaw();
        boolean xPressed = autoShootRaw && !lastX;
        lastX = autoShootRaw;
        if (xPressed) {
            autoShootEnabled = !autoShootEnabled;
        }

        boolean yPressed = gamepad1.y && !lastY;
        lastY = gamepad1.y;
        if (yPressed) {
            if (preferPinpoint && turretCam != null) {
                setLocalizationPrimary(false);
            } else if (!preferPinpoint && odometry != null) {
                autoHiveSelection = isAutoHiveDefaultEnabled();
                setLocalizationPrimary(true);
            }
        }

        // ----- Energy Prioritization: Keep spun-up flywheels at full headroom, gently scale drive during shots -----
        boolean attemptingToShoot = feeder.isBusy()
                || triggerPressed
                || forceFeedHeld
                || isAutoAlignActive(triggerPressed)
                || (shooterOn && autoShootEnabled && primaryTurret.isInShootGeometry());

        double flywheelCap = 1.0;
        double driveScale;
        String powerPriority;
        if (attemptingToShoot) {
            driveScale = swerveDrive.getSpeedScale() * SHOOT_PRIORITY_DRIVE_SCALE;
            powerPriority = "TURRET (Shoot Priority)";
        } else if (driveDemand > DRIVE_DEMAND_DEADBAND) {
            driveScale = swerveDrive.getSpeedScale();
            if (!shooterOn) {
                double t = (driveDemand - DRIVE_DEMAND_DEADBAND) / (1.0 - DRIVE_DEMAND_DEADBAND);
                flywheelCap = 1.0 - t * (1.0 - SWERVE_PRIORITY_FLY_CAP_MIN);
            }
            powerPriority = String.format(java.util.Locale.US, "SWERVE (Fly Cap %.0f%%)", flywheelCap * 100.0);
        } else {
            driveScale = swerveDrive.getSpeedScale();
            powerPriority = "IDLE (Full Headroom)";
        }

        // Keep flywheels spinning if shooter toggle is ON, RT/force-feed is held, or feeder is active
        boolean shouldFlywheelsSpin = shooterOn || triggerPressed || forceFeedHeld || feeder.isBusy();
        if (useNectar) {
            nectar.setMaxFlywheelPower(flywheelCap);
            nectar.setFlywheelOn(shouldFlywheelsSpin);
        }
        pollen.setMaxFlywheelPower(flywheelCap);
        pollen.setFlywheelOn(shouldFlywheelsSpin);

        // ----- Every loop: camera (when needed), turrets, swerve, feeder -----
        boolean pinpointHealthy = odometry != null && odometry.isPoseValid();
        if (turretCam != null && (!preferPinpoint || !pinpointHealthy)) {
            turretCam.update();
        }
        updateTurrets();

        float rotateCmd = resolveRotateCommand(strafeX, strafeY, manualRotate, triggerPressed, driveScale);
        swerveDrive.move(strafeX, strafeY, rotateCmd, driveScale);

        boolean aimGateRequired = isNectarAimGateRequired(triggerPressed, autoShootEnabled);
        boolean turretsReady;
        if (forceFeedHeld) {
            turretsReady = true;
        } else if (aimGateRequired) {
            turretsReady = useNectar
                    ? (nectar.readyToShoot() && pollen.readyToShoot())
                    : pollen.readyToShoot();
        } else {
            // Manual Fire (RT): feed once flywheels reach target RPM without blocking on turret/tag aim
            turretsReady = pollen.isAtTargetRpm() && (!useNectar || nectar.isAtTargetRpm());
        }

        // Check if we are in ideal shooting window (in range, correct orientation, locked aim, flywheels at speed)
        boolean inIdealShootingWindow = useNectar
                ? (nectar.inIdealShootingWindow() && pollen.readyToShoot())
                : pollen.inIdealShootingWindow();

        // ----- Continuous feed while RT/force-feed is held, OR while Auto-Shoot is active in shooting window -----
        boolean continuousAutoFeed = autoShootEnabled && shooterOn
                && (inIdealShootingWindow || (feeder.isContinuousFeed() && primaryTurret.isInShootGeometry()));
        feeder.setContinuousFeed(triggerPressed || forceFeedHeld || continuousAutoFeed);

        feeder.update(turretsReady);

        // ----- Driver Station Telemetry -----
        String primaryLabel = preferPinpoint ? "PINPOINT" : "VISION";
        String activeSource;
        if (primaryTurret.isUsingOdometryFallback()) {
            activeSource = preferPinpoint ? "PINPOINT (Primary)" : "PINPOINT (Fallback - No Tags)";
        } else if (primaryTurret.isTagVisible() || primaryTurret.getClusterName() != null) {
            activeSource = preferPinpoint ? "VISION (Fallback - Pinpoint Invalid)" : "VISION (Primary)";
        } else {
            activeSource = "NONE (No Pinpoint & No Tags)";
        }

        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Drive Speed (DPad L/R)", "%d%%", swerveDrive.getSpeedPercent());
        telemetry.addData("Target Hive", preferPinpoint
                ? (autoHiveSelection
                        ? String.format(java.util.Locale.US, "Hive %d [AUTO Y | Hold 1s U/D=Cam]", targetHiveNumber)
                        : String.format(java.util.Locale.US, "Hive %d [MANUAL]", targetHiveNumber))
                : String.format(java.util.Locale.US, "Hive %d [CAMERA | Y=Auto Pinpoint]", targetHiveNumber));
        telemetry.addData("Primary Loc (Y)", "%s -> Active: %s", primaryLabel, activeSource);
        telemetry.addData("Power Priority", powerPriority);
        appendShooterControlTelemetry();
        telemetry.addData("Shoot Window", inIdealShootingWindow ? "IDEAL (Aligned & In Range)"
                : (primaryTurret.isTooFar() ? "TOO FAR (>96 in)"
                : (primaryTurret.isStationaryPan() && Math.abs(primaryTurret.getAimErrorDeg()) > primaryTurret.aimToleranceDeg
                        ? String.format(java.util.Locale.US, "TURN %s (%+.1f°)",
                                primaryTurret.getAimErrorDeg() >= 0 ? "RIGHT" : "LEFT", primaryTurret.getAimErrorDeg())
                        : (!primaryTurret.isStationaryPan() && Math.abs(primaryTurret.getTurretDeg()) > Turret.MAX_AUTO_TURRET_ANGLE_DEG
                                ? "TURRET TOO OBLIQUE" : "ALIGNING / SPINNING UP"))));
        telemetry.addData("Status", "%s | Feed(%s): %s (ready:%s)",
                feeder.isBusy() ? "SHOOTING VOLLEY"
                        : (autoShootEnabled && inIdealShootingWindow && shooterOn ? "AUTO-FIRING" : "IDLE"),
                feeder.getMotorName(), feeder.getFeedState(), turretsReady);

        if ((useNectar && nectar.isTooFar()) || pollen.isTooFar()) {
            telemetry.addLine("!! TOO FAR - drive closer !!");
        }

        if (pinpointHealthy) {
            telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f° | Spd: %.1f in/s | Lead: %.2fs (Tgt: %.1f, %.1f)",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDeg(),
                    odometry.getSpeedInPerSec(), primaryTurret.getLeadTimeSec(),
                    odometry.getTargetX(), odometry.getTargetY());
        } else {
            telemetry.addData("Pose", "PINPOINT UNAVAILABLE (%s)",
                    odometry != null ? odometry.getStatusLabel() : "NOT FOUND");
        }
        telemetry.addData("Corner Zero (B)", (hasCornerZeroed && cornerZeroTimer.seconds() <= CORNER_ZERO_BANNER_SEC)
                ? cornerZeroBanner
                : ("Press B in " + ("red".equalsIgnoreCase(alliance) ? "(0, 144)" : "(144, 144)") + " corner"));
        telemetry.addData(useNectar ? "Nectar dist / aim" : "Pollen dist / aim", "%.1f in / %.1f° (ready: %s)",
                primaryTurret.getDistanceIn(), primaryTurret.getAimErrorDeg(), primaryTurret.readyToShoot());
        if (useNectar) {
            if (nectar.isStationaryPan()) {
                telemetry.addData("Turret Angle", "N:%s (Err:%+.1f°) | P:%.1f°->%.1f° [%s Srv:%+.2f T:%d] (Max ±%.0f°)",
                        nectar.getTurretPanState(), nectar.getAimErrorDeg(),
                        pollen.getTurretDeg(), pollen.getTargetTurretDeg(), pollen.getTurretPanState(),
                        pollen.getTurretPanPower(), pollen.getTurretRawTicks(), Turret.MAX_AUTO_TURRET_ANGLE_DEG);
            } else {
                telemetry.addData("Turret Angle", "N:%.1f°->%.1f° [%s] | P:%.1f°->%.1f° [%s Srv:%+.2f T:%d] (Max ±%.0f°)",
                        nectar.getTurretDeg(), nectar.getTargetTurretDeg(), nectar.getTurretPanState(),
                        pollen.getTurretDeg(), pollen.getTargetTurretDeg(), pollen.getTurretPanState(),
                        pollen.getTurretPanPower(), pollen.getTurretRawTicks(), Turret.MAX_AUTO_TURRET_ANGLE_DEG);
            }
            if (pollen.isTurretSafetyTripped()) {
                telemetry.addLine("!! POLLEN PAN SAFETY TRIP (" + pollen.getTurretPanState() + ") !!");
            }
            telemetry.addData("Nectar RPM", "%.0f / %.0f (Pwr:%.2f) | Hood: %.1f° (%s)",
                    nectar.getCurrentRpm(), nectar.getTargetRpm(), nectar.getFlywheelPower(),
                    nectar.getTargetHoodDeg(), nectar.getHoodServoStatus());
        } else {
            telemetry.addData("Turret Angle", "P:%.1f°->%.1f° [%s] (Max ±%.0f°)",
                    pollen.getTurretDeg(), pollen.getTargetTurretDeg(), pollen.getTurretPanState(),
                    Turret.MAX_AUTO_TURRET_ANGLE_DEG);
        }
        telemetry.addData("Pollen RPM", "%.0f / %.0f (Pwr:%.2f, ready:%s) | Hood: %.1f° (%s)",
                pollen.getCurrentRpm(), pollen.getTargetRpm(), pollen.getFlywheelPower(), pollen.readyToShoot(),
                pollen.getTargetHoodDeg(), pollen.getHoodServoStatus());
        appendExtraTelemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        shooterOn = false;
        if (intakeMotor != null) {
            intakeMotor.setPower(0);
        }
        feeder.stop();
        if (hasNectarTurret()) {
            nectar.stop();
        }
        pollen.stop();
        swerveDrive.stop();
    }
}

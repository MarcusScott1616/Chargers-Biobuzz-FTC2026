package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

/*
 * Final TeleOp - Integrated Swerve Drive, Pinpoint-Primary Localization (Switchable to Vision), and Intake.
 *
 * GAMEPAD 1:
 *   Left Stick       Field-Centric Drive (strafe X/Y)
 *   Right Stick      Rotate robot
 *   Back / Guide     Reset Field-Centric Yaw (keeps Pinpoint field pose)
 *   Left Trigger     Intake Full Power (1.0)
 *   Left Bumper      Reverse Intake (-1.0)
 *   Right Bumper     Toggle Shooter (Flywheels) ON / OFF
 *   X Button         Toggle Auto-Shoot ON / OFF (turn off for risky manual shots)
 *   Y Button         Toggle Primary Localization: PINPOINT <-> VISION (AprilTags)
 *   Right Trigger    Manual Fire Trigger (always fires 4-ball volley, even from far away)
 *   D-Pad Up/Down    Target Hive 1 (Up) or Hive 2 (Down).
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
 *    Bus 0 → "turretHusky"       Turret-mounted HuskyLens on Nectar turret (aim & distance)
 *    (stationaryHusky is unavailable / removed)
 * ═══════════════════════════════════════════════════════════════════════════════
 */
@TeleOp(name = "Final Turret TeleOp", group = "Turret")
public class FinalTurretTeleOp extends OpMode {

    // TUNE: how many balls one press of RT feeds.
    private static final int BALLS_PER_VOLLEY = 4;
    protected static final String DEFAULT_ALLIANCE = "blue";
    private static final float STICK_DEADZONE = 0.05f;
    // Energy budget sharing: prioritize swerve when sprinting, turret when attempting to shoot.
    private static final double DRIVE_DEMAND_DEADBAND       = 0.15;
    private static final double SWERVE_PRIORITY_FLY_CAP_MIN = 0.55; // flywheel cap at full stick drive
    private static final double SHOOT_PRIORITY_DRIVE_SCALE  = 0.60; // swerve drive scale cap while shooting

    protected final TwoZoneSwerveDrive swerveDrive = new TwoZoneSwerveDrive();
    protected final Turret nectar = Turret.nectar();
    protected final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private DcMotor intakeMotor;

    protected TagCamera turretCam;
    protected PinpointOdometry odometry;

    protected String alliance = null;   // "blue" or "red", chosen in init_loop()
    protected int targetHiveNumber = 1; // 1 or 2
    protected boolean preferPinpoint = true;    // Primary localization: true = Pinpoint, false = Vision (Y toggles)
    private boolean lastRightTrigger = false;
    private boolean lastRightBumper = false;
    private boolean lastX = false;
    private boolean lastY = false;
    private boolean shooterOn = false;        // Toggle with Right Bumper
    private boolean autoShootEnabled = true;  // Toggle with X button (turn off for risky manual play)
    private final ElapsedTime autoShootTimer = new ElapsedTime();
    protected final ElapsedTime initTimer = new ElapsedTime();
    private static final double AUTO_SHOOT_COOLDOWN_SEC = 0.6; // Pause between automatic volleys

    private float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    /** Whether Nectar turret hardware (flywheel, pan/hood servos) is present in this OpMode. */
    protected boolean hasNectarTurret() {
        return true;
    }

    /** Primary turret used for localization telemetry and shoot-window status. */
    protected Turret getPrimaryTurret() {
        return hasNectarTurret() ? nectar : pollen;
    }

    @Override
    public void init() {
        // Primary: Pinpoint Odometry; Secondary/Switchable: HuskyLens AprilTag camera
        odometry = PinpointOdometry.tryInit(hardwareMap, "pinpoint");
        turretCam = TagCamera.tryInit(hardwareMap, "turretHusky");
        preferPinpoint = (odometry != null);

        // Turrets & Feeder
        boolean useNectar = hasNectarTurret();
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
        }

        initTimer.reset();
        telemetry.addLine("Ready. Choose alliance: X = BLUE, A = RED");
    }

    /** Runs repeatedly before PLAY. Pick the alliance (and optionally Hive) here. */
    @Override
    public void init_loop() {
        if (gamepad1.x) alliance = "blue";
        if (gamepad1.a) alliance = "red";
        if (gamepad1.dpad_up) targetHiveNumber = 1;
        if (gamepad1.dpad_down) targetHiveNumber = 2;
        handleInitBAction();
        if (odometry != null) odometry.update();

        String activeAlliance = getActiveAlliance();
        telemetry.addData("Alliance", alliance == null ? "NOT SET (press X=blue or A=red, default BLUE)" : alliance.toUpperCase());
        telemetry.addData("Target Hive", "HIVE " + targetHiveNumber + " (D-Pad Up=1, Down=2)");
        telemetry.addData("Primary Loc", preferPinpoint ? "PINPOINT (Pinpoint=OK)" : "VISION (Pinpoint Missing!)");
        telemetry.addData("Camera", turretCam != null ? "READY (Y switches in match)" : "NOT FOUND");
        telemetry.addData("Turret Zero", getTurretZeroStatus());
        telemetry.addData("Start Pose", getStartPoseDescription(activeAlliance));
        telemetry.addLine("Press PLAY when ready.");
        telemetry.update();
    }

    protected String getActiveAlliance() {
        return alliance != null ? alliance : DEFAULT_ALLIANCE;
    }

    protected void handleInitBAction() {
        if (gamepad1.b) {
            PinpointOdometry.clearSavedFieldPose();
            Turret.clearSavedTurretZeros();
            if (hasNectarTurret()) {
                nectar.resetTurretAtStartAngle(false);
            }
            pollen.resetTurretAtStartAngle(false);
        }
    }

    protected String getTurretZeroStatus() {
        if (Turret.hasAnySavedTurretZero()) {
            return "AUTO SAVED [B=Reset +90°]";
        }
        if (hasNectarTurret()) {
            return String.format(java.util.Locale.US, "START +90° (N:%.0f° P:%.0f°)",
                    nectar.getMeasuredTurretDeg(), pollen.getMeasuredTurretDeg());
        }
        return String.format(java.util.Locale.US, "START +90° (P:%.0f°)",
                pollen.getMeasuredTurretDeg());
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
        swerveDrive.resetEncoders();
        initTurretStartZeros();
        if (odometry != null && odometry.isPoseValid()) {
            swerveDrive.setFieldForwardHeadingDeg(90.0);
        } else {
            swerveDrive.resetYaw();
        }
        shooterOn = false;
        autoShootEnabled = true;
        autoShootTimer.reset();

        lastRightTrigger = gamepad1.right_trigger > 0.3;
        lastRightBumper = gamepad1.right_bumper;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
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
        // ----- Odometry update & Target Hive toggle -----
        if (odometry != null) {
            odometry.update();
        }
        if (gamepad1.dpad_up) {
            targetHiveNumber = 1;
            if (odometry != null) odometry.setTargetByAlliance(alliance, 1);
        } else if (gamepad1.dpad_down) {
            targetHiveNumber = 2;
            if (odometry != null) odometry.setTargetByAlliance(alliance, 2);
        }

        // ----- Swerve Drive Inputs & Yaw Reset -----
        if (gamepad1.back || gamepad1.guide) {
            swerveDrive.resetYaw();
        }

        float strafeX = deadzone(gamepad1.left_stick_x);
        float strafeY = deadzone(-gamepad1.left_stick_y);
        float rotate  = deadzone(gamepad1.right_stick_x);
        double driveDemand = Math.min(1.0, Math.max(Math.hypot(strafeX, strafeY), Math.abs(rotate)));

        // ----- Intake controls (Left Trigger: Full Intake, Left Bumper: Reverse) -----
        if (intakeMotor != null) {
            if (gamepad1.left_trigger > 0.3) {
                intakeMotor.setPower(1.0);
            } else if (gamepad1.left_bumper) {
                intakeMotor.setPower(-1.0);
            } else {
                intakeMotor.setPower(0.0);
            }
        }

        // ----- Shooter Toggle (RB), Auto-Shoot Toggle (X), Primary Localization Toggle (Y) -----
        boolean useNectar = hasNectarTurret();
        Turret primaryTurret = getPrimaryTurret();

        boolean rbPressed = gamepad1.right_bumper && !lastRightBumper;
        lastRightBumper = gamepad1.right_bumper;
        if (rbPressed) {
            shooterOn = !shooterOn;
        }

        boolean xPressed = gamepad1.x && !lastX;
        lastX = gamepad1.x;
        if (xPressed) {
            autoShootEnabled = !autoShootEnabled;
        }

        boolean yPressed = gamepad1.y && !lastY;
        lastY = gamepad1.y;
        if (yPressed) {
            if (preferPinpoint && turretCam != null) {
                preferPinpoint = false;
            } else if (!preferPinpoint && odometry != null) {
                preferPinpoint = true;
            }
            if (useNectar) {
                nectar.setOdometryPrimary(preferPinpoint);
            }
            pollen.setOdometryPrimary(preferPinpoint);
        }

        // ----- Manual shot trigger (always fires, even if auto-shoot is off or from risky distances/angles) -----
        boolean triggerPressed = gamepad1.right_trigger > 0.3;
        boolean triggerJustPressed = triggerPressed && !lastRightTrigger;
        lastRightTrigger = triggerPressed;

        if (triggerJustPressed && !feeder.isBusy()) {
            feeder.fireShots(BALLS_PER_VOLLEY);
            autoShootTimer.reset();
        }

        // ----- Energy Prioritization: Swerve while driving, Turret while attempting to shoot -----
        boolean attemptingToShoot = feeder.isBusy()
                || triggerPressed
                || (shooterOn && autoShootEnabled && primaryTurret.isInShootGeometry());

        double flywheelCap;
        double driveScale;
        String powerPriority;
        if (attemptingToShoot) {
            flywheelCap = 1.0;
            driveScale = swerveDrive.getSpeedScale() * SHOOT_PRIORITY_DRIVE_SCALE;
            powerPriority = "TURRET (Shoot Priority)";
        } else if (driveDemand > DRIVE_DEMAND_DEADBAND) {
            driveScale = swerveDrive.getSpeedScale();
            double t = (driveDemand - DRIVE_DEMAND_DEADBAND) / (1.0 - DRIVE_DEMAND_DEADBAND);
            flywheelCap = 1.0 - t * (1.0 - SWERVE_PRIORITY_FLY_CAP_MIN);
            powerPriority = String.format(java.util.Locale.US, "SWERVE (Fly Cap %.0f%%)", flywheelCap * 100.0);
        } else {
            driveScale = swerveDrive.getSpeedScale();
            flywheelCap = 1.0;
            powerPriority = "IDLE (Full Headroom)";
        }

        // Keep flywheels spinning if shooter toggle is ON, or while feeder is busy shooting a volley
        boolean shouldFlywheelsSpin = shooterOn || feeder.isBusy();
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
        if (useNectar) {
            nectar.update(alliance);
        }
        pollen.update(alliance);

        swerveDrive.move(strafeX, strafeY, rotate, driveScale);

        boolean turretsReady = useNectar
                ? (nectar.readyToShoot() && pollen.readyToShoot())
                : pollen.readyToShoot();

        // Check if we are in ideal shooting window (in range, correct orientation, locked aim, flywheels at speed)
        boolean inIdealShootingWindow = useNectar
                ? (nectar.inIdealShootingWindow() && pollen.readyToShoot())
                : pollen.inIdealShootingWindow();

        // ----- Auto-shoot: fires automatically when shooter is ON, in range & orientation -----
        if (autoShootEnabled && shooterOn && inIdealShootingWindow && !feeder.isBusy() && autoShootTimer.seconds() >= AUTO_SHOOT_COOLDOWN_SEC) {
            feeder.fireShots(BALLS_PER_VOLLEY);
            autoShootTimer.reset();
        }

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
        telemetry.addData("Target Hive", "Hive " + targetHiveNumber);
        telemetry.addData("Primary Loc (Y)", "%s -> Active: %s", primaryLabel, activeSource);
        telemetry.addData("Power Priority", powerPriority);
        telemetry.addData("Shooter (RB)", shooterOn ? "ON (Spinning)" : "OFF");
        telemetry.addData("Auto-Shoot (X)", autoShootEnabled ? "ENABLED (Auto in Zone)" : "DISABLED (Risky / Manual Mode)");
        telemetry.addData("Shoot Window", inIdealShootingWindow ? "IDEAL (Aligned & In Range)"
                : (primaryTurret.isTooFar() ? "TOO FAR (>96 in)" : (Math.abs(primaryTurret.getTurretDeg()) > Turret.MAX_AUTO_TURRET_ANGLE_DEG ? "TURRET TOO OBLIQUE" : "ALIGNING / SPINNING UP")));
        telemetry.addData("Status", feeder.isBusy() ? "SHOOTING VOLLEY"
                : (inIdealShootingWindow && shooterOn ? "AUTO-FIRING" : "IDLE"));

        if ((useNectar && nectar.isTooFar()) || pollen.isTooFar()) {
            telemetry.addLine("!! TOO FAR - drive closer !!");
        }

        if (pinpointHealthy) {
            telemetry.addData("Pose", "X: %.1f, Y: %.1f, H: %.1f° | Spd: %.1f in/s | Lead: %.2fs (Tgt: %.1f, %.1f)",
                    odometry.getX(), odometry.getY(), odometry.getHeadingDeg(),
                    odometry.getSpeedInPerSec(), primaryTurret.getLeadTimeSec(),
                    odometry.getTargetX(), odometry.getTargetY());
        } else {
            telemetry.addData("Pose", "PINPOINT UNAVAILABLE");
        }
        telemetry.addData(useNectar ? "Nectar dist / aim" : "Pollen dist / aim", "%.1f in / %.1f° (ready: %s)",
                primaryTurret.getDistanceIn(), primaryTurret.getAimErrorDeg(), primaryTurret.readyToShoot());
        if (useNectar) {
            telemetry.addData("Turret Angle", "N:%.1f°->%.1f° [%s] | P:%.1f°->%.1f° [%s] (Max ±%.0f°)",
                    nectar.getTurretDeg(), nectar.getTargetTurretDeg(), nectar.getTurretPanState(),
                    pollen.getTurretDeg(), pollen.getTargetTurretDeg(), pollen.getTurretPanState(),
                    Turret.MAX_AUTO_TURRET_ANGLE_DEG);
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

package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.TurretCode.Turret;
import org.firstinspires.ftc.teamcode.TurretCode.TurretAutoLogic;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.LoopCacheHelper;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.localization.TagCamera;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * Shared state machine for RedForagerAuto and BlueForagerAuto
 * (Red-frame coordinates mirrored across X = 72.0" for Blue).
 *
 * Sequence:
 *   1. Shoot preloads into Hive 1 while sweeping Hive 1 corral + dwell for fallen balls.
 *   2. Sprint upfield along corridor while shooting on the move into Hive 2.
 *   2b. Check Hive 2 tipping; if not tipped, divert to Flower 1 and shoot Hive 2.
 *   3. Sweep upfield floor for spilled balls.
 *   4. Sprint downfield curve while shooting on the move into Hive 1.
 *   5. Time-gated Endgame: Garden volley + Alliance Flower tap -> Park.
 */
public abstract class ForagerAutoBase extends OpMode {

    // ---------- TUNE: timing and hardware values ----------
    protected static final double AIM_MAX_SECONDS           = 1.5;   // max time to wait for turrets to aim
    protected static final int    SHOTS_PER_VOLLEY          = 4;     // balls fed per volley
    protected static final double GARDEN_INTAKE_SECONDS     = 1.0;   // dwell time at garden
    protected static final double FIRST_HIVE_FALL_SECONDS   = 1.0;   // wait after Hive 1 tips to intake fallen elements
    protected static final double FLOWER_INTAKE_SECONDS     = 0.6;   // quick tap dwell at alliance flower
    protected static final double HIVE_TIP_CHECK_SECONDS    = 0.40;  // time to observe if Hive 2 is tipping
    protected static final double HIVE_TIP_CHECK_MAX_SEC    = 1.25;  // ceiling while turret rotates toward Hive 2
    protected static final double FLOWER_ONE_INTAKE_SECONDS = 1.2;   // dwell time to intake from Flower 1
    protected static final double INTAKE_POWER              = 0.70;  // intake motor power (70%)
    protected static final double MATCH_DURATION_SECONDS    = 30.0;
    protected static final double BONUS_TIME_THRESHOLD      = 7.5;   // Go for Garden bonus only if >= 7.5s left
    protected static final double FLOWER_TIME_THRESHOLD     = 4.5;   // Tap Alliance Flower if >= 4.5s left

    private final String alliance;
    private final boolean isBlue;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---------- Field Positions (canonical Red, mirrored for Blue) ----------
    private Pose startPose;
    private Pose corralSweepOne;
    private Pose upfieldCorridor;
    private Pose intakeFlowerOne;
    private Pose shootHiveTwoAfterFlower;
    private Pose corralSweepTwoPrep;
    private Pose corralSweepTwo;
    private Pose downfieldHome;
    private Pose intakeGarden;
    private Pose shootGarden;
    private Pose allianceFlower;
    private Pose parkPose;

    // ---------- Pedro Paths ----------
    private Path toCorralSweepOne, toUpfieldCorridor, toCorralSweepTwoPrep,
                 toCorralSweepTwo, toDownfieldHome, toIntakeGarden, toShootGarden,
                 toAllianceFlower, toParkFromFlower, toParkDirect, toParkFromGardenShot,
                 toFlowerOne, toShootHiveTwoAfterFlower, toCorralSweepTwoFromShot;

    // ---------- Hardware ----------
    private Follower follower;
    private TagCamera turretCam;
    private final PinpointOdometry odometry = PinpointOdometry.forExternalPose();
    private final Turret nectar = Turret.stationaryNectar();
    private final Turret pollen = Turret.pollen();
    private final TurretAutoLogic feeder = new TurretAutoLogic();
    private final LoopCacheHelper loopCache = new LoopCacheHelper();
    private DcMotor intakeMotor;
    private double lastIntakePower = Double.NaN;

    // ---------- State Machine ----------
    private enum State {
        SHOOT_PRELOAD_AND_CORRAL_ONE,
        WAIT_FIRST_HIVE_FALL,
        SPRINT_UPFIELD_AND_SHOOT_MOVE_ONE,
        CHECK_HIVE_TWO_TIPPING,
        DRIVE_TO_FLOWER_ONE,
        INTAKE_FLOWER_ONE,
        DRIVE_TO_SHOOT_HIVE_TWO_AFTER_FLOWER,
        AIM_HIVE_TWO_AFTER_FLOWER,
        SHOOT_HIVE_TWO_AFTER_FLOWER,
        CORRAL_SWEEP_TWO_FROM_SHOT,
        CORRAL_SWEEP_TWO_PREP,
        CORRAL_SWEEP_TWO,
        SPRINT_DOWNFIELD_AND_SHOOT_MOVE_TWO,
        DRIVE_TO_INTAKE_GARDEN,
        INTAKE_GARDEN,
        DRIVE_TO_SHOOT_GARDEN,
        AIM_SHOOT_GARDEN,
        SHOOT_GARDEN,
        DRIVE_TO_ALLIANCE_FLOWER,
        DWELL_ALLIANCE_FLOWER,
        DRIVE_TO_PARK_FROM_FLOWER,
        DRIVE_TO_PARK_DIRECT,
        DRIVE_TO_PARK_FROM_GARDEN,
        DONE
    }

    private State state = State.SHOOT_PRELOAD_AND_CORRAL_ONE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private final ElapsedTime tipObservationTimer = new ElapsedTime();
    private boolean tipObservationStarted = false;
    private boolean intakedFromFlowerOne = false;

    protected ForagerAutoBase(String alliance) {
        this.alliance = alliance.toLowerCase();
        this.isBlue = FieldConstants.isBlue(this.alliance);
    }

    @Override
    public void init() {
        buildPaths();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        Turret.clearSavedTurretZeros();
        turretCam = TagCamera.tryInit(hardwareMap, "turretHusky");
        pollen.init(hardwareMap, turretCam, turretCam, false);
        nectar.init(hardwareMap, turretCam, null, false);
        nectar.setMasterTurret(pollen);

        setTargetHive(1);
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        nectar.setOdometry(odometry);
        pollen.setOdometry(odometry);
        nectar.setOdometryPrimary(false);   // Vision primary so tipping checks still read clusterName
        pollen.setOdometryPrimary(false);
        feeder.tryInit(hardwareMap);

        intakeMotor = hardwareMap.tryGet(DcMotor.class, "intakeMotor");
        if (intakeMotor == null) {
            telemetry.addLine("WARNING: intakeMotor not found!");
        } else {
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            setIntakePower(0.0);
        }

        loopCache.init(hardwareMap);
        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addLine("Forager Auto Initialized.");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        loopCache.refresh();
        follower.update();
        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Encoder Src", "OctoQuad (I2C)");
        telemetry.addData("Pose", "X: %.1f, Y: %.1f, Heading: %.1f deg",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addLine("Ready. Press PLAY.");
        telemetry.update();
    }

    @Override
    public void start() {
        matchTimer.reset();
        Constants.resetPodEncoders();
        nectar.resetTurretAtStartAngle(true);
        pollen.resetTurretAtStartAngle(true);
        intakedFromFlowerOne = false;
        odometry.resetVelocityTracking();
        odometry.updateExternalPose(
                follower.pose().x(),
                follower.pose().y(),
                Math.toDegrees(follower.pose().heading()));
        setState(State.SHOOT_PRELOAD_AND_CORRAL_ONE);
    }

    @Override
    public void loop() {
        loopCache.refresh();
        follower.update();
        double poseX = follower.pose().x();
        double poseY = follower.pose().y();
        double poseHeadingDeg = Math.toDegrees(follower.pose().heading());
        PinpointOdometry.saveFieldPose(poseX, poseY, poseHeadingDeg);
        odometry.updateExternalPose(poseX, poseY, poseHeadingDeg);

        if (turretCam != null && shouldPollCamera(state)) {
            turretCam.update();
        }
        pollen.update(alliance);
        nectar.update(alliance);
        feeder.update(turretsReady());

        switch (state) {
            case SHOOT_PRELOAD_AND_CORRAL_ONE:
                if (stateTimer.seconds() > 0.05 && !follower.isBusy() && !feeder.isBusy()) {
                    setState(State.WAIT_FIRST_HIVE_FALL);
                }
                break;

            case WAIT_FIRST_HIVE_FALL:
                if (stateTimer.seconds() >= FIRST_HIVE_FALL_SECONDS) {
                    setState(State.SPRINT_UPFIELD_AND_SHOOT_MOVE_ONE);
                }
                break;

            case SPRINT_UPFIELD_AND_SHOOT_MOVE_ONE:
                if (stateTimer.seconds() > 0.05 && !follower.isBusy() && !feeder.isBusy()) {
                    setState(State.CHECK_HIVE_TWO_TIPPING);
                }
                break;

            case CHECK_HIVE_TWO_TIPPING:
                if (isHiveTwoTipCheckTimedOut()) {
                    // Hive 2 tipped (tags absent once turret is aimed) -> sweep spilled floor balls
                    setState(State.CORRAL_SWEEP_TWO_PREP);
                } else if (stateTimer.seconds() >= 0.25 && isTargetClusterVisible(2)) {
                    // Hive 2 tag still upright -> divert to upfield Flower 1
                    setState(State.DRIVE_TO_FLOWER_ONE);
                }
                break;

            case DRIVE_TO_FLOWER_ONE:
                if (!follower.isBusy()) {
                    setState(State.INTAKE_FLOWER_ONE);
                }
                break;

            case INTAKE_FLOWER_ONE:
                if (stateTimer.seconds() >= FLOWER_ONE_INTAKE_SECONDS) {
                    setIntakePower(0.0);
                    intakedFromFlowerOne = true;
                    setState(State.DRIVE_TO_SHOOT_HIVE_TWO_AFTER_FLOWER);
                }
                break;

            case DRIVE_TO_SHOOT_HIVE_TWO_AFTER_FLOWER:
                if (!follower.isBusy()) {
                    setState(turretsReady() ? State.SHOOT_HIVE_TWO_AFTER_FLOWER : State.AIM_HIVE_TWO_AFTER_FLOWER);
                }
                break;

            case AIM_HIVE_TWO_AFTER_FLOWER:
                if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_HIVE_TWO_AFTER_FLOWER);
                }
                break;

            case SHOOT_HIVE_TWO_AFTER_FLOWER:
                if (!feeder.isBusy()) {
                    setState(State.CORRAL_SWEEP_TWO_FROM_SHOT);
                }
                break;

            case CORRAL_SWEEP_TWO_FROM_SHOT:
                if (!follower.isBusy()) {
                    setState(State.SPRINT_DOWNFIELD_AND_SHOOT_MOVE_TWO);
                }
                break;

            case CORRAL_SWEEP_TWO_PREP:
                if (!follower.isBusy()) {
                    setState(State.CORRAL_SWEEP_TWO);
                }
                break;

            case CORRAL_SWEEP_TWO:
                if (!follower.isBusy()) {
                    setState(State.SPRINT_DOWNFIELD_AND_SHOOT_MOVE_TWO);
                }
                break;

            case SPRINT_DOWNFIELD_AND_SHOOT_MOVE_TWO:
                if (stateTimer.seconds() > 0.05 && !follower.isBusy() && !feeder.isBusy()) {
                    if (getRemainingMatchSeconds() >= BONUS_TIME_THRESHOLD) {
                        setState(State.DRIVE_TO_INTAKE_GARDEN);
                    } else {
                        setState(State.DRIVE_TO_PARK_DIRECT);
                    }
                }
                break;

            case DRIVE_TO_INTAKE_GARDEN:
                if (!follower.isBusy()) {
                    setState(State.INTAKE_GARDEN);
                }
                break;

            case INTAKE_GARDEN:
                if (stateTimer.seconds() >= GARDEN_INTAKE_SECONDS) {
                    setIntakePower(0.0);
                    setState(State.DRIVE_TO_SHOOT_GARDEN);
                }
                break;

            case DRIVE_TO_SHOOT_GARDEN:
                if (!follower.isBusy()) {
                    setState(turretsReady() ? State.SHOOT_GARDEN : State.AIM_SHOOT_GARDEN);
                }
                break;

            case AIM_SHOOT_GARDEN:
                if (turretsReady() || stateTimer.seconds() >= AIM_MAX_SECONDS) {
                    setState(State.SHOOT_GARDEN);
                }
                break;

            case SHOOT_GARDEN:
                if (!feeder.isBusy()) {
                    if (getRemainingMatchSeconds() >= FLOWER_TIME_THRESHOLD) {
                        setState(State.DRIVE_TO_ALLIANCE_FLOWER);
                    } else {
                        setState(State.DRIVE_TO_PARK_FROM_GARDEN);
                    }
                }
                break;

            case DRIVE_TO_ALLIANCE_FLOWER:
                if (!follower.isBusy()) {
                    setState(State.DWELL_ALLIANCE_FLOWER);
                }
                break;

            case DWELL_ALLIANCE_FLOWER:
                if (stateTimer.seconds() >= FLOWER_INTAKE_SECONDS) {
                    setState(State.DRIVE_TO_PARK_FROM_FLOWER);
                }
                break;

            case DRIVE_TO_PARK_FROM_FLOWER:
            case DRIVE_TO_PARK_DIRECT:
            case DRIVE_TO_PARK_FROM_GARDEN:
                if (!follower.isBusy()) {
                    setState(State.DONE);
                }
                break;

            case DONE:
                break;
        }

        telemetry.addData("Alliance", alliance.toUpperCase());
        telemetry.addData("Time Left", "%.1f s", getRemainingMatchSeconds());
        telemetry.addData("State", state);
        telemetry.addData("Intaked Flower 1", intakedFromFlowerOne);
        telemetry.addData("X", "%.1f", poseX);
        telemetry.addData("Y", "%.1f", poseY);
        telemetry.addData("Heading (deg)", "%.1f", poseHeadingDeg);
        telemetry.addData("Feeder Busy", feeder.isBusy());
        telemetry.addData("Hive Cluster", pollen.getClusterName() == null ? "NONE" : pollen.getClusterName());
        telemetry.addData("Nectar Ready", nectar.readyToShoot());
        telemetry.addData("Pollen Ready", pollen.readyToShoot());
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            follower.stop();
        }
        nectar.stop();
        pollen.stop();
        feeder.stop();
        setIntakePower(0.0);
    }

    private double getRemainingMatchSeconds() {
        return Math.max(0.0, MATCH_DURATION_SECONDS - matchTimer.seconds());
    }

    private boolean turretsReady() {
        return pollen.readyToShoot() && (!nectar.isFlywheelOn() || nectar.isAtTargetRpm());
    }

    private void setFlywheels(boolean on) {
        nectar.setFlywheelOn(on);
        pollen.setFlywheelOn(on);
    }

    private void setTargetHive(int hiveNumber) {
        odometry.setTargetByAlliance(alliance, hiveNumber);
        nectar.setTargetHiveNumber(hiveNumber);
        pollen.setTargetHiveNumber(hiveNumber);
    }

    private boolean isTargetClusterVisible(int hiveNumber) {
        String cluster = pollen.getClusterName();
        return cluster != null && cluster.equalsIgnoreCase(FieldConstants.getHiveClusterName(alliance, hiveNumber));
    }

    private boolean isHiveTwoTipCheckTimedOut() {
        boolean facingHive = !pollen.hasTurretEncoder() || Math.abs(pollen.getAimErrorDeg()) <= 15.0;
        if (facingHive && !tipObservationStarted) {
            tipObservationStarted = true;
            tipObservationTimer.reset();
        }
        return (!isTargetClusterVisible(2) && tipObservationStarted && tipObservationTimer.seconds() >= HIVE_TIP_CHECK_SECONDS)
                || (!isTargetClusterVisible(2) && stateTimer.seconds() >= HIVE_TIP_CHECK_MAX_SEC);
    }

    private boolean shouldPollCamera(State s) {
        return s != State.DRIVE_TO_FLOWER_ONE
                && s != State.INTAKE_FLOWER_ONE
                && s != State.DRIVE_TO_INTAKE_GARDEN
                && s != State.INTAKE_GARDEN
                && s != State.DRIVE_TO_ALLIANCE_FLOWER
                && s != State.DWELL_ALLIANCE_FLOWER
                && s != State.DRIVE_TO_PARK_FROM_FLOWER
                && s != State.DRIVE_TO_PARK_DIRECT
                && s != State.DRIVE_TO_PARK_FROM_GARDEN
                && s != State.DONE;
    }

    private void setIntakePower(double power) {
        if (intakeMotor != null && (Double.isNaN(lastIntakePower) || power != lastIntakePower)) {
            intakeMotor.setPower(power);
            lastIntakePower = power;
        }
    }

    private void setState(State next) {
        state = next;
        stateTimer.reset();

        switch (state) {
            case SHOOT_PRELOAD_AND_CORRAL_ONE:
                setTargetHive(1);
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralSweepOne);
                break;

            case WAIT_FIRST_HIVE_FALL:
                setIntakePower(INTAKE_POWER);
                break;

            case SPRINT_UPFIELD_AND_SHOOT_MOVE_ONE:
                setTargetHive(2);
                setIntakePower(0.0);
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                follower.follow(toUpfieldCorridor);
                break;

            case CHECK_HIVE_TWO_TIPPING:
                tipObservationStarted = false;
                setTargetHive(2);
                setFlywheels(false);
                setIntakePower(0.0);
                break;

            case DRIVE_TO_FLOWER_ONE:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toFlowerOne);
                break;

            case INTAKE_FLOWER_ONE:
                setIntakePower(INTAKE_POWER);
                break;

            case DRIVE_TO_SHOOT_HIVE_TWO_AFTER_FLOWER:
                setTargetHive(2);
                setIntakePower(0.0);
                setFlywheels(true);
                follower.follow(toShootHiveTwoAfterFlower);
                break;

            case AIM_HIVE_TWO_AFTER_FLOWER:
                setFlywheels(true);
                break;

            case SHOOT_HIVE_TWO_AFTER_FLOWER:
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                break;

            case CORRAL_SWEEP_TWO_FROM_SHOT:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralSweepTwoFromShot);
                break;

            case CORRAL_SWEEP_TWO_PREP:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralSweepTwoPrep);
                break;

            case CORRAL_SWEEP_TWO:
                setIntakePower(INTAKE_POWER);
                follower.follow(toCorralSweepTwo);
                break;

            case SPRINT_DOWNFIELD_AND_SHOOT_MOVE_TWO:
                setTargetHive(1);
                setIntakePower(0.0);
                setFlywheels(true);
                feeder.fireShots(SHOTS_PER_VOLLEY);
                follower.follow(toDownfieldHome);
                break;

            case DRIVE_TO_INTAKE_GARDEN:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toIntakeGarden);
                break;

            case INTAKE_GARDEN:
                setIntakePower(INTAKE_POWER);
                break;

            case DRIVE_TO_SHOOT_GARDEN:
                setTargetHive(1);
                setIntakePower(0.0);
                setFlywheels(true);
                follower.follow(toShootGarden);
                break;

            case AIM_SHOOT_GARDEN:
                setFlywheels(true);
                break;

            case SHOOT_GARDEN:
                feeder.fireShots(SHOTS_PER_VOLLEY);
                break;

            case DRIVE_TO_ALLIANCE_FLOWER:
                setFlywheels(false);
                setIntakePower(INTAKE_POWER);
                follower.follow(toAllianceFlower);
                break;

            case DWELL_ALLIANCE_FLOWER:
                break;

            case DRIVE_TO_PARK_FROM_FLOWER:
                setIntakePower(0.0);
                follower.follow(toParkFromFlower);
                break;

            case DRIVE_TO_PARK_DIRECT:
                setFlywheels(false);
                setIntakePower(0.0);
                follower.follow(toParkDirect);
                break;

            case DRIVE_TO_PARK_FROM_GARDEN:
                setFlywheels(false);
                setIntakePower(0.0);
                follower.follow(toParkFromGardenShot);
                break;

            case DONE:
                setFlywheels(false);
                feeder.stop();
                setIntakePower(0.0);
                break;
        }
    }

    private void buildPaths() {
        startPose               = pose(54.815, 14.518, 90.0);
        corralSweepOne          = pose(61.333, 22.568, 120.0);
        upfieldCorridor         = pose(62.753, 101.913, 90.0);
        intakeFlowerOne         = pose(47.147, 132.632, 90.0);
        shootHiveTwoAfterFlower = pose(46.982, 108.624, 270.0);
        corralSweepTwoPrep      = pose(53.668, 118.939, 180.0);
        corralSweepTwo          = pose(29.091, 100.747, 270.0);
        downfieldHome           = pose(47.302, 8.221, 180.0);
        intakeGarden            = pose(7.419, 7.691, 180.0);
        shootGarden             = pose(54.752, 23.899, 90.0);
        allianceFlower          = pose(7.629, 46.602, 180.0);
        parkPose                = pose(7.702, 95.799, 90.0);

        toCorralSweepOne = line(startPose, corralSweepOne).linear(startPose, corralSweepOne);
        toUpfieldCorridor = line(corralSweepOne, upfieldCorridor).linear(corralSweepOne, upfieldCorridor);
        toFlowerOne = line(upfieldCorridor, intakeFlowerOne).constant(intakeFlowerOne.heading());
        toShootHiveTwoAfterFlower = line(intakeFlowerOne, shootHiveTwoAfterFlower)
                .linear(intakeFlowerOne, shootHiveTwoAfterFlower);
        toCorralSweepTwoFromShot = line(shootHiveTwoAfterFlower, corralSweepTwo)
                .constant(corralSweepTwo.heading());
        toCorralSweepTwoPrep = line(upfieldCorridor, corralSweepTwoPrep)
                .linear(upfieldCorridor, corralSweepTwoPrep);
        toCorralSweepTwo = bezierRed(corralSweepTwoPrep, corralSweepTwo, 43.5, 117.5, 32.5, 109.5)
                .linear(corralSweepTwoPrep, corralSweepTwo);

        double downfieldCpX = isBlue ? FieldConstants.mirrorX(23.248) : 23.248;
        toDownfieldHome = bezier(corralSweepTwo, downfieldHome, downfieldCpX, 52.473)
                .linear(corralSweepTwo, downfieldHome);

        toIntakeGarden = line(downfieldHome, intakeGarden).constant(intakeGarden.heading());
        toShootGarden = line(intakeGarden, shootGarden).linear(intakeGarden, shootGarden);
        toAllianceFlower = line(shootGarden, allianceFlower).linear(shootGarden, allianceFlower);
        toParkFromFlower = line(allianceFlower, parkPose).constant(parkPose.heading());
        toParkDirect = line(downfieldHome, parkPose).linear(downfieldHome, parkPose);
        toParkFromGardenShot = line(shootGarden, parkPose).linear(shootGarden, parkPose);
    }

    private Pose pose(double redX, double redY, double redHeadingDeg) {
        double x = isBlue ? FieldConstants.mirrorX(redX) : redX;
        double h = isBlue ? FieldConstants.mirrorHeadingDeg(redHeadingDeg) : FieldConstants.normalizeDeg360(redHeadingDeg);
        return poseFactory.of(x, redY, h);
    }

    private Path bezierRed(Pose from, Pose to, double... redControlXY) {
        Vector2D[] points = new Vector2D[redControlXY.length / 2 + 2];
        points[0] = Vector2D.cartesian(from.x(), from.y());
        for (int i = 0; i < redControlXY.length / 2; i++) {
            double rx = redControlXY[2 * i];
            double ry = redControlXY[2 * i + 1];
            points[i + 1] = Vector2D.cartesian(isBlue ? FieldConstants.mirrorX(rx) : rx, ry);
        }
        points[points.length - 1] = Vector2D.cartesian(to.x(), to.y());
        return curve(points);
    }

    private static Path bezier(Pose from, Pose to, double... controlXY) {
        Vector2D[] points = new Vector2D[controlXY.length / 2 + 2];
        points[0] = Vector2D.cartesian(from.x(), from.y());
        for (int i = 0; i < controlXY.length / 2; i++) {
            points[i + 1] = Vector2D.cartesian(controlXY[2 * i], controlXY[2 * i + 1]);
        }
        points[points.length - 1] = Vector2D.cartesian(to.x(), to.y());
        return curve(points);
    }
}

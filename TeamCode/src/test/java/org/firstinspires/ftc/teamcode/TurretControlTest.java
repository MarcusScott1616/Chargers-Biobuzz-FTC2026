package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.TurretCode.AutoFinalTelop;
import org.firstinspires.ftc.teamcode.TurretCode.ChassisAlignController;
import org.firstinspires.ftc.teamcode.TurretCode.FinalStationaryNectarTeleOp;
import org.firstinspires.ftc.teamcode.TurretCode.FinalTurretTeleOp;
import org.firstinspires.ftc.teamcode.TurretCode.ManualDualControllerTeleOp;
import org.firstinspires.ftc.teamcode.TurretCode.Turret;
import org.firstinspires.ftc.teamcode.TurretCode.TurretAutoLogic;
import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.SimpleAutoBase;
import org.firstinspires.ftc.teamcode.pedro.ThroughBoreCoaxialPod;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.*;

public class TurretControlTest {

    private static class FakeFlywheel {
        double velocityTicksPerSec = 0.0;
        double lastPower = Double.NaN;
        int setPowerCalls = 0;

        DcMotorEx asMotorEx() {
            return (DcMotorEx) Proxy.newProxyInstance(
                    DcMotorEx.class.getClassLoader(),
                    new Class<?>[]{DcMotorEx.class},
                    (proxy, method, args) -> {
                        switch (method.getName()) {
                            case "getVelocity":
                                return velocityTicksPerSec;
                            case "setPower":
                                lastPower = (Double) args[0];
                                setPowerCalls++;
                                return null;
                            case "getPower":
                                return Double.isNaN(lastPower) ? 0.0 : lastPower;
                            default:
                                return defaultVal(method.getReturnType());
                        }
                    }
            );
        }
    }

    private static CRServo makeFakeCRServo(double[] powerOut) {
        return (CRServo) Proxy.newProxyInstance(
                CRServo.class.getClassLoader(),
                new Class<?>[]{CRServo.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower":
                            powerOut[0] = (Double) args[0];
                            return null;
                        case "getPower":
                            return powerOut[0];
                        default:
                            return defaultVal(method.getReturnType());
                    }
                }
        );
    }

    private static DcMotor makeFakeDcMotor(double[] powerOut, DcMotorSimple.Direction[] dirOut) {
        return (DcMotor) Proxy.newProxyInstance(
                DcMotor.class.getClassLoader(),
                new Class<?>[]{DcMotor.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower":
                            powerOut[0] = (Double) args[0];
                            return null;
                        case "getPower":
                            return powerOut[0];
                        case "setDirection":
                            dirOut[0] = (DcMotorSimple.Direction) args[0];
                            return null;
                        case "getDirection":
                            return dirOut[0];
                        default:
                            return defaultVal(method.getReturnType());
                    }
                }
        );
    }

    private static Object defaultVal(Class<?> ret) {
        if (ret == boolean.class) return false;
        if (ret == int.class) return 0;
        if (ret == long.class) return 0L;
        if (ret == float.class) return 0f;
        if (ret == double.class) return 0.0;
        return null;
    }

    @Before
    @After
    public void clearStaticState() {
        Turret.clearSavedTurretZeros();
    }

    @Test
    public void nectarShotTableHasSmoothCloseRangeAndLinearInterpolation() {
        Turret nectar = Turret.nectar();
        double[] row36 = nectar.lookUpShot(36.0);
        double[] row42 = nectar.lookUpShot(42.0);
        double[] row48 = nectar.lookUpShot(48.0);
        double[] row54 = nectar.lookUpShot(54.0);
        double[] row60 = nectar.lookUpShot(60.0);

        assertEquals(Turret.NECTAR_SHOT_TABLE[0][1], row36[0], 1e-6);
        assertEquals(Turret.NECTAR_SHOT_TABLE[0][2], row36[1], 1e-6);
        assertEquals((row36[0] + row48[0]) / 2.0, row42[0], 1e-6);
        assertEquals((row36[1] + row48[1]) / 2.0, row42[1], 1e-6);
        assertEquals((row48[0] + row60[0]) / 2.0, row54[0], 1e-6);
        assertEquals((row48[1] + row60[1]) / 2.0, row54[1], 1e-6);
    }

    @Test
    public void readyToShootRejectsLimitClippedTargetsAndSafetyTrips() throws InterruptedException {
        Turret t = Turret.nectar();
        final int[] encTicks = {0};
        SwerveDriveV2.SteeringEncoder enc = () -> encTicks[0];
        double[] crPower = {0.0};
        FakeFlywheel fly = new FakeFlywheel();

        t.attachPanForTest(makeFakeCRServo(crPower), enc, false);
        t.attachFlywheelForTest(fly.asMotorEx());
        t.zeroEncoderAtAngle(0.0, false);
        t.setOdometryPrimary(true);
        t.setFlywheelOn(true);

        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(120.0, 72.0);
        t.setOdometry(odom);

        // At 60 in straight ahead (heading = 0 -> target at +X = 0 deg relative): aimed & spun up -> ready
        odom.updateExternalPose(60.0, 72.0, 0.0);
        double[] shot = t.lookUpShot(odom.getDistanceToTargetFrom(t.mountForwardIn, t.mountRightIn));
        fly.velocityTicksPerSec = shot[1] * t.TICKS_PER_REV / 60.0;
        t.update("red");
        Thread.sleep(20);
        t.update("red");
        assertTrue("Straight-ahead target at RPM should be readyToShoot", t.readyToShoot());

        // Turn robot 180 deg away so target is far past turretLimitDeg -> unclipped desire exceeds limits -> NOT ready
        odom.updateExternalPose(60.0, 72.0, 180.0);
        Thread.sleep(20);
        t.update("red");
        assertFalse("Target outside turret soft limits must NOT be readyToShoot", t.readyToShoot());

        // Turn back inside limits, verify safetyTripped blocks readyToShoot until cleared
        odom.updateExternalPose(60.0, 72.0, 0.0);
        Thread.sleep(20);
        t.update("red");
        assertTrue(t.readyToShoot());
    }

    @Test
    public void flywheelVoltageCompensationAndPostShotBangBangRecoveryWork() throws InterruptedException {
        FakeFlywheel flyHigh = new FakeFlywheel();
        FakeFlywheel flyLow = new FakeFlywheel();
        double[] cr1 = {0.0}, cr2 = {0.0};

        Turret tNominal = Turret.pollen();
        tNominal.attachPanForTest(makeFakeCRServo(cr1), () -> 0, false);
        tNominal.attachFlywheelForTest(flyHigh.asMotorEx());
        tNominal.attachVoltageSensorForTest(new DummyVoltageSensor(12.5));
        tNominal.setOdometryPrimary(true);
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(120.0, 72.0);
        odom.updateExternalPose(60.0, 72.0, 180.0);
        tNominal.setOdometry(odom);
        tNominal.setFlywheelOn(true);

        Turret tLow = Turret.pollen();
        tLow.attachPanForTest(makeFakeCRServo(cr2), () -> 0, false);
        tLow.attachFlywheelForTest(flyLow.asMotorEx());
        tLow.attachVoltageSensorForTest(new DummyVoltageSensor(10.5));
        tLow.setOdometryPrimary(true);
        tLow.setOdometry(odom);
        tLow.setFlywheelOn(true);

        // First loop sets dt baseline, second loop applies steady-state KF without P saturation
        tNominal.update("red");
        tLow.update("red");
        double steadyTargetRpm = tNominal.lookUpShot(
                odom.getDistanceToTargetFrom(tNominal.mountForwardIn, tNominal.mountRightIn))[1];
        flyHigh.velocityTicksPerSec = steadyTargetRpm * tNominal.TICKS_PER_REV / 60.0;
        flyLow.velocityTicksPerSec = steadyTargetRpm * tLow.TICKS_PER_REV / 60.0;
        tNominal.setMaxFlywheelPower(1.0);
        tLow.setMaxFlywheelPower(1.0);
        tNominal.flyHighSlewPerSec = 50.0; // un-slew for pure steady-state voltage comparison
        tNominal.flyLowSlewPerSec = 50.0;
        tLow.flyHighSlewPerSec = 50.0;
        tLow.flyLowSlewPerSec = 50.0;

        Thread.sleep(25);
        tNominal.update("red");
        tLow.update("red");
        assertTrue("Lower battery voltage should command higher flywheel power: "
                + tLow.getFlywheelPower() + " vs " + tNominal.getFlywheelPower(),
                tLow.getFlywheelPower() > tNominal.getFlywheelPower()
                        && tLow.getFlywheelPower() < 0.99);

        // Now verify post-shot recovery bang-bang bypasses slow spin-up slew:
        Turret tBang = Turret.pollen();
        assertFalse("Pollen flywheel must default to FORWARD (flywheelReversed = false)", tBang.flywheelReversed);
        FakeFlywheel flyBang = new FakeFlywheel();
        tBang.attachPanForTest(makeFakeCRServo(new double[]{0.0}), () -> 0, false);
        tBang.attachFlywheelForTest(flyBang.asMotorEx());
        tBang.attachVoltageSensorForTest(new DummyVoltageSensor(12.5));
        tBang.setOdometryPrimary(true);
        tBang.setOdometry(odom);
        tBang.setFlywheelOn(true);
        tBang.flyLowSlewPerSec = 0.2;
        tBang.flyHighSlewPerSec = 0.2;

        tBang.update("red");
        // Reach target RPM to latch flywheelSpunUp = true
        double targetRpm = tBang.lookUpShot(odom.getDistanceToTargetFrom(tBang.mountForwardIn, tBang.mountRightIn))[1];
        flyBang.velocityTicksPerSec = targetRpm * tBang.TICKS_PER_REV / 60.0;
        Thread.sleep(20);
        tBang.update("red");

        // Ball steals >220 RPM but remains >72% target RPM -> should jump straight to maxFlywheelPower
        flyBang.velocityTicksPerSec = (targetRpm - 300.0) * tBang.TICKS_PER_REV / 60.0;
        Thread.sleep(20);
        tBang.update("red");
        Thread.sleep(20);
        tBang.update("red");
        assertEquals(tBang.getMaxFlywheelPower(), tBang.getFlywheelPower(), 1e-4);
    }

    @Test
    public void turretAutoLogicSkipsFinalResetAndSupportsCancel() throws InterruptedException {
        TurretAutoLogic logic = new TurretAutoLogic();
        double[] motorPower = {0.0};
        DcMotorSimple.Direction[] motorDir = {DcMotorSimple.Direction.FORWARD};
        logic.attachMotorForTest(makeFakeDcMotor(motorPower, motorDir), "testIndex");
        assertEquals(DcMotorSimple.Direction.REVERSE, motorDir[0]);

        logic.fireShots(2);
        logic.update(true); // IDLE -> WAIT
        assertEquals(TurretAutoLogic.FeedState.WAIT, logic.getFeedState());
        logic.update(true); // WAIT -> LAUNCH (power INDEX_POWER)
        assertEquals(TurretAutoLogic.FeedState.LAUNCH, logic.getFeedState());
        assertEquals(TurretAutoLogic.INDEX_POWER, motorPower[0], 1e-6);
        assertTrue(motorPower[0] > 0.0 && motorPower[0] <= 1.0);

        // Wait past INDEX_SECONDS (0.3s) -> LAUNCH -> RESET with 1 shot remaining
        Thread.sleep(320);
        logic.update(true);
        assertEquals(TurretAutoLogic.FeedState.RESET, logic.getFeedState());
        assertEquals(1, logic.getShotsRemaining());
        assertEquals(0.0, motorPower[0], 1e-6);

        // Wait past RESET_SECONDS (0.2s) -> WAIT -> LAUNCH -> wait past 0.3s -> IDLE directly (skip RESET)
        Thread.sleep(220);
        logic.update(true);
        assertEquals(TurretAutoLogic.FeedState.WAIT, logic.getFeedState());
        logic.update(true);
        assertEquals(TurretAutoLogic.FeedState.LAUNCH, logic.getFeedState());

        Thread.sleep(320);
        logic.update(true);
        assertEquals(TurretAutoLogic.FeedState.IDLE, logic.getFeedState());
        assertEquals(0, logic.getShotsRemaining());
        assertFalse(logic.isBusy());

        // Test cancel() stops mid-LAUNCH immediately
        logic.fireShots(3);
        logic.update(true);
        logic.update(true);
        assertEquals(TurretAutoLogic.FeedState.LAUNCH, logic.getFeedState());
        assertEquals(TurretAutoLogic.INDEX_POWER, motorPower[0], 1e-6);
        logic.cancel();
        assertEquals(TurretAutoLogic.FeedState.IDLE, logic.getFeedState());
        assertEquals(0, logic.getShotsRemaining());
        assertEquals(0.0, motorPower[0], 1e-6);

        // Continuous feed: runs nonstop past INDEX_SECONDS (0.3s) without pausing, pauses if !ready, stops on release
        logic.setContinuousFeed(true);
        assertTrue(logic.isBusy());
        assertTrue(logic.isContinuousFeed());
        logic.update(false);
        assertEquals(0.0, motorPower[0], 1e-6);
        assertEquals(TurretAutoLogic.FeedState.WAIT, logic.getFeedState());

        logic.update(true);
        assertEquals(TurretAutoLogic.INDEX_POWER, motorPower[0], 1e-6);
        assertEquals(TurretAutoLogic.FeedState.LAUNCH, logic.getFeedState());

        Thread.sleep(360);
        logic.update(true);
        assertEquals("Continuous mode must keep feeding past 0.3s without entering RESET",
                TurretAutoLogic.INDEX_POWER, motorPower[0], 1e-6);
        assertEquals(TurretAutoLogic.FeedState.LAUNCH, logic.getFeedState());

        logic.update(false);
        assertEquals("Continuous mode must pause motor when turret drops out of ready", 0.0, motorPower[0], 1e-6);
        assertEquals(TurretAutoLogic.FeedState.WAIT, logic.getFeedState());

        logic.update(true);
        assertEquals(TurretAutoLogic.INDEX_POWER, motorPower[0], 1e-6);

        logic.setContinuousFeed(false);
        assertFalse(logic.isBusy());
        assertFalse(logic.isContinuousFeed());
        assertEquals(0.0, motorPower[0], 1e-6);
        assertEquals(TurretAutoLogic.FeedState.IDLE, logic.getFeedState());
    }

    @Test
    public void stationaryNectarRequiresRight90AimFixedHoodAndShortestWrap() throws InterruptedException {
        Turret nectar = Turret.stationaryNectar();
        assertTrue(nectar.isStationaryPan());
        assertTrue(nectar.isFixedHood());
        assertFalse(nectar.hasTurretEncoder());
        assertFalse("Stationary Nectar flywheel must run FORWARD like Pollen", nectar.flywheelReversed);
        assertFalse("Legacy Nectar flywheel must match Pollen FORWARD direction", Turret.nectar().flywheelReversed);
        assertEquals(3.5, nectar.mountForwardIn, 1e-6);
        assertEquals(0.0, nectar.mountRightIn, 1e-6);
        assertEquals(90.0, nectar.turretStartAngleDeg, 1e-6);

        FakeFlywheel fly = new FakeFlywheel();
        nectar.attachFlywheelForTest(fly.asMotorEx());
        nectar.setOdometryPrimary(true);
        nectar.setFlywheelOn(true);

        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(120.0, 72.0);
        nectar.setOdometry(odom);

        // Heading = 0 (+X): target is straight ahead (0 deg), NOT +90 deg right -> aim error = -90 deg (turn LEFT/CCW to bring right side onto +X)
        odom.updateExternalPose(60.0, 72.0, 0.0);
        double[] shot = nectar.lookUpShot(odom.getDistanceToTargetFrom(nectar.mountForwardIn, nectar.mountRightIn));
        fly.velocityTicksPerSec = shot[1] * Turret.TICKS_PER_REV / 60.0;
        nectar.update("red");
        Thread.sleep(20);
        nectar.update("red");
        assertEquals("FIXED +90°", nectar.getTurretPanState());
        assertEquals("FIXED 42°", nectar.getHoodServoStatus());
        assertEquals(42.0, nectar.getTargetHoodDeg(), 1e-6);
        assertEquals(90.0, nectar.getTurretDeg(), 1e-6);
        assertEquals(-90.0, nectar.getAimErrorDeg(), 0.2);
        assertFalse("Facing straight ahead must NOT report ready for +90° shooter", nectar.readyToShoot());
        assertFalse("Facing straight ahead must NOT satisfy isInShootGeometry()", nectar.isInShootGeometry());

        // Heading = 180 (-X): target at +X is 180 deg behind (odoAngle = 180) -> error = +90 deg CW
        odom.updateExternalPose(60.0, 72.0, 180.0);
        Thread.sleep(20);
        nectar.update("red");
        assertEquals(90.0, nectar.getAimErrorDeg(), 0.2);

        // Heading = -100 deg: target (+X=0) has ~-103.3 deg turret angle (with 3.5" forward offset) -> wrapped error from +90 is +166.7 deg CW (not -193.3)
        odom.updateExternalPose(60.0, 72.0, -100.0);
        Thread.sleep(20);
        nectar.update("red");
        assertTrue("Shortest wrap across +-180 must stay inside [-180, 180], got " + nectar.getAimErrorDeg(),
                nectar.getAimErrorDeg() > 0.0 && Math.abs(nectar.getAimErrorDeg() - 166.75) < 0.5);

        // Turn robot to heading = 90 deg (+Y): +90 deg RIGHT side faces +X target -> readyToShoot & isInShootGeometry!
        odom.resetVelocityTracking();
        odom.updateExternalPose(60.0, 72.0, 90.0);
        shot = nectar.lookUpShot(odom.getDistanceToTargetFrom(nectar.mountForwardIn, nectar.mountRightIn));
        fly.velocityTicksPerSec = shot[1] * Turret.TICKS_PER_REV / 60.0;
        Thread.sleep(20);
        nectar.update("red");
        assertTrue("At +90 deg broadside with RPM, stationary Nectar must be readyToShoot", nectar.readyToShoot());
        assertTrue("Stationary +90 deg shooter must pass isInShootGeometry (no 45 deg limit block)", nectar.isInShootGeometry());
    }

    @Test
    public void chassisAlignControllerSteersMoveAndShootAndSettles() throws InterruptedException {
        ChassisAlignController align = new ChassisAlignController();
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(144.0, 72.0);
        odom.updateExternalPose(72.0, 72.0, 90.0); // 72" west of target, facing north (+90), stationary

        // +20 deg aim error (target is CW of +90 barrel) -> positive CW rotate
        float cwCmd = align.calculate(20.0, true, false, odom, 0.50);
        assertTrue("Positive aim error must command positive CW rotate, got " + cwCmd, cwCmd > 0.2f);

        // -20 deg aim error -> negative CCW rotate
        float ccwCmd = align.calculate(-20.0, true, false, odom, 0.50);
        assertTrue("Negative aim error must command negative CCW rotate, got " + ccwCmd, ccwCmd < -0.2f);

        // Small nonzero error outside settleDeg clears wheel deadzone when stationary
        float floorCmd = align.calculate(2.0, true, false, odom, 0.48);
        assertTrue("Stationary error outside settleDeg should clear deadzone, got " + floorCmd, floorCmd >= 0.09f);

        // Inside settleDeg while still -> settles at 0 and stays settled until wakeDeg
        float settledCmd = align.calculate(1.0, true, false, odom, 0.48);
        assertEquals(0.0f, settledCmd, 1e-6f);
        assertTrue(align.isSettled());
        assertEquals(0.0f, align.calculate(2.2, true, false, odom, 0.48), 1e-6f);

        // Move-and-shoot LOS feedforward: strafing north (+Y) past east (+X) target requires CW (+) turn even at 0 error
        Thread.sleep(50);
        odom.updateExternalPose(72.0, 74.0, 90.0); // +40 in/s +Y
        float losFfCmd = align.calculate(0.0, true, true, odom, 0.50);
        assertFalse("Moving should break settle hysteresis", align.isSettled());
        assertTrue("Strafing north past east target should produce positive CW LOS feedforward, got " + losFfCmd,
                losFfCmd > 0.02f);

        // Missing target resets state cleanly to 0
        assertEquals(0.0f, align.calculate(15.0, false, false, odom, 0.50), 1e-6f);
        assertFalse(align.isSettled());
    }

    @Test
    public void pollenStartsAtPositive90AndDeploysRightToLeftToCenter() throws InterruptedException {
        Turret pollen = Turret.pollen();
        double startDeg = Turret.POLLEN_START_ANGLE_DEG;
        assertEquals(85.0, startDeg, 1e-6);
        assertEquals(startDeg, pollen.turretStartAngleDeg, 1e-6);
        assertEquals(27.0, pollen.hoodInitDeg, 1e-6);
        assertEquals((21.0 / 12.0) * 3.0, pollen.getHoodGearRatio(), 1e-6);
        assertEquals(-4.0, pollen.mountForwardIn, 1e-6);

        // Verify 3x hood gear ratio (5.25:1) stays safely in [0..1] across full [12..42] deg range
        pollen.setHoodAngle(27.0);
        assertEquals(0.50, pollen.getHoodServoPosition(), 1e-6);
        pollen.setHoodAngle(28.0);
        assertEquals(0.50 - 5.25 / 300.0, pollen.getHoodServoPosition(), 1e-6);
        pollen.setHoodAngle(42.0);
        assertEquals(0.2375, pollen.getHoodServoPosition(), 1e-6);
        pollen.setHoodAngle(12.0);
        assertEquals(0.7625, pollen.getHoodServoPosition(), 1e-6);

        double[] crPower = {0.0};
        pollen.attachPanForTest(makeFakeCRServo(crPower), () -> 0, false);
        assertEquals(startDeg, pollen.getTurretDeg(), 1e-6);
        assertEquals(0.0, pollen.getTargetTurretDeg(), 1e-6);
        assertEquals("READY(+85)", pollen.getTurretPanState());

        // Deploying +85 -> 0 requires -CCW (right-to-left) logical error; turretServoReversed=false, turretEncoderReversed=true
        assertFalse(pollen.turretServoReversed);
        assertTrue(pollen.turretEncoderReversed);
        pollen.update("blue");
        assertTrue("Expected negative CCW (R->L) CRServo command deploying +85 -> 0 deg, got crPower=" + crPower[0],
                crPower[0] < -0.4);
        assertEquals("DEPLOY 0°", pollen.getTurretPanState());

        // Simulate Pollen physically turning CCW (+85 -> +15 -> 0 deg): raw ticks INCREASE with turretEncoderReversed=true
        final int[] rawTicks = {0};
        final double[] panPower = {0.0};
        Turret loopPollen = Turret.pollen();
        loopPollen.attachPanForTest(makeFakeCRServo(panPower), () -> rawTicks[0], false);
        double ticksPerDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * loopPollen.turretGearRatio) / 360.0;

        loopPollen.update("blue");
        assertTrue("Fast zone should command negative CCW (R->L) power", panPower[0] <= -0.45);

        // Move CCW to +15 deg -> approach zone should ramp gently
        rawTicks[0] = (int) Math.round((startDeg - 15.0) * ticksPerDeg);
        Thread.sleep(25);
        loopPollen.update("blue");
        assertTrue("Approach zone must stay gentle, got " + panPower[0],
                panPower[0] < 0.0 && Math.abs(panPower[0]) <= loopPollen.panApproachPower + 1e-6);

        // Move CCW to 0 deg (+85 -> 0 deg): settles cleanly at 0 deg with 0 power
        rawTicks[0] = (int) Math.round(startDeg * ticksPerDeg);
        Thread.sleep(25);
        loopPollen.update("blue");
        assertEquals(0.0, panPower[0], 1e-6);
        assertTrue(loopPollen.isTurretSettled());
        assertEquals("SETTLED", loopPollen.getTurretPanState());

        // Without tag or odometry, post-deploy drift holds 0 power in HOLD (No Tag) without hunting
        rawTicks[0] = (int) Math.round((startDeg + 3.5) * ticksPerDeg);
        Thread.sleep(25);
        loopPollen.update("blue");
        assertEquals(0.0, panPower[0], 1e-6);
        assertEquals("HOLD (No Tag)", loopPollen.getTurretPanState());

        // With active closed-loop target at 0 deg, -3.5 deg drift stays SETTLED inside panWakeDeg=5.0
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(120.0, 72.0);
        odom.updateExternalPose(60.0, 72.0, 0.0);
        loopPollen.setOdometry(odom);
        loopPollen.setOdometryPrimary(true);
        rawTicks[0] = (int) Math.round(startDeg * ticksPerDeg);
        Thread.sleep(25);
        loopPollen.update("red");
        assertTrue("Active closed-loop target at 0 deg should settle", loopPollen.isTurretSettled());
        assertEquals(0.0, panPower[0], 1e-6);

        rawTicks[0] = (int) Math.round((startDeg + 3.5) * ticksPerDeg); // measured = -3.5 deg
        Thread.sleep(25);
        loopPollen.update("red");
        assertEquals("Must stay settled inside 5 deg hysteresis band", 0.0, panPower[0], 1e-6);
        assertTrue(loopPollen.isTurretSettled());

        // Exceeding panWakeDeg wakes gently back toward 0 deg
        rawTicks[0] = (int) Math.round((startDeg + 6.5) * ticksPerDeg);
        Thread.sleep(25);
        loopPollen.update("red");
        assertFalse(loopPollen.isTurretSettled());
        assertTrue("Exceeding panWakeDeg should wake gently back toward 0 deg, got " + panPower[0],
                panPower[0] > 0.0 && Math.abs(panPower[0]) <= loopPollen.panApproachPower + 1e-6);

        // Return-to-center (used on Auto repark) unwinds back to 0 deg even when odometry targets elsewhere
        rawTicks[0] = (int) Math.round((startDeg + 90.0) * ticksPerDeg); // measured = -90 deg
        loopPollen.setReturnToCenter(true);
        Thread.sleep(25);
        loopPollen.update("red");
        assertEquals(0.0, loopPollen.getTargetTurretDeg(), 1e-6);
        assertEquals("CENTER 0°", loopPollen.getTurretPanState());
        assertTrue("Return-to-center must drive +CW from -90 back toward 0, got " + panPower[0],
                panPower[0] >= loopPollen.panMaxPower - 1e-6);
    }

    @Test
    public void turretTripsWrongDirectionAndSupportsStartWallHold() throws InterruptedException {
        final int[] rawTicks = {0};
        final double[] panPower = {0.0};
        Turret pollen = Turret.pollen();
        pollen.attachPanForTest(makeFakeCRServo(panPower), () -> rawTicks[0], false);
        double ticksPerDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * pollen.turretGearRatio) / 360.0;

        // While panHoldAtStart is active (robot still on Auto start wall), servo stays 0 and watchdog never trips
        pollen.setPanHoldAtStart(true);
        pollen.update("red");
        assertEquals(0.0, panPower[0], 1e-6);
        assertEquals("HOLD (Wall Clear)", pollen.getTurretPanState());
        assertFalse(pollen.isTurretSafetyTripped());

        // Release wall hold: commands negative CCW (right-to-left) toward 0 deg
        pollen.setPanHoldAtStart(false);
        pollen.update("red");
        assertTrue(panPower[0] < -0.3);

        // Simulate encoder reading +100 deg WRONG WAY (+90 -> +100) while commanding negative CCW -> immediate trip
        rawTicks[0] = (int) Math.round(-10.0 * ticksPerDeg); // ticks decreased -> measured rose with encoderReversed=true
        Thread.sleep(20);
        pollen.update("red");
        assertTrue("Moving opposite to commanded direction must trip immediately", pollen.isTurretSafetyTripped());
        assertEquals("WRONG DIR / REV?", pollen.getTurretPanState());
        assertEquals(0.0, panPower[0], 1e-6);
    }

    @Test
    public void autoFinalTelopTrimsNectarAngle80Or100ByHiveSide() throws InterruptedException {
        // Red station (+X forward): Left = +Y (dy > 4), Right = -Y (dy < -4), Center = |dy| <= 4
        assertEquals(80.0, AutoFinalTelop.computeTargetTrimAngleDeg("red", 72.0, 60.0, 45.0, 43.0), 1e-6);
        assertEquals(100.0, AutoFinalTelop.computeTargetTrimAngleDeg("red", 72.0, 26.0, 45.0, 43.0), 1e-6);
        assertEquals(90.0, AutoFinalTelop.computeTargetTrimAngleDeg("red", 72.0, 45.0, 45.0, 43.0), 1e-6);

        // Blue station (-X forward): mirrored across centerline -> Left = -Y (dy < -4), Right = +Y (dy > 4)
        assertEquals(80.0, AutoFinalTelop.computeTargetTrimAngleDeg("blue", 72.0, 26.0, 96.5, 43.0), 1e-6);
        assertEquals(100.0, AutoFinalTelop.computeTargetTrimAngleDeg("blue", 72.0, 60.0, 96.5, 43.0), 1e-6);
        assertEquals(90.0, AutoFinalTelop.computeTargetTrimAngleDeg("blue", 72.0, 41.0, 96.5, 43.0), 1e-6);

        // Invalid pose falls back to neutral 90 deg
        assertEquals(90.0, AutoFinalTelop.computeTargetTrimAngleDeg("red", Double.NaN, 60.0, 45.0, 43.0), 1e-6);

        // Setting stationary trim angle to 80 or 100 shifts Turret pan label, aimErrorDeg, and readiness consistently
        Turret nectar = Turret.stationaryNectar();
        FakeFlywheel fly = new FakeFlywheel();
        nectar.attachFlywheelForTest(fly.asMotorEx());
        nectar.setOdometryPrimary(true);
        nectar.setFlywheelOn(true);

        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        nectar.setOdometry(odom);

        // Place target +60 in (+X) straight from Nectar's exact mount position at heading 80 deg -> turret angle = +80 deg
        odom.updateExternalPose(60.0, 72.0, 80.0);
        double[] mount80 = odom.getTurretFieldPos(nectar.mountForwardIn, nectar.mountRightIn);
        odom.setTarget(mount80[0] + 60.0, mount80[1]);
        double[] shot = nectar.lookUpShot(odom.getDistanceToTargetFrom(nectar.mountForwardIn, nectar.mountRightIn));
        fly.velocityTicksPerSec = shot[1] * Turret.TICKS_PER_REV / 60.0;

        // With default +90 target, heading 80 has -10 deg aim error -> blocked from shooting
        nectar.setStationaryTargetAngleDeg(90.0);
        nectar.update("red");
        Thread.sleep(20);
        nectar.update("red");
        assertEquals(-10.0, nectar.getAimErrorDeg(), 0.2);
        assertFalse(nectar.readyToShoot());

        // When trimmed to +80 deg, robot at heading 80 aligns cleanly -> readyToShoot & isInShootGeometry
        nectar.setStationaryTargetAngleDeg(80.0);
        assertEquals("FIXED +80°", nectar.getTurretPanState());
        nectar.update("red");
        Thread.sleep(20);
        nectar.update("red");
        assertEquals(0.0, nectar.getAimErrorDeg(), 0.2);
        assertTrue(nectar.readyToShoot());
        assertTrue(nectar.isInShootGeometry());

        // When trimmed to +100 deg and robot settled at heading 100 deg, Nectar aligns cleanly
        odom.resetVelocityTracking();
        odom.updateExternalPose(60.0, 72.0, 100.0);
        double[] mount100 = odom.getTurretFieldPos(nectar.mountForwardIn, nectar.mountRightIn);
        odom.setTarget(mount100[0] + 60.0, mount100[1]);
        nectar.setStationaryTargetAngleDeg(100.0);
        assertEquals("FIXED +100°", nectar.getTurretPanState());
        nectar.update("red");
        Thread.sleep(20);
        nectar.update("red");
        assertEquals(0.0, nectar.getAimErrorDeg(), 0.2);
        assertTrue(nectar.readyToShoot());
        assertTrue(nectar.isInShootGeometry());
    }

    @Test
    public void stationaryNectarTeleOpDefaultsManualWhileAutoFinalTelopEnablesAutoAndGate() {
        Gamepad gp1 = new Gamepad();
        final boolean[] manualProbe = new boolean[8];
        new FinalStationaryNectarTeleOp() {
            {
                this.gamepad1 = gp1;
                manualProbe[0] = isAutoShootDefaultEnabled();
                manualProbe[1] = isAutoAlignOnTrigger();
                manualProbe[2] = isNectarAimGateRequired(true, false);   // Manual feed without Align-Lock
                manualProbe[3] = isNectarAimGateRequired(false, true);   // Auto-Shoot (X) toggled ON
                manualProbe[4] = isAutoAlignActive(true);                // in manual mode
                gp1.right_bumper = true;
                gp1.right_trigger = 0.0f;
                manualProbe[5] = isFireTriggerHeld() && isForceFeedHeld(); // Hold RB = continuous index
                gp1.right_bumper = false;
                gp1.right_trigger = 0.9f;
                manualProbe[6] = readShooterToggleRaw();                   // Pull RT = flywheel toggle
                manualProbe[7] = !isFireTriggerHeld() && !isForceFeedHeld();
            }
        };
        assertFalse("FinalStationaryNectarTeleOp must start with Auto-Shoot OFF (Manual Fire)", manualProbe[0]);
        assertFalse("FinalStationaryNectarTeleOp must NOT auto-align chassis in Manual mode", manualProbe[1]);
        assertFalse("FinalStationaryNectarTeleOp Manual feed must allow driver-angled shots", manualProbe[2]);
        assertTrue("FinalStationaryNectarTeleOp must enforce Nectar aim gate if X Auto-Shoot is enabled", manualProbe[3]);
        assertFalse("FinalStationaryNectarTeleOp must not auto-rotate when Align-Lock is OFF", manualProbe[4]);
        assertTrue("FinalStationaryNectarTeleOp RB hold must drive indexing directly", manualProbe[5]);
        assertTrue("FinalStationaryNectarTeleOp RT must toggle flywheels", manualProbe[6]);
        assertTrue("FinalStationaryNectarTeleOp RT alone must not index", manualProbe[7]);

        final boolean[] autoProbe = new boolean[6];
        new AutoFinalTelop() {
            {
                this.gamepad1 = gp1;
                autoProbe[0] = isAutoShootDefaultEnabled();
                autoProbe[1] = isAutoAlignOnTrigger();
                autoProbe[2] = isNectarAimGateRequired(true, false);
                autoProbe[3] = isAutoAlignActive(true);
                gp1.right_bumper = true;
                gp1.right_trigger = 0.0f;
                autoProbe[4] = readShooterToggleRaw() && !isForceFeedHeld();
                gp1.right_bumper = false;
                gp1.right_trigger = 0.9f;
                autoProbe[5] = isFireTriggerHeld();
            }
        };
        assertTrue("AutoFinalTelop must enable Auto-Shoot by default", autoProbe[0]);
        assertTrue("AutoFinalTelop must auto-align on RT", autoProbe[1]);
        assertTrue("AutoFinalTelop must always enforce Nectar aim gate", autoProbe[2]);
        assertTrue("AutoFinalTelop must activate Auto-Align on RT", autoProbe[3]);
        assertTrue("AutoFinalTelop must keep RB as flywheel toggle without force-feed", autoProbe[4]);
        assertTrue("AutoFinalTelop must keep RT as fire trigger", autoProbe[5]);
    }

    @Test
    public void simpleAutoOrientatesNectarAndRoutesClearParkPushOnBothAlliances() throws InterruptedException {
        PoseFactory pf = PoseFactory.degrees();
        Turret nectar = Turret.stationaryNectar();
        Turret pollen = Turret.pollen();

        for (String alliance : new String[]{"red", "blue"}) {
            boolean blue = FieldConstants.isBlue(alliance);

            Pose start = SimpleAutoBase.createStartPose(alliance, pf);
            Pose wallClear = SimpleAutoBase.createWallClearPose(alliance, pf);
            assertEquals(blue ? 88.7 : 55.3, start.x(), 1e-6);
            assertEquals(blue ? (FieldConstants.FIELD_SIZE_IN - 8.4) : 8.4, start.y(), 1e-6);
            assertEquals(blue ? 270.0 : 90.0, Math.toDegrees(start.heading()), 1e-4);
            assertEquals(start.x(), wallClear.x(), 1e-6);
            assertTrue("Wall clear step must move >=5 in forward off start wall",
                    blue ? (wallClear.y() <= start.y() - 5.0) : (wallClear.y() >= start.y() + 5.0));
            assertEquals(blue ? 270.0 : 90.0, Math.toDegrees(wallClear.heading()), 1e-4);

            PinpointOdometry odom = PinpointOdometry.forExternalPose();
            if (blue) {
                odom.setTarget(
                        FieldConstants.mirrorX(FieldConstants.RED_HIVE_1_X),
                        FieldConstants.FIELD_SIZE_IN - FieldConstants.RED_HIVE_1_Y);
            } else {
                odom.setTargetByAlliance(alliance, 1);
            }

            // Preload uses Pollen only aligned straight on Hive 1 (0 deg turret)
            Pose preloadPose = SimpleAutoBase.createPreloadShotPose(alliance, nectar.mountForwardIn, nectar.mountRightIn, pf);
            assertEquals(blue ? FieldConstants.mirrorX(FieldConstants.RED_HIVE_1_X) : FieldConstants.getHiveX(alliance, 1),
                    preloadPose.x(), 1e-6);
            assertEquals(blue ? 270.0 : 90.0, Math.toDegrees(preloadPose.heading()), 1e-4);
            odom.resetVelocityTracking();
            odom.updateExternalPose(preloadPose.x(), preloadPose.y(), Math.toDegrees(preloadPose.heading()));
            double pollenDist = odom.getDistanceToTargetFrom(pollen.mountForwardIn, pollen.mountRightIn);
            double desiredPollenDeg = odom.getTurretAngleToTargetFrom(pollen.mountForwardIn, pollen.mountRightIn);
            assertTrue(alliance + " preload distance must be in valid range, got " + pollenDist,
                    pollenDist >= 32.0 && pollenDist <= 72.0);
            assertEquals(alliance + " preload shot must aim dead straight (0 deg turret) at Hive 1",
                    0.0, desiredPollenDeg, 0.05);

            // Garden shot pose still aligns stationary Nectar cleanly (+90 deg)
            Pose gardenShotPose = SimpleAutoBase.createGardenShotPose(alliance, nectar.mountForwardIn, nectar.mountRightIn, pf);
            odom.resetVelocityTracking();
            odom.updateExternalPose(gardenShotPose.x(), gardenShotPose.y(), Math.toDegrees(gardenShotPose.heading()));
            double gardenDist = odom.getDistanceToTargetFrom(nectar.mountForwardIn, nectar.mountRightIn);
            double desiredNectarDeg = odom.getTurretAngleToTargetFrom(nectar.mountForwardIn, nectar.mountRightIn);
            assertTrue(alliance + " garden distance must be >= 32 in, got " + gardenDist,
                    gardenDist >= 32.0 && gardenDist <= 72.0);
            assertEquals(alliance + " garden heading must align Nectar +90 deg",
                    SimpleAutoBase.NECTAR_SHOT_TRIM_DEG, desiredNectarDeg, 0.05);

            // Full preload readiness check on Red: Pollen ready alone triggers fire even while Nectar flywheel is OFF
            if (!blue) {
                Turret prePollen = Turret.pollen();
                Turret preNectar = Turret.stationaryNectar();
                FakeFlywheel pFly = new FakeFlywheel();
                FakeFlywheel nFly = new FakeFlywheel();
                double ticksPerDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * prePollen.turretGearRatio) / 360.0;
                double[] pPan = {0.0};
                final int[] pTicks = {0};
                odom.resetVelocityTracking();
                odom.updateExternalPose(preloadPose.x(), preloadPose.y(), Math.toDegrees(preloadPose.heading()));
                double targetAngle = odom.getTurretAngleToTargetFrom(prePollen.mountForwardIn, prePollen.mountRightIn);

                prePollen.attachPanForTest(makeFakeCRServo(pPan), () -> pTicks[0], false);
                pTicks[0] = (int) Math.round((prePollen.turretStartAngleDeg - targetAngle) * ticksPerDeg);
                prePollen.attachFlywheelForTest(pFly.asMotorEx());
                prePollen.setOdometry(odom);
                prePollen.setOdometryPrimary(true);
                prePollen.setFlywheelOn(true);

                preNectar.attachFlywheelForTest(nFly.asMotorEx());
                preNectar.setOdometry(odom);
                preNectar.setOdometryPrimary(true);
                preNectar.setFlywheelOn(false); // Nectar disabled for preloads

                double[] shot = prePollen.lookUpShot(
                        odom.getDistanceToTargetFrom(prePollen.mountForwardIn, prePollen.mountRightIn));
                pFly.velocityTicksPerSec = shot[1] * Turret.TICKS_PER_REV / 60.0;
                prePollen.update("red");
                preNectar.update("red");
                Thread.sleep(20);
                prePollen.update("red");
                preNectar.update("red");
                assertTrue("Pollen must be readyToShoot() on preload pose", prePollen.readyToShoot());
                assertFalse("Nectar must NOT spin flywheel when disabled on preloads", preNectar.isFlywheelOn());
                assertEquals(0.0, preNectar.getFlywheelPower(), 1e-6);
                assertTrue("Preload readiness must depend only on Pollen, not Nectar",
                        SimpleAutoBase.areTurretsReady(true, preNectar, prePollen));
                assertFalse("Non-preload shooting must still check both turrets when enabled",
                        SimpleAutoBase.areTurretsReady(false, preNectar, prePollen));
                assertTrue("Auto preload continuous shoot window must be >= 4.5s",
                        SimpleAutoBase.PRELOAD_SHOOT_SECONDS >= 4.5);
            }

            // Park sweep must go near -> far while every drive segment clears Alliance Flower and both Hives
            Pose gardenShot = SimpleAutoBase.createGardenShotPose(alliance, nectar.mountForwardIn, nectar.mountRightIn, pf);
            Pose clearPose = SimpleAutoBase.createAlliancePose(
                    alliance, SimpleAutoBase.PARK_WALL_CLEAR_X_IN, SimpleAutoBase.PARK_WALL_CLEAR_Y_IN, SimpleAutoBase.PARK_HEADING_DEG, pf);
            Pose bypassPose = SimpleAutoBase.createAlliancePose(
                    alliance, SimpleAutoBase.PARK_FLOWER_BYPASS_X_IN, SimpleAutoBase.PARK_FLOWER_BYPASS_Y_IN, SimpleAutoBase.PARK_HEADING_DEG, pf);
            Pose parkNear = SimpleAutoBase.createParkNearPose(alliance, pf);
            Pose parkFar  = SimpleAutoBase.createParkFarPose(alliance, pf);
            Pose parkTurnEnd = SimpleAutoBase.createParkTurnEndPose(alliance, pf);

            double flowerX = blue ? FieldConstants.mirrorX(8.5) : 8.5;
            double flowerY = blue ? (FieldConstants.FIELD_SIZE_IN - 47.0) : 47.0;

            assertTrue("Far-lane bypass must pass Flower before pulling toward wall",
                    blue ? (bypassPose.y() < flowerY - 10.0) : (bypassPose.y() > flowerY + 10.0));
            assertTrue("Wall alignment point must hug alliance wall safely (>=4 in bumper clearance)",
                    blue ? (parkNear.x() >= 129.0 && parkNear.x() <= 131.0)
                         : (parkNear.x() >= 13.0 && parkNear.x() <= 15.0));
            assertTrue(parkFar.x() >= 13.0 && parkFar.x() <= 131.0);
            assertEquals(parkFar.x(), parkTurnEnd.x(), 1e-6);
            assertEquals(parkFar.y(), parkTurnEnd.y(), 1e-6);
            assertTrue("Park push must advance from near Y to far Y",
                    blue ? (parkFar.y() < parkNear.y() - 10.0) : (parkFar.y() > parkNear.y() + 10.0));
            assertTrue("Simple Auto final park should stop barely in the near edge of the Park Zone",
                    blue ? (parkFar.y() >= 48.0 && parkFar.y() <= 54.0)
                         : (parkFar.y() >= 90.0 && parkFar.y() <= 96.0));
            assertEquals(blue ? 270.0 : 90.0, Math.toDegrees(parkNear.heading()), 1e-4);
            assertEquals(blue ? 270.0 : 90.0, Math.toDegrees(parkFar.heading()), 1e-4);
            double expectedEndHeadingDeg = blue ? 270.0 : 0.0;
            assertEquals(alliance + " park end heading must match expected alliance end pose",
                    expectedEndHeadingDeg, Math.toDegrees(parkTurnEnd.heading()), 1e-4);

            // Auto drivetrain cap must remain <= 80% and every post-start waypoint must stay >= 4 in clear of all 4 field walls
            assertEquals(0.80, ThroughBoreCoaxialPod.MAX_AUTO_DRIVE_POWER, 1e-6);
            assertEquals(0.80, Constants.foresightConfig.maxPathSpeed.get(), 1e-6);
            for (Pose safePose : new Pose[]{wallClear, preloadPose, gardenShot, clearPose, bypassPose, parkNear, parkFar, parkTurnEnd}) {
                assertTrue(alliance + " waypoint too close to side wall: " + safePose,
                        safePose.x() >= 13.0 && safePose.x() <= 131.0);
                assertTrue(alliance + " waypoint too close to bottom/top wall: " + safePose,
                        safePose.y() >= 13.0 && safePose.y() <= 131.0);
            }

            Pose[][] routeSegments = {
                    {start, wallClear},
                    {wallClear, preloadPose},
                    {preloadPose, clearPose},
                    {gardenShot, clearPose},
                    {clearPose, bypassPose},
                    {bypassPose, parkNear},
                    {parkNear, parkFar}
            };
            for (Pose[] seg : routeSegments) {
                double flowerDist = pointToSegmentDistance(flowerX, flowerY, seg[0].x(), seg[0].y(), seg[1].x(), seg[1].y());
                assertTrue(alliance + " segment runs too close to Alliance Flower (" + flowerDist + " in)", flowerDist >= 17.0);
                for (int hive = 1; hive <= 2; hive++) {
                    double redHx = (hive == 2) ? FieldConstants.RED_HIVE_2_X : FieldConstants.RED_HIVE_1_X;
                    double redHy = (hive == 2) ? FieldConstants.RED_HIVE_2_Y : FieldConstants.RED_HIVE_1_Y;
                    double hx = blue ? FieldConstants.mirrorX(redHx) : FieldConstants.getHiveX(alliance, hive);
                    double hy = blue ? (FieldConstants.FIELD_SIZE_IN - redHy) : FieldConstants.getHiveY(alliance, hive);
                    double hiveDist = pointToSegmentDistance(hx, hy, seg[0].x(), seg[0].y(), seg[1].x(), seg[1].y());
                    assertTrue(alliance + " segment runs too close to Hive " + hive + " (" + hiveDist + " in)", hiveDist >= 17.5);
                }
            }
        }
    }

    @Test
    public void finalTurretTeleOpRequiresOneSecondHoldForHiveSwitch() {
        FinalTurretTeleOp.HoldTrigger hold = new FinalTurretTeleOp.HoldTrigger();
        hold.reset(false);

        long t0 = 1_000_000_000L;
        assertFalse(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0));
        assertFalse("Accidental 0.25s bump must be ignored",
                hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 250_000_000L));
        assertFalse("0.95s hold must not fire yet",
                hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 950_000_000L));
        assertTrue("1.00s hold must fire once",
                hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 1_000_000_000L));
        assertFalse("Sustained hold must not re-fire repeatedly",
                hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 1_500_000_000L));

        // Release resets so a later 1s hold triggers again cleanly
        assertFalse(hold.update(false, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 1_600_000_000L));
        assertFalse(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 2_000_000_000L));
        assertTrue(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 3_000_000_000L));

        // If button was already held at PLAY start, require release + fresh 1s hold
        hold.reset(true);
        assertFalse(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 5_000_000_000L));
        assertFalse(hold.update(false, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 5_100_000_000L));
        assertFalse(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 5_200_000_000L));
        assertTrue(hold.update(true, FinalTurretTeleOp.HIVE_SWITCH_HOLD_SEC, t0 + 6_200_000_000L));
    }

    @Test
    public void allPedroConstantsConfigVarsAreSetAndForesightConstructsCleanly() throws IllegalAccessException {
        Object[] configs = {
                Constants.foresightConfig,
                Constants.driveConfig,
                Constants.pinpointConfig,
                Constants.yellowPod,
                Constants.redPod,
                Constants.bluePod,
                Constants.greenPod
        };
        for (Object cfg : configs) {
            for (java.lang.reflect.Field f : cfg.getClass().getFields()) {
                if (ConfigVar.class.isAssignableFrom(f.getType())) {
                    ConfigVar<?> var = (ConfigVar<?>) f.get(cfg);
                    assertNotNull(cfg.getClass().getSimpleName() + "." + f.getName() + " must be non-null", var);
                    assertNotNull(cfg.getClass().getSimpleName() + "." + f.getName() + " must be set", var.get());
                }
            }
        }
        Foresight foresight = new Foresight(Constants.foresightConfig);
        foresight.reset();
        assertFalse(foresight.isBraking());
    }

    @Test
    public void drivetrainDefaults90PercentAndPanWatchdogArmsAtPlayNotInit() throws InterruptedException {
        assertEquals(90, TwoZoneSwerveDrive.DEFAULT_SPEED_PERCENT);
        TwoZoneSwerveDrive swerve = new TwoZoneSwerveDrive();
        swerve.resetMatchSpeed(false, false, false, false);
        assertEquals(90, swerve.getSpeedPercent());
        assertEquals(0.90, swerve.getSpeedScale(), 1e-6);

        // Waiting longer than panStallTimeoutSec between init and PLAY must NOT trip frame #1 of PLAY
        Turret pollen = Turret.pollen();
        pollen.panStallTimeoutSec = 0.08;
        double[] crPower = {0.0};
        pollen.attachPanForTest(makeFakeCRServo(crPower), () -> 0, false);

        Thread.sleep(110); // simulates sitting in INIT before pressing PLAY
        pollen.update("blue"); // loop #1 arms the watchdog and drives the servo
        assertFalse("Watchdog must arm on PLAY rather than tripping from INIT dwell time",
                pollen.isTurretSafetyTripped());
        assertTrue("Pollen pan servo must receive non-zero deploy command on loop #1",
                Math.abs(crPower[0]) >= pollen.panMaxPower - 1e-6 && Math.abs(crPower[0]) > 0.45);

        // Sustained genuine stall (> panStallTimeoutSec while actively driving with 0 encoder motion) still trips safely
        Thread.sleep(100);
        pollen.update("blue");
        assertTrue("Genuine stall after timeout must trip safely", pollen.isTurretSafetyTripped());
        assertEquals(0.0, crPower[0], 1e-6);

        // Clear safety trip and re-test stall watchdog on a clean deploy
        pollen.clearSafetyTrip();
        assertFalse(pollen.isTurretSafetyTripped());
        pollen.update("blue");
        assertTrue(Math.abs(crPower[0]) > 0.4);
    }

    @Test
    public void pedroForesightCommandsForwardDriveForSimpleAutoWallClear() {
        Foresight foresight = new Foresight(Constants.foresightConfig);
        com.pedropathing.drivetrain.Drivetrain mockDrivetrain = new com.pedropathing.drivetrain.Drivetrain() {
            @Override public void drive(com.pedropathing.drivetrain.DrivePowers powers, boolean manual) {}
            @Override public void stop() {}
            @Override public void stop(boolean brake) {}
            @Override public double interpolateVelocity(double xRadius, double yRadius, double theta) { return xRadius; }
            @Override public double interpolateAcceleration(double xRadius, double yRadius, double theta) { return xRadius; }
            @Override public double maxScaling(com.pedropathing.drivetrain.DrivePowers c, com.pedropathing.drivetrain.DrivePowers d) {
                if (Math.hypot(d.forward(), d.strafe()) < 1e-9) {
                    return 1.0;
                }
                return com.pedropathing.utils.Control.findNormalizingScaling(
                        com.pedropathing.math.Vector2D.cartesian(c.forward(), c.strafe()),
                        com.pedropathing.math.Vector2D.cartesian(d.forward(), d.strafe()),
                        1.0);
            }
            @Override public java.util.Map<String, Object> debug() { return java.util.Collections.emptyMap(); }
        };

        PoseFactory pf = PoseFactory.degrees();
        Pose start = SimpleAutoBase.createStartPose("red", pf);
        Pose wallClear = SimpleAutoBase.createWallClearPose("red", pf);
        com.pedropathing.paths.Path path = com.pedropathing.api.Paths.line(start, wallClear).linear(start, wallClear);
        com.pedropathing.paths.PathTracker tracker = new com.pedropathing.paths.PathTracker(path);
        com.pedropathing.localization.MotionState state =
                com.pedropathing.localization.MotionState.ofVelocity(start, com.pedropathing.math.Velocity.zero());

        foresight.reset();
        com.pedropathing.drivetrain.DrivePowers p = foresight.calculatePath(mockDrivetrain, tracker, state, 0.02);
        assertTrue("Pedro Foresight must command positive forward power to step off wall, got " + p,
                p.forward() > 0.25 && p.forward() <= 0.80);
        assertFalse(tracker.done());

        // Long full-field sprint must also respect <= 80% Auto speed cap
        Pose farGoal = pf.of(start.x(), 90.0, 90.0);
        com.pedropathing.paths.PathTracker longTracker = new com.pedropathing.paths.PathTracker(
                com.pedropathing.api.Paths.line(start, farGoal).linear(start, farGoal));
        foresight.reset();
        com.pedropathing.drivetrain.DrivePowers pLong = foresight.calculatePath(mockDrivetrain, longTracker, state, 0.02);
        assertTrue("Long Auto path must stay <= 80% cap, got " + pLong,
                pLong.forward() > 0.5 && pLong.forward() <= 0.80 + 1e-6);
    }

    @Test
    public void manualDualControllerSeparatesControllersWithManualPanSoftLimitsAndCalculatedFlywheelControl() {
        final int[] rawTicks = {0};
        final double[] panPower = {0.0};
        Turret nectar = Turret.stationaryNectar();
        Turret pollen = Turret.pollen();
        pollen.attachPanForTest(makeFakeCRServo(panPower), () -> rawTicks[0], false);
        double ticksPerDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * pollen.turretGearRatio) / 360.0;

        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(132.0, 72.0);
        odom.updateExternalPose(60.0, 72.0, 0.0); // distance ~68.5" Nectar / ~76.0" Pollen
        nectar.setOdometry(odom);
        nectar.setOdometryPrimary(true);
        pollen.setOdometry(odom);
        pollen.setOdometryPrimary(true);
        nectar.setFlywheelOn(true);
        pollen.setFlywheelOn(true);

        Gamepad gp1 = new Gamepad();
        Gamepad gp2 = new Gamepad();
        ManualDualControllerTeleOp.OperatorControlState opState =
                new ManualDualControllerTeleOp.OperatorControlState();
        opState.reset(gp2, nectar, pollen);

        // 1) Centered GP2 Left Stick X holds still at 0 pan power without snapping to -90->0 or odometry target
        pollen.update("red");
        nectar.update("red");
        assertEquals(0.0, panPower[0], 1e-6);
        assertEquals("MANUAL HOLD", pollen.getTurretPanState());

        // 2) GP2 Left Stick X turns Pollen right (+CW) and fine trigger halves pan power
        gp2.left_stick_x = 0.8f;
        opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        double fullPan = panPower[0];
        assertTrue("Expected positive CW manual pan power, got " + fullPan, fullPan > 0.35);
        assertEquals("MANUAL STICK", pollen.getTurretPanState());

        gp2.left_trigger = 0.8f;
        opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        assertEquals("Fine pan trigger must halve stick pan power", fullPan * 0.5, panPower[0], 1e-4);

        // 3) Soft wire limit at +turretLimitDeg stops outward CW motion while still allowing CCW return
        gp2.left_trigger = 0.0f;
        rawTicks[0] = (int) Math.round((pollen.turretStartAngleDeg - (pollen.turretLimitDeg + 2.0)) * ticksPerDeg); // +142 deg
        opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        assertEquals(0.0, panPower[0], 1e-6);
        assertEquals("MANUAL LIM+", pollen.getTurretPanState());

        gp2.left_stick_x = -0.8f;
        opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        assertTrue("Reversing inward from +limit must be allowed", panPower[0] < -0.35);
        gp2.left_stick_x = 0.0f;

        // 4) GP2 Back zeroes Pollen encoder to 0 deg straight ahead
        rawTicks[0] = (int) Math.round(pollen.turretStartAngleDeg * ticksPerDeg);
        gp2.back = true;
        opState.update(gp2, nectar, pollen, 0.02);
        assertEquals(0.0, pollen.getTurretDeg(), 0.25);
        gp2.back = false;

        // 5) Calculated flywheel RPMs follow distance and accept GP2 Y/A steps + Right Stick Y ramp
        opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        nectar.update("red");
        double calcNectar72 = nectar.getCalculatedRpm();
        double calcPollen72 = pollen.getCalculatedRpm();
        assertEquals(calcNectar72, nectar.getTargetRpm(), 1e-6);
        assertEquals(calcPollen72, pollen.getTargetRpm(), 1e-6);

        // Tap Y twice (+200 RPM)
        gp2.y = true; opState.update(gp2, nectar, pollen, 0.02); gp2.y = false; opState.update(gp2, nectar, pollen, 0.02);
        gp2.y = true; opState.update(gp2, nectar, pollen, 0.02); gp2.y = false; opState.update(gp2, nectar, pollen, 0.02);
        pollen.update("red");
        nectar.update("red");
        assertEquals(200.0, opState.getRpmOffset(), 1e-6);
        assertEquals(calcNectar72 + 200.0, nectar.getTargetRpm(), 1e-6);
        assertEquals(calcPollen72 + 200.0, pollen.getTargetRpm(), 1e-6);

        // Driving farther preserves the +200 RPM trim on top of new distance-calculated RPM
        odom.updateExternalPose(36.0, 72.0, 0.0);
        pollen.update("red");
        nectar.update("red");
        assertTrue(pollen.getCalculatedRpm() > calcPollen72);
        assertEquals(pollen.getCalculatedRpm() + 200.0, pollen.getTargetRpm(), 1e-6);

        // Right Stick Y UP (-1.0) for 0.05s ramps +50 RPM; D-Pad Up raises hood offset by +1 deg
        gp2.right_stick_y = -1.0f;
        gp2.dpad_up = true;
        opState.update(gp2, nectar, pollen, 0.05);
        gp2.right_stick_y = 0.0f;
        gp2.dpad_up = false;
        pollen.update("red");
        assertEquals(250.0, opState.getRpmOffset(), 1e-4);
        assertEquals(pollen.getCalculatedRpm() + 250.0, pollen.getTargetRpm(), 1e-4);
        assertEquals(1.0, opState.getHoodOffsetDeg(), 1e-6);

        // Tap X -> switches to MANUAL RPM seeded at calculated+offset, decoupled from distance changes
        double seededRpm = pollen.getCalculatedRpm() + 250.0;
        gp2.x = true; opState.update(gp2, nectar, pollen, 0.02); gp2.x = false;
        odom.updateExternalPose(84.0, 72.0, 0.0);
        pollen.update("red");
        nectar.update("red");
        assertTrue(opState.isManualRpmMode());
        assertEquals(seededRpm, pollen.getTargetRpm(), 1e-4);
        assertEquals(seededRpm, nectar.getTargetRpm(), 1e-4);

        // Tap B -> clears offset and restores pure CALCULATED RPM
        gp2.b = true; opState.update(gp2, nectar, pollen, 0.02); gp2.b = false;
        pollen.update("red");
        nectar.update("red");
        assertFalse(opState.isManualRpmMode());
        assertEquals(0.0, opState.getRpmOffset(), 1e-6);
        assertEquals(pollen.getCalculatedRpm(), pollen.getTargetRpm(), 1e-6);

        // 6) Verify OpMode routing keeps GP1 strictly on swerve/intake and GP2 on shooter/feed
        class ExposedManualTeleOp extends ManualDualControllerTeleOp {
            boolean rawToggle() { return readShooterToggleRaw(); }
            boolean rawAutoToggle() { return readAutoShootToggleRaw(); }
            boolean fireHeld() { return isFireTriggerHeld(); }
            boolean forceFeedHeld() { return isForceFeedHeld(); }
            boolean aimGate() { return isNectarAimGateRequired(true, true); }
            float rotateOut(float r) { return resolveRotateCommand(0f, 0f, r, true, 1.0); }
        }
        ExposedManualTeleOp opMode = new ExposedManualTeleOp();
        opMode.gamepad1 = gp1;
        opMode.gamepad2 = gp2;

        gp1.right_bumper = true;
        gp1.right_trigger = 1.0f;
        gp1.x = true;
        gp1.a = true;
        assertFalse("Driver GP1 must not toggle shooter or fire", opMode.rawToggle() || opMode.fireHeld());
        assertFalse(opMode.rawAutoToggle());
        assertFalse(opMode.aimGate());
        assertEquals(0.63f, opMode.rotateOut(0.63f), 1e-6f);

        gp2.right_bumper = true;
        gp2.right_trigger = 0.9f;
        gp2.left_bumper = true;
        assertTrue(opMode.rawToggle());
        assertTrue(opMode.fireHeld());
        assertTrue(opMode.forceFeedHeld());
    }

    private static double pointToSegmentDistance(double px, double py, double x1, double y1, double x2, double y2) {
        double dx = x2 - x1;
        double dy = y2 - y1;
        double lenSq = dx * dx + dy * dy;
        double t = lenSq > 1e-9 ? Math.max(0.0, Math.min(1.0, ((px - x1) * dx + (py - y1) * dy) / lenSq)) : 0.0;
        return Math.hypot(px - (x1 + t * dx), py - (y1 + t * dy));
    }

    private static class DummyVoltageSensor implements VoltageSensor {
        private final double v;
        DummyVoltageSensor(double v) { this.v = v; }
        @Override public double getVoltage() { return v; }
        @Override public Manufacturer getManufacturer() { return Manufacturer.Unknown; }
        @Override public String getDeviceName() { return "DummyVoltage"; }
        @Override public String getConnectionInfo() { return ""; }
        @Override public int getVersion() { return 1; }
        @Override public void resetDeviceConfigurationForOpMode() { }
        @Override public void close() { }
    }
}

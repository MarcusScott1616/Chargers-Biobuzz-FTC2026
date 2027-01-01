package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.ThroughBoreCoaxialPod;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

import static org.junit.Assert.*;

public class TwoZoneSteerControllerTest {

    @Before
    @After
    public void clearSavedPodZerosBetweenTests() {
        TwoZoneSwerveDrive.clearSavedPodZeros();
    }

    @Test
    public void steerControllerSettlesAndWakesWithHysteresis() {
        TwoZoneSwerveDrive.SteerController ctrl = new TwoZoneSwerveDrive.SteerController();

        // Far outside slow zone: full FAST_TURN_POWER
        double pFast = ctrl.calculate(Math.toRadians(45.0), false, false);
        assertEquals(TwoZoneSwerveDrive.FAST_TURN_POWER, pFast, 1e-6);
        assertFalse(ctrl.isSettled());

        // Inside STEER_TOLERANCE_DEG (2.5 deg): settles to 0
        double pSettled = ctrl.calculate(Math.toRadians(2.0), false, false);
        assertEquals(0.0, pSettled, 1e-6);
        assertTrue(ctrl.isSettled());

        // Drift to 4.0 deg (still <= STEER_WAKE_DEG = 5.0): stays settled at 0
        double pDeadbandHold = ctrl.calculate(Math.toRadians(4.0), false, false);
        assertEquals(0.0, pDeadbandHold, 1e-6);
        assertTrue(ctrl.isSettled());

        // Exceeds STEER_WAKE_DEG: wakes up and outputs non-zero approach power
        double pWake = ctrl.calculate(Math.toRadians(6.5), false, false);
        assertTrue(pWake > 0.0);
        assertFalse(ctrl.isSettled());
    }

    @Test
    public void steerControllerFlipHysteresisPreventsChatter() {
        TwoZoneSwerveDrive.SteerController ctrl = new TwoZoneSwerveDrive.SteerController();

        assertFalse(ctrl.shouldFlip(Math.toRadians(92.0))); // below 95 enter threshold
        assertTrue(ctrl.shouldFlip(Math.toRadians(97.0)));  // above 95 enter threshold

        // Latch flipped = true via calculate
        ctrl.calculate(Math.toRadians(-83.0), true, false);
        assertTrue(ctrl.shouldFlip(Math.toRadians(88.0)));  // stays flipped above 85 exit threshold
        assertFalse(ctrl.shouldFlip(Math.toRadians(83.0))); // un-flips below 85 exit threshold
    }

    @Test
    public void steerControllerReverseOutputNegatesCommand() {
        TwoZoneSwerveDrive.SteerController normal = new TwoZoneSwerveDrive.SteerController();
        TwoZoneSwerveDrive.SteerController reversed = new TwoZoneSwerveDrive.SteerController();

        double a = normal.calculate(Math.toRadians(35.0), false, false);
        double b = reversed.calculate(Math.toRadians(35.0), false, true);
        assertEquals(-a, b, 1e-6);
        assertEquals(-a, normal.calculate(Math.toRadians(35.0), false, SwerveDriveV2.SERVO_REVERSED)
                * (SwerveDriveV2.SERVO_REVERSED ? 1.0 : -1.0), 1e-6);
    }

    @Test
    public void pedroPodOffsetsProduceConsistentSpinTorqueAndZeroFight() {
        Vector2D[] offsets = {
                Constants.yellowPod.podOffset.get(), // Back-Right (-8.75, +8.25)
                Constants.redPod.podOffset.get(),    // Front-Left (+8.75, -8.25)
                Constants.bluePod.podOffset.get(),   // Front-Right (+8.75, +8.25)
                Constants.greenPod.podOffset.get()   // Back-Left (-8.75, -8.25)
        };

        // Reproduce revhub-3.0.1 Swerve.computePodPowers + CoaxialPod.adjustThetaForEncoder(encoderReversed=false):
        //   rot = Vector2D.polar(-turn, atan2(-off.x(), -off.y())).rotate(+PI/2)
        //   physicalPodAngle = Angle.normalize((2*PI - rot.theta()) + PI/2)   (0=fwd, +PI/2=right)
        double sumFwd = 0.0;
        double sumRight = 0.0;
        double firstSign = 0.0;

        for (Vector2D off : offsets) {
            Vector2D rot = Vector2D.polar(-1.0, Math.atan2(-off.x(), -off.y())).rotate(Math.PI / 2.0);
            double wheelPsi = Angle.normalize((2.0 * Math.PI - rot.theta()) + Math.PI / 2.0);
            double fFwd = rot.magnitude() * Math.cos(wheelPsi);
            double fRight = rot.magnitude() * Math.sin(wheelPsi);
            sumFwd += fFwd;
            sumRight += fRight;

            // Tangential torque in (+forward, +right) frame: r_fwd * f_right - r_right * f_fwd
            double torque = off.x() * fRight - off.y() * fFwd;
            assertTrue("Expected nonzero tangential torque for pod offset " + off, Math.abs(torque) > 5.0);
            if (firstSign == 0.0) {
                firstSign = Math.signum(torque);
            } else {
                assertEquals("All pods must apply same-sense spin torque", firstSign, Math.signum(torque), 1e-6);
            }
            // Radial dot product must be 0 -> zero wheel fight
            double radial = off.x() * fFwd + off.y() * fRight;
            assertEquals("Pod spin vector must be orthogonal to radius vector", 0.0, radial, 1e-6);
        }

        assertEquals(0.0, sumFwd, 1e-6);
        assertEquals(0.0, sumRight, 1e-6);
        assertEquals(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES, Constants.driveConfig.zeroPowerBehavior.get());
    }

    @Test
    public void savedPodZerosKeepSwerveAlignedAcrossAutoToTeleOpTransition() {
        double ticksPerPodDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * SwerveDriveV2.STEER_GEAR_RATIO) / 360.0;
        final int[] rawTicks = {1000};
        final double[] servoPower = {0.0};
        final double[] drivePower = {0.0};

        CRServo fakeServo = (CRServo) Proxy.newProxyInstance(
                CRServo.class.getClassLoader(), new Class<?>[]{CRServo.class},
                (p, m, a) -> {
                    if ("setPower".equals(m.getName())) { servoPower[0] = (Double) a[0]; return null; }
                    if ("getPower".equals(m.getName())) return servoPower[0];
                    return m.getReturnType().isPrimitive() ? 0.0 : null;
                });
        DcMotor fakeMotor = (DcMotor) Proxy.newProxyInstance(
                DcMotor.class.getClassLoader(), new Class<?>[]{DcMotor.class},
                (p, m, a) -> {
                    if ("setPower".equals(m.getName())) { drivePower[0] = (Double) a[0]; return null; }
                    if ("getPower".equals(m.getName())) return drivePower[0];
                    return m.getReturnType().isPrimitive() ? 0.0 : null;
                });

        // Auto captures 0 deg at rawTicks=1000 and saves it for TeleOp
        TwoZoneSwerveDrive.savePodZero("red", 1000);
        assertTrue(TwoZoneSwerveDrive.hasSavedPodZeros());

        // Auto finishes with pod still crooked at +65 deg (encoderReversed=true -> ticks decreased by 65*ticksPerPodDeg)
        rawTicks[0] = 1000 - (int) Math.round((360.0 + 65.0) * ticksPerPodDeg);

        TwoZoneSwerveDrive teleOpDrive = new TwoZoneSwerveDrive();
        TwoZoneSwerveDrive.Module red = new TwoZoneSwerveDrive.Module(
                "red", fakeServo, fakeMotor, () -> rawTicks[0], -8.25, 8.75, 0.0, true);
        red.resetEncoder(); // simulates swerveDrive.init() before PLAY
        teleOpDrive.attachModulesForTest(red);

        assertTrue(teleOpDrive.restoreSavedOrResetEncoders());
        assertEquals("Restoring Auto zero must retain true +65 deg crooked angle instead of zeroing crooked",
                65.0, red.getCurrentAngleDeg(), 0.25);

        // Commanding straight forward (0 rad) actively steers the pod back toward 0 deg
        red.update(0.0, 0.5);
        assertTrue("Pod at +65 deg must command non-zero steer back to 0 deg", Math.abs(servoPower[0]) > 0.2);

        // Clearing saved zeros (B button) restores fresh standalone zeroing at current hand-aligned wheel pose
        TwoZoneSwerveDrive.clearSavedPodZeros();
        assertFalse(TwoZoneSwerveDrive.hasSavedPodZeros());
        assertFalse(teleOpDrive.restoreSavedOrResetEncoders());
        assertEquals(0.0, red.getCurrentAngleDeg(), 1e-6);
    }

    @Test
    public void pedroStraightAlignOverridesIdleStopUnflips180AndSupportsGentleRoll() {
        double ticksPerPodDeg = (SwerveDriveV2.ENCODER_TICKS_PER_REV * SwerveDriveV2.STEER_GEAR_RATIO) / 360.0;
        final int[] rawTicks = {5000};
        final double[] servoPower = {0.0};
        final double[] drivePower = {0.0};
        final DcMotor.ZeroPowerBehavior[] zeroMode = {DcMotor.ZeroPowerBehavior.BRAKE};

        CRServo fakeServo = (CRServo) Proxy.newProxyInstance(
                CRServo.class.getClassLoader(), new Class<?>[]{CRServo.class},
                (p, m, a) -> {
                    if ("setPower".equals(m.getName())) { servoPower[0] = (Double) a[0]; return null; }
                    if ("getPower".equals(m.getName())) return servoPower[0];
                    return m.getReturnType().isPrimitive() ? 0.0 : null;
                });
        DcMotorEx fakeMotor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (p, m, a) -> {
                    if ("setPower".equals(m.getName())) { drivePower[0] = (Double) a[0]; return null; }
                    if ("getPower".equals(m.getName())) return drivePower[0];
                    if ("setZeroPowerBehavior".equals(m.getName())) { zeroMode[0] = (DcMotor.ZeroPowerBehavior) a[0]; return null; }
                    if ("getZeroPowerBehavior".equals(m.getName())) return zeroMode[0];
                    return m.getReturnType().isPrimitive() ? 0.0 : null;
                });

        ThroughBoreCoaxialPod pod = ThroughBoreCoaxialPod.createForTest(
                Constants.redPod, fakeServo, fakeMotor, () -> rawTicks[0]);
        pod.resetEncoder(); // rawTicks = 5000 is 0 deg straight forward

        // Simulate Pedro ending with pod flipped 180 deg backwards
        rawTicks[0] = 5000 - (int) Math.round(180.0 * ticksPerPodDeg);
        assertEquals(180.0, pod.getStraightErrorDeg(), 0.25);

        pod.prepareAlignStraight();
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, zeroMode[0]);
        pod.steerStraightForwardWithDrive(0.16);
        assertTrue("180-flipped pod must actively steer toward 0 deg", Math.abs(servoPower[0]) >= ThroughBoreCoaxialPod.MIN_STRAIGHT_ALIGN_SERVO_POWER);
        assertEquals("cos(180) clamped >=0 prevents driving backwards while 180-flipped", 0.0, drivePower[0], 1e-6);

        // Idle stop() call (ignoreAngleChanges=true, drivePower=0) must NOT cut servo torque or reset steer state
        double activeTurn = servoPower[0];
        pod.move(0.0, 0.0, true);
        assertEquals(activeTurn, servoPower[0], 1e-6);

        // Bring pod to 10 deg off 0 (within roll window): minimum servo floor applies + gentle forward creep rolls out scrub
        rawTicks[0] = 5000 - (int) Math.round(10.0 * ticksPerPodDeg);
        assertTrue(pod.isWithinStraightDeg(20.0));
        pod.steerStraightForwardWithDrive(0.16);
        assertTrue(Math.abs(servoPower[0]) >= ThroughBoreCoaxialPod.MIN_STRAIGHT_ALIGN_SERVO_POWER);
        assertTrue("Near-straight pod rolls gently forward to relieve tile scrub", drivePower[0] > 0.14);

        // Settle at 1 deg off 0 -> cuts servo to 0 and marks settled
        rawTicks[0] = 5000 - (int) Math.round(1.0 * ticksPerPodDeg);
        pod.steerStraightForwardWithDrive(0.0);
        assertEquals(0.0, servoPower[0], 1e-6);
        assertEquals(0.0, drivePower[0], 1e-6);
        assertTrue(pod.isSteerSettled());

        // Real drive command cleanly releases override back to Pedro
        pod.move(Math.PI / 2.0, 0.5, false);
        assertTrue(drivePower[0] > 0.4);
    }
}

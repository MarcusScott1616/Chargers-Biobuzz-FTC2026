package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.CoaxialPod;
import com.pedropathing.revhub.drivetrains.CoaxialPodConfig;
import com.pedropathing.revhub.drivetrains.Swerve;
import com.pedropathing.revhub.drivetrains.SwerveConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.SwerveCode.SwerveDriveV2;
import org.firstinspires.ftc.teamcode.SwerveCode.TwoZoneSwerveDrive;
import java.util.List;

public class Constants {

    // Odometry pod offsets. Pinpoint takes doubles, so these are doubles too.
    public static double xOffset = 114.3; //Odometry pods.
    // Distance from Center point in mm. To the Left would be positive for X offset
    public static double yOffset = 196.85; //Odometry pods.
    // Distance from Center point in mm. To the Front would be positive for Y offset.

    public static GoBildaPinpointDriver.EncoderDirection xPodDirection =
            GoBildaPinpointDriver.EncoderDirection.FORWARD;
    public static GoBildaPinpointDriver.EncoderDirection yPodDirection =
            GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // Note: ThroughBoreCoaxialPod now steers using TwoZoneSwerveDrive's Two-Zone Approach controller
    // (turnController PID below is kept only to satisfy CoaxialPodConfig).
    public static CoaxialPodConfig yellowPod = new CoaxialPodConfig(
            c -> {
                c.name.set("yellow");
                c.motorName.set("yellowMotor");
                c.servoName.set("yellowServo");
                c.servoEncoderName.set("yellowServoEncoder");
                c.turnController.set(Controller.pid(0.3, 0, 0.005)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(CRServo.Direction.FORWARD);

                c.angleOffsetRad.set(Math.toRadians(SwerveDriveV2.YELLOW_OFFSET_DEG));
                // Pedro Swerve.computePodPowers expects (+forward, +right)
                c.podOffset.set(Vector2D.cartesian(-8.75, 8.25)); // Back-Right (-fwd, +right)
            }
    );

    public static CoaxialPodConfig redPod = new CoaxialPodConfig(
            c -> {
                c.name.set("red");
                c.motorName.set("redMotor");
                c.servoName.set("redServo");
                c.servoEncoderName.set("redServoEncoder");
                c.turnController.set(Controller.pid(0.3, 0, 0.012)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(CRServo.Direction.FORWARD);

                c.angleOffsetRad.set(Math.toRadians(SwerveDriveV2.RED_OFFSET_DEG));
                // Pedro Swerve.computePodPowers expects (+forward, +right)
                c.podOffset.set(Vector2D.cartesian(8.75, -8.25)); // Front-Left (+fwd, -right)
            }
    );

    public static CoaxialPodConfig bluePod = new CoaxialPodConfig(
            c -> {
                c.name.set("blue");
                c.motorName.set("blueMotor");
                c.servoName.set("blueServo");
                c.servoEncoderName.set("blueServoEncoder");
                c.turnController.set(Controller.pid(0.3, 0, 0.005)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(CRServo.Direction.FORWARD);

                c.angleOffsetRad.set(Math.toRadians(SwerveDriveV2.BLUE_OFFSET_DEG));
                // Pedro Swerve.computePodPowers expects (+forward, +right)
                c.podOffset.set(Vector2D.cartesian(8.75, 8.25)); // Front-Right (+fwd, +right)
            }
    );

    public static CoaxialPodConfig greenPod = new CoaxialPodConfig(
            c -> {
                c.name.set("green");
                c.motorName.set("greenMotor");
                c.servoName.set("greenServo");
                c.servoEncoderName.set("greenServoEncoder");
                c.turnController.set(Controller.pid(0.3, 0, 0.0086)
                        .plus(Controller.proportionalFeedforward(0)));
                c.driveDirection.set(DcMotorSimple.Direction.FORWARD);
                c.servoDirection.set(CRServo.Direction.FORWARD);

                c.angleOffsetRad.set(Math.toRadians(SwerveDriveV2.GREEN_OFFSET_DEG));
                // Pedro Swerve.computePodPowers expects (+forward, +right)
                c.podOffset.set(Vector2D.cartesian(-8.75, -8.25)); // Back-Left (-fwd, -right)
            }
    );

    public static SwerveConfig driveConfig = new SwerveConfig(
            c -> {
                // IGNORE_ANGLE_CHANGES avoids revhub-3.0.1's X_LOCK bug where turn==0 collapses pod angles to 0 deg
                c.zeroPowerBehavior.set(SwerveConfig.ZeroPowerBehavior.IGNORE_ANGLE_CHANGES);
                c.manualBrakeMode.set(true);
                c.voltageCompensation.set(false);
            }
    );

    public static ThroughBoreCoaxialPod yellow, red, blue, green;

    public static Follower create(HardwareMap h) {
        // Enable Lynx bulk caching for optimal Pedro follower loop frequencies
        try {
            List<LynxModule> allHubs = h.getAll(LynxModule.class);
            for (LynxModule hub : allHubs) {
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            }
        } catch (Exception ignored) {}

        OctoQuad octoquad = SwerveDriveV2.initOctoQuad(h);

        yellow = new ThroughBoreCoaxialPod(h, yellowPod, octoquad, SwerveDriveV2.YELLOW_ENCODER_CHANNEL);
        red    = new ThroughBoreCoaxialPod(h, redPod,    octoquad, SwerveDriveV2.RED_ENCODER_CHANNEL);
        blue   = new ThroughBoreCoaxialPod(h, bluePod,   octoquad, SwerveDriveV2.BLUE_ENCODER_CHANNEL);
        green  = new ThroughBoreCoaxialPod(h, greenPod,  octoquad, SwerveDriveV2.GREEN_ENCODER_CHANNEL);

        return new Follower(new PinpointLocalizer(h, pinpointConfig), new Swerve(h, driveConfig,
                blue, yellow, green, red), new Foresight(foresightConfig));
    }

    private static ThroughBoreCoaxialPod[] allPods() {
        return new ThroughBoreCoaxialPod[]{yellow, red, blue, green};
    }

    /**
     * Re-zeros all four pod encoders, enables servo PWM, and saves the 0-deg tick counts for
     * TeleOp handoff so Auto pod turns never corrupt TeleOp steering alignment.
     */
    public static void resetPodEncoders() {
        TwoZoneSwerveDrive.clearSavedPodZeros();
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null) {
                pod.resetEncoder();
                pod.enablePwm();
                TwoZoneSwerveDrive.savePodZero(pod.name(), pod.getZeroOffsetTicks());
            }
        }
    }

    /** Resets pod flip hysteresis and enters FLOAT + straight-align override before aligning to 0 deg. */
    public static void prepareAlignPodsStraight() {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null) {
                pod.prepareAlignStraight();
            }
        }
    }

    /** Releases straight-align override so Pedro Follower regains full pod control. */
    public static void releasePodAlignOverride() {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null) {
                pod.releaseAlignOverride();
            }
        }
    }

    /** Gently steers all four Pedro pods back to 0-deg straight ahead with 0 drive power. */
    public static void alignPodsStraight() {
        rollPodsStraight(0.0);
    }

    /** Steers all four Pedro pods to 0 deg while rolling at {@code drivePower} to un-scrub tile friction. */
    public static void rollPodsStraight(double drivePower) {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null) {
                pod.steerStraightForwardWithDrive(drivePower);
            }
        }
    }

    /** Sets drive motors on all four Pedro pods to BRAKE once parked and straight-aligned. */
    public static void setPodsToBrake() {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null) {
                pod.setMotorToBreak();
                pod.setMotorPower(0.0);
            }
        }
    }

    /** True when all configured Pedro pods have settled straight forward. */
    public static boolean arePodsAlignedStraight() {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null && !pod.isSteerSettled()) {
                return false;
            }
        }
        return true;
    }

    /** True when all configured Pedro pods are within {@code maxDeg} of 0 deg straight forward. */
    public static boolean arePodsWithinDeg(double maxDeg) {
        for (ThroughBoreCoaxialPod pod : allPods()) {
            if (pod != null && !pod.isWithinStraightDeg(maxDeg)) {
                return false;
            }
        }
        return true;
    }
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                // Path completion constraints
                c.parametricTConstraint.set(0.025);
                c.velocityConstraint.set(0.1);
                c.translationalConstraint.set(0.1);
                c.headingConstraint.set(0.007);
                c.timeoutConstraint.set(100.0);

                // Required feedback & feedforward controllers
                c.headingFeedback.set(Controller.pid(1.0, 0.0, 0.08));
                c.forwardTranslational.set(Controller.pid(0.06, 0.0, 0.005));
                c.strafeTranslational.set(Controller.pid(0.06, 0.0, 0.005));
                c.brake.set(Controller.proportionalFeedforward(1.0 / 60.0));
                c.coast.set(Controller.proportionalFeedforward(1.0 / 60.0));

                // Speed & braking limits: cap Auto at 80% speed and give enough braking torque to avoid wall hits
                c.maxPathSpeed.set(0.80);
                c.maxVelocityConstraint.set(45.0);
                c.maxBrakingPower.set(0.65);

                // Required braking & kinematics model (positive values prevent divide-by-zero in Foresight)
                c.linearBrakeCoefficients.set(Matrix.diag(0.12, 0.12));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002, 0.002));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.08, 0.005));
                c.maxAchievableForwardVelocity.set(60.0);
                c.maxAchievableStrafeVelocity.set(60.0);
                c.naturalForwardDeceleration.set(22.0);
                c.naturalStrafeDeceleration.set(22.0);
            }

    );

    // Odometry computer (goBILDA Pinpoint). Everything the Pinpoint needs is set here,
    // inside the config lambda, instead of calling methods on the driver directly.
    public static PinpointConfig pinpointConfig = new PinpointConfig(
            c -> {
                c.name.set("pinpoint"); // must match the device name in the Robot Configuration
                c.xPodDirection.set(xPodDirection);
                c.yPodDirection.set(yPodDirection);
                c.xPodOffset.set(xOffset);
                c.yPodOffset.set(yOffset);
                c.offsetUnits.set(DistanceUnit.MM); // the offsets above are in mm
                c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            }
    );

}

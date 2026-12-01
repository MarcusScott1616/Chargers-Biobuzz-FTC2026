package org.firstinspires.ftc.teamcode.SwerveCode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/*
 * Two-Zone Xbox TeleOp - Xbox Elite Series 2 safe TeleOp using TwoZoneSwerveDrive.
 *
 * Designed to match TwoZoneSwerveTeleOp reliability while adding Xbox triggers & safe toggles:
 *   - No gamepad.rumble() calls (prevents FTC Driver Station / Bluetooth HID lockups on Elite Series 2).
 *   - Rear paddles (default A/B/X/Y on Elite Series 2) cannot accidentally trigger mode switches
 *     or X-brake while gripping the controller (mode/X-brake require holding RB + A / RB + X).
 *   - Re-zero encoders is on Start (while A/B/X/Y are released), never on RB near the boost trigger.
 *
 * GAMEPAD 1 (Xbox / Xbox Elite Series 2):
 *   Left Stick          Field-Centric Strafe (X/Y translation)
 *   Right Stick X       Rotate robot (yaw)
 *   Right Trigger (RT)  Speed boost  (base -> 100%)
 *   Left Trigger (LT)   Slow mode    (base -> 25% precision)
 *   D-Pad Up / Down     Set base match speed to 100% / 60% (starts at 80%)
 *   D-Pad Left / Right  Adjust base match speed by -5% / +5%
 *   LB or Back / Guide  Reset Field-Centric Yaw ("forward" = current heading)
 *   Start (no A/B/X/Y)  Re-zero Pod Steering Encoders
 *   RB + A              Toggle Field-Centric / Robot-Centric mode
 *   RB + X              Toggle 45 deg X-Brake defense lock
 */
@TeleOp(name = "Two-Zone Xbox TeleOp", group = "Two-Zone")
public class TwoZoneSwerveXboxTeleOp extends OpMode {

    private final TwoZoneSwerveDrive swerveDrive = new TwoZoneSwerveDrive();

    // ==================== Tunable Constants ====================

    /** Stick inputs within this deadzone are treated as zero (blocks Xbox stick drift). */
    private static final float STICK_DEADZONE = 0.15f;

    /** Boost drive power multiplier (Right Trigger held). */
    private static final double BOOST_SPEED = 1.00;

    /** Slow/precision drive power multiplier (Left Trigger held). */
    private static final double SLOW_SPEED = 0.25;

    /** Default rotation sensitivity multiplier. */
    private static final double DEFAULT_ROTATION_SCALE = 0.85;

    // ==================== State ====================

    private boolean fieldCentric = true;
    private boolean xBrakeActive = false;

    private boolean lastStart = false;
    private boolean lastA = false;
    private boolean lastX = false;

    // ==================== Helpers ====================

    private float deadzone(float val) {
        return Math.abs(val) > STICK_DEADZONE ? val : 0f;
    }

    private double getSpeedMultiplier() {
        double baseSpeed = swerveDrive.getSpeedScale();
        float rt = gamepad1.right_trigger;
        float lt = gamepad1.left_trigger;

        if (rt > 0.1) {
            double boostTarget = Math.max(baseSpeed, BOOST_SPEED);
            return baseSpeed + (boostTarget - baseSpeed) * rt;
        } else if (lt > 0.1) {
            double slowTarget = Math.min(baseSpeed, SLOW_SPEED);
            return baseSpeed + (slowTarget - baseSpeed) * lt;
        }
        return baseSpeed;
    }

    // ==================== OpMode Lifecycle ====================

    @Override
    public void init() {
        swerveDrive.init(hardwareMap);

        telemetry.addLine("=== Two-Zone Xbox TeleOp Ready ===");
        telemetry.addLine("Left Stick: Strafe | Right Stick X: Rotate");
        telemetry.addLine("D-Pad: Up=100% Down=60% Left=-5% Right=+5% (Starts 80%)");
        telemetry.addLine("RT: Boost (100%) | LT: Slow (25%)");
        telemetry.addLine("LB / Back: Reset Yaw | Start: Re-zero Encoders");
        telemetry.addLine("RB+A: FC/RC Toggle | RB+X: X-Brake");
        telemetry.addData("Encoder Source", swerveDrive.isUsingOctoQuad() ? "OctoQuad (I2C)" : "Motor Ports");
        telemetry.addData("IMU Source", swerveDrive.isUsingPinpoint() ? "Pinpoint IMU" : "REV Hub IMU");
        telemetry.update();
    }

    @Override
    public void init_loop() {
        float lx = gamepad1.left_stick_x;
        float ly = -gamepad1.left_stick_y;
        float rx = gamepad1.right_stick_x;
        boolean driftWarning = Math.abs(lx) > STICK_DEADZONE
                || Math.abs(ly) > STICK_DEADZONE
                || Math.abs(rx) > STICK_DEADZONE;

        telemetry.addLine("=== INIT (Straighten Pods Forward Before PLAY) ===");
        if (driftWarning) {
            telemetry.addLine("!! STICK DRIFT DETECTED — check controller/profile before PLAY !!");
        }
        telemetry.addData("Controller", "%s (ID:%d)", gamepad1.type(), gamepad1.getGamepadId());
        telemetry.addData("Sticks Raw", "LX:%+.2f LY:%+.2f RX:%+.2f (DZ:%.2f)",
                lx, ly, rx, STICK_DEADZONE);
        telemetry.addData("Triggers", "LT:%.2f RT:%.2f",
                gamepad1.left_trigger, gamepad1.right_trigger);
        telemetry.addData("Encoder Source", swerveDrive.isUsingOctoQuad() ? "OctoQuad (I2C)" : "Motor Ports");
        telemetry.addData("IMU Source", swerveDrive.isUsingPinpoint() ? "Pinpoint IMU" : "REV Hub IMU");
        telemetry.update();
    }

    @Override
    public void start() {
        swerveDrive.enablePwm();
        swerveDrive.resetEncoders();
        swerveDrive.resetYaw();
        swerveDrive.resetMatchSpeed(
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);
        fieldCentric = true;
        xBrakeActive = false;

        // Snapshot current button state so Start+A/B registration isn't treated as a fresh press
        lastStart     = gamepad1.start;
        lastA         = gamepad1.a;
        lastX         = gamepad1.x;
    }

    @Override
    public void loop() {
        boolean startPressed  = gamepad1.start && !lastStart;
        boolean aPressed      = gamepad1.a && !lastA;
        boolean xPressed      = gamepad1.x && !lastX;

        lastStart     = gamepad1.start;
        lastA         = gamepad1.a;
        lastX         = gamepad1.x;

        // ---- LB / Back / Guide: Reset Field-Centric Yaw ----
        if (gamepad1.left_bumper || gamepad1.back || gamepad1.guide) {
            swerveDrive.resetYaw();
        }

        // ---- Start alone: Re-zero Pod Encoders (ignore Start+A / Start+B controller pairing) ----
        if (startPressed && !gamepad1.a && !gamepad1.b && !gamepad1.x && !gamepad1.y) {
            swerveDrive.resetEncoders();
        }

        // ---- Guarded toggles (hold RB so Elite Series 2 rear paddles A/B/X/Y can't misfire) ----
        if (gamepad1.right_bumper && aPressed) {
            fieldCentric = !fieldCentric;
        }
        if (gamepad1.right_bumper && xPressed) {
            xBrakeActive = !xBrakeActive;
        }

        // ---- D-Pad Speed Control: Up=100%, Down=60%, Left=-5%, Right=+5% ----
        swerveDrive.updateSpeedFromDpad(
                gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right);

        // ---- Driving / X-Brake ----
        float rawStrafeX = deadzone(gamepad1.left_stick_x);
        float rawStrafeY = deadzone(-gamepad1.left_stick_y); // FTC: forward stick is negative
        float rawRotate  = deadzone(gamepad1.right_stick_x);

        if (rawStrafeX != 0 || rawStrafeY != 0 || rawRotate != 0) {
            xBrakeActive = false;
        }

        if (xBrakeActive) {
            TwoZoneSwerveDrive.Module[] modules = swerveDrive.getModules();
            if (modules != null && modules.length >= 4) {
                modules[0].update(Math.toRadians(45), 0);   // Red   (front-left)
                modules[1].update(Math.toRadians(-45), 0);  // Blue  (front-right)
                modules[2].update(Math.toRadians(-45), 0);  // Green (rear-left)
                modules[3].update(Math.toRadians(45), 0);   // Yellow (rear-right)
            }
        } else {
            double speed = getSpeedMultiplier();
            float rotateScaled = (float) (rawRotate * DEFAULT_ROTATION_SCALE);

            if (fieldCentric) {
                swerveDrive.move(rawStrafeX, rawStrafeY, rotateScaled, speed);
            } else {
                swerveDrive.moveRobotCentric(rawStrafeX, rawStrafeY, rotateScaled, speed);
            }
        }

        // ==================== TELEMETRY ====================

        double currentSpeed = getSpeedMultiplier();
        String speedLabel = gamepad1.right_trigger > 0.1 ? "BOOST"
                : (gamepad1.left_trigger > 0.1 ? "SLOW" : "Match");

        telemetry.addLine("=== Two-Zone Xbox TeleOp ===");
        telemetry.addData("Mode",
                xBrakeActive ? "X-BRAKE (Locked - RB+X)"
                        : (fieldCentric ? "Field-Centric (RB+A)" : "Robot-Centric (RB+A)"));
        telemetry.addData("Speed", "%.0f%% (%s | Base: %d%% | D-Pad ↑100 ↓60 ←-5 →+5)",
                currentSpeed * 100, speedLabel, swerveDrive.getSpeedPercent());
        telemetry.addData("Sticks Raw", "LX:%+.2f LY:%+.2f RX:%+.2f (DZ:%.2f)",
                gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x, STICK_DEADZONE);
        telemetry.addData("Trigs/Type", "LT:%.2f RT:%.2f | %s",
                gamepad1.left_trigger, gamepad1.right_trigger, gamepad1.type());
        telemetry.addData("Heading", "%.1f° (%s)",
                Math.toDegrees(swerveDrive.getHeadingRad()),
                swerveDrive.isUsingPinpoint() ? "Pinpoint" : "REV Hub");
        telemetry.addData("Two-Zone", "Fast:%.2f | Zone:%.0f° Creep:%.2f",
                TwoZoneSwerveDrive.FAST_TURN_POWER, TwoZoneSwerveDrive.SLOW_ZONE_DEG,
                TwoZoneSwerveDrive.CREEP_POWER);
        telemetry.addData("Encoders", swerveDrive.isUsingOctoQuad() ? "OctoQuad (I2C)" : "Motor Ports");

        if (swerveDrive.getModules() != null) {
            for (TwoZoneSwerveDrive.Module m : swerveDrive.getModules()) {
                telemetry.addData(m.name.toUpperCase(),
                        "[%-8s] Cur:%+5.1f° Tgt:%+5.1f° Err:%+5.1f° | Srv:%+.2f Mtr:%+.2f",
                        m.getActiveZone(), m.getCurrentAngleDeg(), m.getTargetAngleDeg(),
                        m.getErrorDeg(), m.getServoPower(), m.getMotorPower());
            }
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        swerveDrive.stop();
    }
}

package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import java.util.Locale;

/*
 * Hood Servo Setup - standalone utility for (goBILDA 300-deg angular servos).
 *
 * Does NOT require cameras, Pinpoint, flywheels, or swerve drive, and will NOT move
 * a servo on INIT (so it won't slam a mechanism if gears are already meshed off-center).
 *
 * ASSEMBLY & CALIBRATION STEPS:
 *   1. Configure "nectarHood" and "pollenHood" as Servo (NOT CRServo) on the Driver Hub.
 *   2. Run this OpMode, press PLAY, select hood with X, then press Y to command 0.50 (center).
 *   3. With servo holding 0.50, hold the hood at its halfway angle and mesh/bolt the gear.
 *   4. Slowly jog D-Pad Up/Down (+/-0.01) or Left/Right (+/-0.05) to check direction and find
 *      your safe physical limits (hoodServoMinPos / hoodServoMaxPos in Turret.java).
 *   5. Optionally plug min/max into Turret.java (hoodServoReversed, hoodGearRatio,
 *      hoodMinDeg, hoodMaxDeg).
 *
 * CONTROLS (GAMEPAD 1):
 *   X                   Switch selected hood (nectarHood <-> pollenHood)
 *   Y                   Command 0.50 (exact center for halfway assembly)
 *   B                   Relax selected servo (disable PWM to check binding or swap horn)
 *   D-Pad Up / Down     Nudge servo position +0.01 / -0.01 (~3 deg at servo shaft)
 *   D-Pad Right / Left  Nudge servo position +0.05 / -0.05 (~15 deg at servo shaft)
 */
@Disabled
@TeleOp(name = "Hood Servo Setup", group = "Turret")
public class HoodServoSetupTeleOp extends OpMode {

    private static final double PWM_MIN_US = 500.0;
    private static final double PWM_MAX_US = 2500.0;
    private static final double TOTAL_SERVO_DEG = 300.0;
    private static final double FINE_STEP = 0.01;
    private static final double COARSE_STEP = 0.05;

    private Servo nectarHood;
    private Servo pollenHood;
    private boolean nectarIsCrServo = false;
    private boolean pollenIsCrServo = false;

    private double nectarPos = 0.50;
    private double pollenPos = 0.50;
    private boolean nectarCommanded = false;
    private boolean pollenCommanded = false;
    private boolean selectingNectar = true;

    private boolean lastX, lastY, lastB, lastUp, lastDown, lastLeft, lastRight;

    @Override
    public void init() {
        nectarHood = hardwareMap.tryGet(Servo.class, "nectarHood");
        pollenHood = hardwareMap.tryGet(Servo.class, "pollenHood");
        nectarIsCrServo = (nectarHood == null && hardwareMap.tryGet(CRServo.class, "nectarHood") != null);
        pollenIsCrServo = (pollenHood == null && hardwareMap.tryGet(CRServo.class, "pollenHood") != null);
        if (nectarHood == null && !nectarIsCrServo && (pollenHood != null || pollenIsCrServo)) {
            selectingNectar = false;
        }

        Turret.configureServoPwmRange(nectarHood, PWM_MIN_US, PWM_MAX_US);
        Turret.configureServoPwmRange(pollenHood, PWM_MIN_US, PWM_MAX_US);

        // Intentionally do NOT call setPosition() on init so gears can't bind unexpectedly.
        telemetry.addLine("Hood Servo Setup ready (servos unpowered until Y or D-Pad).");
        telemetry.addLine("Press PLAY -> Y to move servo to 0.50 center.");
        telemetry.update();
    }

    @Override
    public void loop() {
        boolean xPressed = gamepad1.x && !lastX;
        boolean yPressed = gamepad1.y && !lastY;
        boolean bPressed = gamepad1.b && !lastB;
        boolean upPressed = gamepad1.dpad_up && !lastUp;
        boolean downPressed = gamepad1.dpad_down && !lastDown;
        boolean leftPressed = gamepad1.dpad_left && !lastLeft;
        boolean rightPressed = gamepad1.dpad_right && !lastRight;

        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        if (xPressed) {
            selectingNectar = !selectingNectar;
        }

        if (bPressed) {
            if (selectingNectar) {
                disablePwm(nectarHood);
                nectarCommanded = false;
            } else {
                disablePwm(pollenHood);
                pollenCommanded = false;
            }
        }

        double delta = 0.0;
        if (upPressed) delta += FINE_STEP;
        if (downPressed) delta -= FINE_STEP;
        if (rightPressed) delta += COARSE_STEP;
        if (leftPressed) delta -= COARSE_STEP;

        if (yPressed || delta != 0.0) {
            if (selectingNectar) {
                nectarPos = yPressed ? 0.50 : Range.clip(nectarPos + delta, 0.0, 1.0);
                nectarCommanded = true;
                commandServo(nectarHood, nectarPos);
            } else {
                pollenPos = yPressed ? 0.50 : Range.clip(pollenPos + delta, 0.0, 1.0);
                pollenCommanded = true;
                commandServo(pollenHood, pollenPos);
            }
        }

        telemetry.addData("Selected (X)", selectingNectar ? "nectarHood" : "pollenHood");
        telemetry.addData("Controls", "Y=Center(0.50) | B=Relax | U/D=±0.01 | R/L=±0.05");
        telemetry.addData("nectarHood", formatStatus(nectarHood, nectarIsCrServo, nectarCommanded, nectarPos));
        telemetry.addData("pollenHood", formatStatus(pollenHood, pollenIsCrServo, pollenCommanded, pollenPos));
        telemetry.update();
    }

    private static void commandServo(Servo servo, double pos) {
        if (servo == null) return;
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmEnable();
        }
        servo.setPosition(pos);
    }

    private static void disablePwm(Servo servo) {
        if (servo instanceof PwmControl) {
            ((PwmControl) servo).setPwmDisable();
        }
    }

    private String formatStatus(Servo servo, boolean isCrServo, boolean commanded, double pos) {
        if (isCrServo) {
            return "ERROR: configured as CRServo! Switch Robot Config to Servo.";
        }
        if (servo == null) {
            return "NOT FOUND in Robot Config";
        }
        if (!commanded) {
            return "Ready (unpowered - press Y to go to 0.50)";
        }
        double degFromCenter = (pos - 0.50) * TOTAL_SERVO_DEG;
        return String.format(Locale.US, "pos=%.2f (%.0f deg from center)", pos, degFromCenter);
    }
}

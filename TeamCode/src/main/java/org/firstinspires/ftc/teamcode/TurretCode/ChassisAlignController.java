package org.firstinspires.ftc.teamcode.TurretCode;

import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;

/**
 * Closed-loop chassis rotation controller for a fixed-angle shooter (e.g. stationary Nectar
 * bolted facing +90 deg right). Combines PD control on turret aim error, gyro rate damping,
 * line-of-sight velocity feedforward for move-and-shoot strafing, and settle hysteresis.
 *
 * Sign convention matches {@code TwoZoneSwerveDrive.move(strafeX, strafeY, rotate)}:
 *   +aimErrorDeg = target is CW (right) of barrel -> +rotate (CW turn)
 *   Pinpoint omegaDegPerSec is CCW-positive -> +kD * omega brakes overshoots.
 */
public class ChassisAlignController {

    public double kP = 0.018;
    public double kD = 0.0011;
    public double maxRotatePower = 0.78;
    public double settleDeg = 1.8;
    public double wakeDeg = 2.8;
    public double settleMaxOmegaDegPerSec = 35.0;
    public double minEffectiveWheelPower = 0.085;
    public double nominalMaxTurnDegPerSec = 220.0;
    public double maxLosFeedforward = 0.30;

    private boolean settled = false;
    private double lastCommand = 0.0;

    /** Clears settled state (e.g. when switching targets or turning align off). */
    public void reset() {
        settled = false;
        lastCommand = 0.0;
    }

    public boolean isSettled() {
        return settled;
    }

    public double getLastCommand() {
        return lastCommand;
    }

    /**
     * Computes a rotate input in [-maxRotatePower, +maxRotatePower] for {@code TwoZoneSwerveDrive.move}.
     *
     * @param errorDeg    signed aim error from shooter barrel to target (+ = CW / right)
     * @param hasTarget   true when localization or vision provides a valid target error
     * @param translating true when the driver is also commanding robot translation (move-and-shoot)
     * @param odometry    Pinpoint odometry for gyro damping & move-and-shoot LOS feedforward (nullable)
     * @param driveScale  active drivetrain speed scale in (0, 1]
     */
    public float calculate(double errorDeg, boolean hasTarget, boolean translating,
                           PinpointOdometry odometry, double driveScale) {
        if (!hasTarget || !Double.isFinite(errorDeg)) {
            reset();
            return 0f;
        }

        double absErr = Math.abs(errorDeg);
        boolean odoHealthy = odometry != null && odometry.isPoseValid();
        double omegaDegPerSec = odoHealthy ? odometry.getBestOmegaDegPerSec() : 0.0;
        double losFf = computeLosFeedforward(odoHealthy ? odometry : null, driveScale);

        if (translating || Math.abs(losFf) >= 0.04) {
            settled = false;
        } else if (settled) {
            if (absErr <= wakeDeg && Math.abs(omegaDegPerSec) < 25.0) {
                lastCommand = 0.0;
                return 0f;
            }
            settled = false;
        } else if (absErr <= settleDeg && Math.abs(omegaDegPerSec) < settleMaxOmegaDegPerSec) {
            settled = true;
            lastCommand = 0.0;
            return 0f;
        }

        double pTerm = kP * errorDeg;
        double dTerm = kD * omegaDegPerSec;
        double cmd = pTerm + dTerm + losFf;

        if (!translating && absErr > settleDeg
                && Math.signum(cmd) == Math.signum(errorDeg)
                && Math.abs(cmd) > 0.005) {
            double safeScale = Math.max(0.35, driveScale);
            double stictionFloor = Range.clip(minEffectiveWheelPower / safeScale, 0.09, 0.22);
            if (Math.abs(cmd) < stictionFloor) {
                cmd = Math.copySign(stictionFloor, cmd);
            }
        }

        lastCommand = Range.clip(cmd, -maxRotatePower, maxRotatePower);
        return (float) lastCommand;
    }

    private double computeLosFeedforward(PinpointOdometry odometry, double driveScale) {
        if (odometry == null) {
            return 0.0;
        }
        double rx = odometry.getTargetX() - odometry.getX();
        double ry = odometry.getTargetY() - odometry.getY();
        double distSq = rx * rx + ry * ry;
        if (!Double.isFinite(distSq) || distSq < 400.0) {
            return 0.0;
        }
        double vx = odometry.getBestVelXInPerSec();
        double vy = odometry.getBestVelYInPerSec();
        if (!Double.isFinite(vx) || !Double.isFinite(vy) || Math.hypot(vx, vy) < 2.0) {
            return 0.0;
        }
        // d/dt atan2(ry, rx) in CCW rad/s is (ry * vx - rx * vy) / distSq; CW turn rate negates it.
        double cwDegPerSec = -Math.toDegrees((ry * vx - rx * vy) / distSq);
        double effectiveMaxTurn = nominalMaxTurnDegPerSec * Math.max(0.40, driveScale);
        return Range.clip(cwDegPerSec / effectiveMaxTurn, -maxLosFeedforward, maxLosFeedforward);
    }
}

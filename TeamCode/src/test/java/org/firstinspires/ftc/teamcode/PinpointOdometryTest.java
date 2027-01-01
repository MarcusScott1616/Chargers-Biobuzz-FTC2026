package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.localization.FieldConstants;
import org.firstinspires.ftc.teamcode.localization.PinpointOdometry;
import org.junit.Test;

import static org.junit.Assert.*;

public class PinpointOdometryTest {

    @Test
    public void fieldConstantsMirroringAndAllianceForwardAreConsistent() {
        assertEquals(144.0, FieldConstants.FIELD_SIZE_IN, 1e-6);
        assertEquals(108.0, FieldConstants.mirrorX(36.0), 1e-6);
        assertEquals(180.0, FieldConstants.mirrorHeadingDeg(0.0), 1e-6);
        assertEquals(90.0, FieldConstants.mirrorHeadingDeg(90.0), 1e-6);

        assertEquals(0.0, FieldConstants.getAllianceStationForwardHeadingDeg("red"), 1e-6);
        assertEquals(180.0, FieldConstants.getAllianceStationForwardHeadingDeg("blue"), 1e-6);

        assertEquals("blue 1", FieldConstants.getHiveClusterName("blue", 1));
        assertEquals("red 2", FieldConstants.getHiveClusterName("red", 2));
        assertTrue(FieldConstants.getHiveX("blue", 1) > FieldConstants.getHiveX("red", 1));
    }

    @Test
    public void mountedTurretOffsetsShiftDistanceAndAngleByParallax() {
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(72.0, 120.0); // straight north in field +Y
        odom.updateExternalPose(72.0, 60.0, 90.0); // robot facing +Y (90 deg)

        assertTrue(odom.isPoseValid());
        // Front Nectar (+6 fwd) is closer (54 in) than back Pollen (-6 fwd, 66 in)
        assertEquals(54.0, odom.getDistanceToTargetFrom(6.0, 0.0), 1e-4);
        assertEquals(66.0, odom.getDistanceToTargetFrom(-6.0, 0.0), 1e-4);
        assertEquals(0.0, odom.getTurretAngleToTargetFrom(6.0, 0.0), 1e-4);
        assertEquals(0.0, odom.getTurretAngleToTargetFrom(-6.0, 0.0), 1e-4);

        // With lateral target east (x = 96, y = 84) while facing north (90 deg):
        // Front turret (+6 fwd => y = 66) and rear turret (-6 fwd => y = 54) have different angles
        odom.setTarget(96.0, 84.0);
        double frontAngle = odom.getTurretAngleToTargetFrom(6.0, 0.0);
        double backAngle = odom.getTurretAngleToTargetFrom(-6.0, 0.0);
        assertTrue("Front turret is farther north, so east target is more clockwise (right): "
                + frontAngle + " vs " + backAngle, frontAngle > backAngle);
    }

    @Test
    public void turretFieldVelocityIncludesRotationalOmegaAndShiftsLead() throws InterruptedException {
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.setTarget(72.0, 132.0);
        odom.updateExternalPose(72.0, 60.0, 90.0);
        Thread.sleep(20);
        // Move right (+X) at ~30 in/s and spin CCW (+deg) at the same time
        odom.updateExternalPose(72.6, 60.0, 92.0);

        double[] centerVel = odom.getTurretFieldVelocity(0.0, 0.0);
        double[] frontVel = odom.getTurretFieldVelocity(6.0, 0.0);
        double[] backVel = odom.getTurretFieldVelocity(-6.0, 0.0);

        // Positive omega (CCW) while facing +Y (sin = 1, cos = 0) pushes front turret -X and rear turret +X
        assertTrue(centerVel[0] > 5.0);
        assertTrue(frontVel[0] < centerVel[0]);
        assertTrue(backVel[0] > centerVel[0]);

        // Lead angle while driving +X (+right) aims left of the static target (smaller CW turret angle)
        double staticAngle = odom.getTurretAngleToTargetFrom(-6.0, 0.0);
        double leadAngle = odom.getLeadTurretAngleToTargetFrom(0.25, -6.0, 0.0);
        assertTrue("Expected lead angle to compensate against +X motion", leadAngle < staticAngle);
    }

    @Test
    public void topScoringCornerCenterUsesFieldSizeSymmetry() {
        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        double[] red = odom.computeTopScoringCornerCenter("red", 0.0);
        // Mirror heading too (0 deg Red vs 180 deg Blue) since front extent (9.5") != rear extent (9.0")
        double[] blueMirrored = odom.computeTopScoringCornerCenter("blue", Math.PI);
        assertEquals(FieldConstants.FIELD_SIZE_IN, red[0] + blueMirrored[0], 1e-4);
        assertEquals(red[1], blueMirrored[1], 1e-4);
        assertTrue(red[0] > 0.0 && red[0] < 36.0);
        assertTrue(red[1] > 108.0 && red[1] < 144.0);
    }

    @Test
    public void autoHiveSelectionUsesMidpointYWithHysteresis() {
        assertEquals(66.0, FieldConstants.getHiveMidpointY("blue"), 1e-6);
        assertEquals(66.0, FieldConstants.getHiveMidpointY("red"), 1e-6);

        // Uninitialized state (0) splits cleanly right at 66"
        assertEquals(1, FieldConstants.chooseHiveForY("blue", 40.0, 0, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));
        assertEquals(2, FieldConstants.chooseHiveForY("blue", 80.0, 0, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));

        // From Hive 1, stay on Hive 1 inside the [63..69] hysteresis band, switch at > 69
        assertEquals(1, FieldConstants.chooseHiveForY("red", 68.5, 1, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));
        assertEquals(2, FieldConstants.chooseHiveForY("red", 69.5, 1, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));

        // From Hive 2, stay on Hive 2 inside [63..69], switch back to Hive 1 at < 63
        assertEquals(2, FieldConstants.chooseHiveForY("red", 63.5, 2, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));
        assertEquals(1, FieldConstants.chooseHiveForY("red", 62.5, 2, FieldConstants.HIVE_AUTO_SWITCH_HYSTERESIS_IN));

        PinpointOdometry odom = PinpointOdometry.forExternalPose();
        odom.updateExternalPose(96.5, 95.0, 90.0);
        int chosenUpfield = odom.updateTargetByY("blue", 1);
        assertEquals(2, chosenUpfield);
        assertEquals(FieldConstants.BLUE_HIVE_2_Y, odom.getTargetY(), 1e-6);

        odom.updateExternalPose(96.5, 50.0, 90.0);
        int chosenDownfield = odom.updateTargetByY("blue", chosenUpfield);
        assertEquals(1, chosenDownfield);
        assertEquals(FieldConstants.BLUE_HIVE_1_Y, odom.getTargetY(), 1e-6);
    }
}

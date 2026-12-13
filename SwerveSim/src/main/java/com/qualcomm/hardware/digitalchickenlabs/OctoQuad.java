package com.qualcomm.hardware.digitalchickenlabs;

/*
 * FAKE OctoQuad for SwerveSim. Allows SwerveDriveV2, TwoZoneSwerveDrive, and Constants
 * to use OctoQuad directly in simulation without hardware fallback checks.
 */
public class OctoQuad {
    public enum EncoderDirection { FORWARD, REVERSE }
    public enum CachingMode { NONE, AUTO, MANUAL }

    private final int[] positions = new int[8];

    public void setCachingMode(CachingMode mode) { }

    public int readSinglePosition(int channel) {
        return (channel >= 0 && channel < positions.length) ? positions[channel] : 0;
    }

    public int readSinglePosition_Caching(int channel) {
        return readSinglePosition(channel);
    }

    public void resetSinglePosition(int channel) {
        if (channel >= 0 && channel < positions.length) {
            positions[channel] = 0;
        }
    }

    public void resetAllPositions() {
        for (int i = 0; i < positions.length; i++) {
            positions[i] = 0;
        }
    }

    /** Updates simulated ticks for a channel (used by Physics.java). */
    public void setSimulatedPosition(int channel, int ticks) {
        if (channel >= 0 && channel < positions.length) {
            positions[channel] = ticks;
        }
    }
}

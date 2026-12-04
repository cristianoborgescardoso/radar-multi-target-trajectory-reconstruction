package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.TrackerConfig;
import org.hipparchus.linear.RealMatrix;
import org.junit.jupiter.api.Test;

import java.time.Instant;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

class ConstantVelocityProcessTest {
    private static final double TOLERANCE = 1e-12;

    @Test
    void buildsConstantVelocityTransitionForEachAxis() {
        ConstantVelocityProcess process = new ConstantVelocityProcess(config(), Instant.EPOCH);

        RealMatrix transition = process.transitionFor(2.0);

        assertEquals(1.0, transition.getEntry(0, 0), TOLERANCE);
        assertEquals(2.0, transition.getEntry(0, 3), TOLERANCE);
        assertEquals(2.0, transition.getEntry(1, 4), TOLERANCE);
        assertEquals(2.0, transition.getEntry(2, 5), TOLERANCE);
        assertEquals(0.0, transition.getEntry(0, 4), TOLERANCE);
    }

    @Test
    void usesFilterPyContinuousWhiteNoiseCovariance() {
        // Defaults give spectral density q = sigma_accel_xy^2 = 12^2 = 144, so for
        // dt = 2: q*dt^3/3 = 384, q*dt^2/2 = 288, q*dt = 288 (continuous white noise).
        ConstantVelocityProcess process = new ConstantVelocityProcess(config(), Instant.EPOCH);

        RealMatrix processNoise = process.processNoiseFor(2.0);

        assertEquals(384.0, processNoise.getEntry(0, 0), TOLERANCE);
        assertEquals(288.0, processNoise.getEntry(0, 3), TOLERANCE);
        assertEquals(288.0, processNoise.getEntry(3, 0), TOLERANCE);
        assertEquals(288.0, processNoise.getEntry(3, 3), TOLERANCE);
        assertEquals(0.0, processNoise.getEntry(0, 4), TOLERANCE);
        assertNotEquals(288.0, processNoise.getEntry(0, 0), TOLERANCE);
    }

    @Test
    void convertsNanosecondInstantsToPreciseElapsedSeconds() {
        ConstantVelocityProcess process = new ConstantVelocityProcess(config(), Instant.EPOCH);

        double elapsed = process.secondsSinceStart(Instant.ofEpochSecond(1L, 250_000_000L));

        assertEquals(1.25, elapsed, TOLERANCE);
    }

    private static TrackerConfig config() {
        return TrackerConfig.defaults();
    }
}

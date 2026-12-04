package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.geography.LocalEnuProjector;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertThrows;

class KinematicsEstimatorTest {
    @Test
    void computesTimeWeightedSpeedAndCompassHeading() {
        List<Plot> plots = List.of(plot(1, 0), plot(2, 1), plot(3, 4));
        // 6-component states [east, v_east, north, v_north, up, v_up].
        double[][] states = {
                {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
                {10.0, 10.0, 0.0, 0.0, 0.0, 0.0},
                {10.0, 0.0, 20.0, 20.0, 0.0, 0.0}
        };

        KinematicsEstimator.Estimate estimate = KinematicsEstimator.estimate(plots, states);

        assertNull(estimate.speeds.get(0));
        assertEquals(10.0, estimate.speeds.get(1), 1e-12);
        assertEquals(90.0, estimate.headings.get(1), 1e-12);
        assertEquals(20.0, estimate.speeds.get(2), 1e-12);
        assertEquals(0.0, estimate.headings.get(2), 1e-12);
        assertEquals(17.5, estimate.averageSpeed, 1e-12);
        assertEquals(Math.toDegrees(Math.atan2(1.0, 3.0)), estimate.averageHeading, 1e-12);
    }

    @Test
    void leavesHeadingUndefinedWhenTheTrackDoesNotMove() {
        KinematicsEstimator.Estimate estimate = KinematicsEstimator.estimate(
                List.of(plot(1, 0), plot(2, 1)),
                new double[][] {{0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
                               {0.0, 0.0, 0.0, 0.0, 0.0, 0.0}});

        assertEquals(0.0, estimate.averageSpeed, 1e-12);
        assertNull(estimate.averageHeading);
        assertEquals(0.0, estimate.speeds.get(1), 1e-12);
        assertNull(estimate.headings.get(1));
    }

    @Test
    void rejectsMismatchedPlotAndStateCounts() {
        assertThrows(IllegalArgumentException.class, () -> KinematicsEstimator.estimate(
                List.of(plot(1, 0)),
                new double[0][6]));
    }

    @Test
    void appliesThePythonPointConfidenceContract() {
        // p_idx=0 -> neutral 0.500 regardless of the (undefined) innovation.
        assertEquals(0.5, KinematicsEstimator.pointConfidence(0, 12.5), 1e-12);
        // otherwise round(exp(-0.08 * mahal^2), 3)
        assertEquals(0.923, KinematicsEstimator.pointConfidence(1, 1.0), 1e-12);
        assertEquals(0.993, KinematicsEstimator.pointConfidence(1, 0.3), 1e-12);
        assertEquals(0.487, KinematicsEstimator.pointConfidence(1, 3.0), 1e-12);
        assertEquals(0.0, KinematicsEstimator.pointConfidence(1, 100.0), 1e-12);
    }

    @Test
    void appliesThePythonTrackConfidenceContract() {
        // n=5, dur=4s, period=1s -> expected_scans=4, density=min(1,5/5)=1.0;
        // spatial mean of [0.5,0.9,0.9,0.9,0.9][1:] = 0.9 -> 0.5*1 + 0.5*0.9 = 0.95
        assertEquals(0.95,
                KinematicsEstimator.trackConfidence(5, 4.0, 1.0,
                        List.of(0.5, 0.9, 0.9, 0.9, 0.9)),
                1e-12);
        // Single point: duration clamped to 1s -> expected_scans=1,
        // density=min(1,1/2)=0.5, spatial=0.5 -> 0.5*0.5 + 0.5*0.5 = 0.5
        assertEquals(0.5,
                KinematicsEstimator.trackConfidence(1, 0.0, 1.0, List.of(0.5)),
                1e-12);
    }

    @Test
    void formatsATrackWithThePythonOutputContract() {
        TrackerConfig config = new TrackerConfig();
        RadarTrack3D track = new RadarTrack3D(1, plot(1, 0), config);
        track.update(plot(2, 1), 2.0);

        ReconstructedTrack out = KinematicsEstimator.format(
                "T1", track, new LocalEnuProjector(), config);

        assertEquals("T1", out.getTrackId());
        assertEquals(List.of(1L, 2L), out.getPlotIds());
        assertEquals(50.0, out.getCertainty(), 1e-12);
        // point 0: neutral 0.5; point 1: round(exp(-0.08*4), 3) = 0.726
        assertEquals(0.5, out.getPoints().get(0).getConfidence(), 1e-12);
        assertEquals(0.726, out.getPoints().get(1).getConfidence(), 1e-12);
        // certainty_history per point, no extra rounding
        assertEquals(30.0, out.getPoints().get(0).getCertainty(), 1e-12);
        assertEquals(50.0, out.getPoints().get(1).getCertainty(), 1e-12);
        // track: 0.5 * min(1, 2/(1+1)) + 0.5 * 0.726 = 0.863
        assertEquals(0.863, out.getConfidence(), 1e-12);
        // stationary track: zero speed, undefined heading
        assertEquals(0.0, out.getAverageSpeedMps(), 1e-12);
        assertNull(out.getAverageHeadingDeg());
    }

    private static Plot plot(long id, long elapsedSeconds) {
        Instant time = Instant.ofEpochSecond(elapsedSeconds);
        return new Plot(id, time.toString(), time, 0.0, 0.0, 0.0);
    }
}

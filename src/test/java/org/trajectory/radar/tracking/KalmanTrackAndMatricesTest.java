package org.trajectory.radar.tracking;

import org.hipparchus.linear.RealMatrix;
import org.hipparchus.linear.RealVector;
import org.junit.jupiter.api.Test;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;

import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

class KalmanTrackAndMatricesTest {

    @Test
    void hipparchusMatricesBuildsIdentityDiagonalMatrixAndVector() {
        RealMatrix eye = HipparchusMatrices.identity(3);
        assertEquals(3, eye.getRowDimension());
        assertEquals(3, eye.getColumnDimension());
        assertEquals(1.0, eye.getEntry(0, 0), 0.0);
        assertEquals(0.0, eye.getEntry(0, 1), 0.0);
        assertEquals(1.0, eye.getEntry(2, 2), 0.0);

        RealMatrix diag = HipparchusMatrices.diagonal(2.0, 4.0, 6.0);
        assertEquals(2.0, diag.getEntry(0, 0), 0.0);
        assertEquals(4.0, diag.getEntry(1, 1), 0.0);
        assertEquals(6.0, diag.getEntry(2, 2), 0.0);
        assertEquals(0.0, diag.getEntry(1, 0), 0.0);

        RealMatrix custom = HipparchusMatrices.matrix(new double[][] {{1.0, 2.0}, {3.0, 4.0}});
        assertEquals(2.0, custom.getEntry(0, 1), 0.0);
        assertEquals(3.0, custom.getEntry(1, 0), 0.0);

        RealVector vec = HipparchusMatrices.vector(7.0, -8.0, 9.0);
        assertEquals(3, vec.getDimension());
        assertEquals(7.0, vec.getEntry(0), 0.0);
        assertEquals(-8.0, vec.getEntry(1), 0.0);
        assertEquals(9.0, vec.getEntry(2), 0.0);
    }

    @Test
    void radarMeasurementExposesTimeEnuVectorAndCovariance() {
        Plot plot = enuPlot(1L, 0.0, 11.5, -22.25, 33.75);
        RealMatrix cov = HipparchusMatrices.diagonal(4.0, 4.0, 9.0);

        RadarMeasurement measurement = new RadarMeasurement(plot, 2.5, cov);

        assertEquals(2.5, measurement.getTime(), 0.0);
        assertEquals(11.5, measurement.getValue().getEntry(0), 0.0);
        assertEquals(-22.25, measurement.getValue().getEntry(1), 0.0);
        assertEquals(33.75, measurement.getValue().getEntry(2), 0.0);
        assertSame(cov, measurement.getCovariance());
    }

    @Test
    void kalmanTrackEvaluatesUpdatesAndSmoothsConstantVelocityMotion() {
        TrackerConfig config = TrackerConfig.defaults();
        double vx = 25.0;
        double vy = -15.0;
        double vz = 3.0;

        Plot p0 = enuPlot(1L, 0.0, 0.0, 0.0, 100.0);
        KalmanTrack track = new KalmanTrack(p0, config);

        assertEquals(1, track.hits());
        assertSame(p0, track.lastPlot());
        assertEquals(1, track.plots().size());
        assertTrue(track.gateSquared() > 10.0);

        for (int step = 1; step <= 8; step++) {
            double t = step;
            Plot next = enuPlot(step + 1L, t, vx * t, vy * t, 100.0 + vz * t);
            Plot farOutlier = enuPlot(1000L + step, t, vx * t + 800.0, vy * t - 800.0, 500.0);

            double nearDist = track.evaluate(next);
            double farDist = track.evaluate(farOutlier);
            assertTrue(nearDist < track.gateSquared(),
                    "Expected consistent motion inside gate at step " + step + ", got " + nearDist);
            assertTrue(farDist > track.gateSquared(),
                    "Expected far outlier outside gate at step " + step + ", got " + farDist);

            track.update(next);
            assertEquals(step + 1, track.hits());
            assertSame(next, track.lastPlot());
        }

        double[][] smoothedVelocities = track.smoothVelocities();
        assertEquals(9, smoothedVelocities.length);
        // Middle smoothed estimate should match true 3D velocity closely.
        double[] mid = smoothedVelocities[4];
        assertEquals(vx, mid[0], 0.5);
        assertEquals(vy, mid[1], 0.5);
        assertEquals(vz, mid[2], 0.5);
    }

    @Test
    void reconstructionResultEmptyReturnsAllEmptyLists() {
        ReconstructionResult empty = ReconstructionResult.empty();
        assertTrue(empty.getConfirmed().isEmpty());
        assertTrue(empty.getRejected().isEmpty());
        assertTrue(empty.getPlots().isEmpty());
        assertTrue(empty.getPredictions().isEmpty());
        assertTrue(empty.getPredictionHistory().isEmpty());
        assertTrue(empty.getOutputTracks().isEmpty());

        Plot p = enuPlot(1L, 0.0, 0.0, 0.0, 0.0);
        ReconstructionResult populated = new ReconstructionResult(
                List.of(), List.of(), List.of(p), List.of(), List.of(), List.of());
        assertEquals(1, populated.getPlots().size());
    }

    private static Plot enuPlot(long id, double seconds, double east, double north, double up) {
        Instant t = Instant.ofEpochSecond(1700000000L + (long) seconds);
        Plot plot = new Plot(id, t.toString(), t, 0.0, 0.0, up);
        plot.setEnu(east, north, up);
        return plot;
    }
}

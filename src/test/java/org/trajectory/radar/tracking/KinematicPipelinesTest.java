package org.trajectory.radar.tracking;

import org.junit.jupiter.api.Test;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import java.time.Instant;
import java.util.ArrayList;
import java.util.List;
import static org.junit.jupiter.api.Assertions.*;

class KinematicPipelinesTest {
    private List<Plot> points(double... xs) {
        List<Plot> plots = new ArrayList<>();
        for (int i = 0; i < xs.length; i++) {
            Instant time = Instant.ofEpochSecond(i);
            Plot p = new Plot(i, time.toString(), time, 0, 0, 0);
            p.setEnu(xs[i], 0, 0);
            plots.add(p);
        }
        return plots;
    }

    @Test void rawComputesFiniteDifferences() {
        double[][] v = KinematicPipelines.velocities(points(0, 2, 5), TrackerConfig.builder().kinematicFilterMethod("raw").build());
        assertEquals(2, v[1][0], 1e-9);
        assertEquals(3, v[2][0], 1e-9);
    }

    @Test void allMethodsProduceFiniteValuesForStraightMotion() {
        for (String method : KinematicPipelines.METHODS) {
            double[][] v = KinematicPipelines.velocities(points(0, 10, 20, 30, 40, 50, 60, 70), TrackerConfig.builder().kinematicFilterMethod(method).build());
            for (int i = 1; i < v.length; i++) {
                assertTrue(Double.isFinite(v[i][0]), method);
                assertEquals(10, v[i][0], 1e-5, method);
                assertEquals(0, v[i][1], 1e-5, method);
            }
        }
    }

    @Test void movingAverageActuallyChangesOutlier() {
        List<Plot> p = points(0, 1, 2, 20, 21, 22, 23, 24);
        double[][] raw = KinematicPipelines.velocities(p, TrackerConfig.builder().kinematicFilterMethod("raw").build());
        double[][] filtered = KinematicPipelines.velocities(p, TrackerConfig.builder().kinematicFilterMethod("moving_average").build());
        assertTrue(filtered[3][0] < raw[3][0]);
    }

    @Test void rejectsUnknownMethodEvenOnShortTrack() {
        assertThrows(IllegalArgumentException.class, () -> KinematicPipelines.velocities(points(0), TrackerConfig.builder().kinematicFilterMethod("unknown").build()));
        assertThrows(IllegalArgumentException.class, () -> new MultiTargetTracker(TrackerConfig.builder().kinematicFilterMethod("unknown").build()).reconstruct(List.of()));
    }

    @Test void robustKalmanRespondsLessToAnOutlier() {
        List<Plot> p = points(0, 1, 2, 80, 4, 5, 6, 7);
        double[][] regular = KinematicPipelines.velocities(p, TrackerConfig.builder().kinematicFilterMethod("kalman_rts").build());
        double[][] robust = KinematicPipelines.velocities(p, TrackerConfig.builder().kinematicFilterMethod("huber_kalman_rts").build());
        double regularError = 0, robustError = 0;
        for (int i = 1; i < p.size(); i++) {
            regularError += Math.abs(regular[i][0] - 1);
            robustError += Math.abs(robust[i][0] - 1);
        }
        assertTrue(robustError < regularError, "robust=" + robustError + ", regular=" + regularError);
    }

    @Test void hampelRejectsIsolatedSpeedSpike() {
        List<Plot> p = points(0, 1, 2, 3, 4, 20, 21, 22, 23, 24, 25);
        double[][] filtered = KinematicPipelines.velocities(p, TrackerConfig.builder().kinematicFilterMethod("median_only").build());
        assertEquals(1, filtered[5][0], 1e-9);
    }

    @Test void movingAverageMatchesHandCalculatedNearestBoundary() {
        double[][] v = KinematicPipelines.velocities(points(0, 1, 3, 6, 10, 15),
                TrackerConfig.builder().kinematicFilterMethod("moving_average").build());
        assertEquals(1.6, v[1][0], 1e-9);
        assertEquals(3, v[3][0], 1e-9);
        assertEquals(4.4, v[5][0], 1e-9);
    }

    @Test void savgolPreservesQuadraticVelocityIncludingEdges() {
        double[][] v = KinematicPipelines.velocities(points(0, 1, 5, 14, 30, 55, 91, 140),
                TrackerConfig.builder().kinematicFilterMethod("savgol").build());
        for (int i = 1; i <= 7; i++) assertEquals(i * i, v[i][0], 1e-8);
    }

    @Test void alphaBetaMatchesHandCalculatedAcceleration() {
        double[][] v = KinematicPipelines.velocities(points(0, 1, 4),
                TrackerConfig.builder().kinematicFilterMethod("alpha_beta").build());
        assertEquals(1, v[1][0], 1e-9);
        assertEquals(1.24, v[2][0], 1e-9);
    }

    @Test void allPipelinesHandleSingleAndDuplicateTimestamp() {
        for (String method : KinematicPipelines.METHODS) {
            TrackerConfig config = TrackerConfig.builder().kinematicFilterMethod(method).build();
            assertEquals(1, KinematicPipelines.velocities(points(0), config).length, method);
            List<Plot> p = new ArrayList<>(points(0, 1, 2));
            Instant time = p.get(0).getTime();
            Plot duplicate = new Plot(1, time.toString(), time, 0, 0, 0);
            duplicate.setEnu(0, 0, 0);
            p.set(1, duplicate);
            double[][] result = KinematicPipelines.velocities(p, config);
            for (double[] row : result) for (double value : row) assertTrue(Double.isFinite(value), method);
        }
    }
}

package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackerConfig;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;

import static org.junit.jupiter.api.Assertions.*;

class MultiTargetTrackerTest {
    private static Plot plot(long id, double t, double east, double north, double up) {
        // Convert test ENU positions to WGS-84 geodetic points, as production does.
        double distance = Math.hypot(east, north);
        double azimuth = Math.toDegrees(Math.atan2(east, north));
        GeodesicData position = Geodesic.WGS84.Direct(0.0, 0.0, azimuth, distance);
        Instant timestamp = Instant.ofEpochSecond(
                1700000000L + (long) Math.floor(t),
                Math.round((t - Math.floor(t)) * 1e9));
        return new Plot(
                id,
                Double.toString(1700000000.0 + t),
                timestamp,
                position.lat2,
                position.lon2,
                150.0 + up);
    }

    @Test void tracksIrregularlyTimedTargetAndRejectsIsolatedClutter() {
        List<Plot> plots = new ArrayList<>();
        double[] times = {0, 1, 2, 5, 6, 7};
        for (int i = 0; i < times.length; i++) {
            plots.add(plot(i + 1, times[i], 20 * times[i], 0, 0));
        }
        plots.add(plot(50, 3.5, 500, 400, 0));
        Collections.shuffle(plots, new java.util.Random(42));
        List<ReconstructedTrack> out = new MultiTargetTracker().reconstruct(plots).getOutputTracks();
        assertEquals(1, out.size());
        assertEquals(List.of(1L,2L,3L,4L,5L,6L), out.get(0).getPlotIds());
        assertEquals(20.0, out.get(0).getAverageSpeedMps(), 0.25);
        assertEquals(90.0, out.get(0).getAverageHeadingDeg(), 0.5);
        assertNull(out.get(0).getPoints().get(0).getSpeedMps());
    }

    @Test void separatesTargetsCrossingAtDifferentAltitudes() {
        List<Plot> plots = new ArrayList<>();
        for (int i = 0; i < 8; i++) {
            double t = i;
            plots.add(plot(2 * i + 1, t, 0, 20 * (t - 4), 50));
            plots.add(plot(2 * i + 2, t + 0.005, 20 * (t - 4), 0, -50));
        }
        List<ReconstructedTrack> out = new MultiTargetTracker().reconstruct(plots).getOutputTracks();
        assertEquals(2, out.size());
        assertEquals(8, out.get(0).getPlotIds().size());
        assertEquals(8, out.get(1).getPlotIds().size());
    }

    @Test void validatesConfigurationLikePython() {
        // Mirrors Python TrackerConfig.__post_init__: only the prediction parameters
        // are validated. (The Python reference does not reject duplicate plot ids.)
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionStepS(0.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(-1.0).build());
        assertThrows(IllegalArgumentException.class,
                () -> TrackerConfig.builder().predictionHorizonS(Double.NaN).build());
    }
}

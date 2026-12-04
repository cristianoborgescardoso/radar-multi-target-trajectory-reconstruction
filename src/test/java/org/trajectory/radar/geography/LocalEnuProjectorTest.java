package org.trajectory.radar.geography;

import org.trajectory.radar.domain.Plot;
import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;
import org.junit.jupiter.api.Test;

import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class LocalEnuProjectorTest {
    private static final double TEST_DISTANCE_METERS = 3_000.0;

    @Test
    void projectsWgs84PointsIntoEcefBasedLocalEnu() {
        GeodesicData eastward = Geodesic.WGS84.Direct(0.0, 0.0, 90.0, TEST_DISTANCE_METERS);
        GeodesicData westward = Geodesic.WGS84.Direct(0.0, 0.0, -90.0, TEST_DISTANCE_METERS);
        Plot eastPlot = plot(1, eastward);
        Plot westPlot = plot(2, westward);

        new LocalEnuProjector().project(List.of(eastPlot, westPlot));

        assertEquals(3_000.047, eastPlot.getEast(), 0.02);
        assertEquals(-3_000.047, westPlot.getEast(), 0.02);
        assertEquals(0.0, eastPlot.getNorth(), 1e-6);
        assertEquals(0.0, westPlot.getNorth(), 1e-6);
        assertEquals(-0.706, eastPlot.getUp(), 0.02);
        assertEquals(-0.706, westPlot.getUp(), 0.02);
    }

    @Test
    void projectsAnOriginPointToZero() {
        Plot origin = new Plot(1, Instant.EPOCH.toString(), Instant.EPOCH, -29.0, 22.0, 150.0);

        new LocalEnuProjector().project(List.of(origin));

        assertEquals(0.0, origin.getEast(), 1e-9);
        assertEquals(0.0, origin.getNorth(), 1e-9);
        assertTrue(Math.abs(origin.getUp()) < 1e-9);
    }

    @Test
    void roundTripsEnuBackToGeodetic() {
        // A few points around a non-equatorial, non-polar origin at varied heights.
        List<Plot> plots = List.of(
                new Plot(1, Instant.EPOCH.toString(), Instant.EPOCH, -29.65, 52.25, 120.0),
                new Plot(2, Instant.EPOCH.toString(), Instant.EPOCH, -29.66, 52.24, 340.0),
                new Plot(3, Instant.EPOCH.toString(), Instant.EPOCH, -29.64, 52.26, 78.0));

        LocalEnuProjector projector = new LocalEnuProjector();
        projector.project(plots);

        for (Plot plot : plots) {
            double[] geodetic = projector.enu2geodetic(plot.getEast(), plot.getNorth(), plot.getUp());
            assertEquals(plot.getLatitude(), geodetic[0], 1e-7);
            assertEquals(plot.getLongitude(), geodetic[1], 1e-7);
            assertEquals(plot.getAltitude(), geodetic[2], 1e-6);
        }
    }

    private static Plot plot(long id, GeodesicData position) {
        Instant timestamp = Instant.EPOCH.plusSeconds(id);
        return new Plot(id, timestamp.toString(), timestamp, position.lat2, position.lon2, 100.0);
    }
}

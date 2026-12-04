package org.trajectory.radar.geography;

import org.junit.jupiter.api.Test;
import org.trajectory.radar.domain.Plot;

import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class LocalEnuProjectorEdgeCasesTest {

    @Test
    void throwsWhenOriginOrInverseRequestedBeforeProjection() {
        LocalEnuProjector projector = new LocalEnuProjector();

        assertThrows(IllegalStateException.class, projector::getOrigin);
        assertThrows(IllegalStateException.class, () -> projector.enu2geodetic(0.0, 0.0, 0.0));

        // Projecting an empty list leaves the projector uninitialized.
        projector.project(List.of());
        assertThrows(IllegalStateException.class, projector::getOrigin);
        assertThrows(IllegalStateException.class, () -> projector.enu2geodetic(0.0, 0.0, 0.0));
    }

    @Test
    void originEqualsArithmeticMeanOfProjectedPlots() {
        List<Plot> plots = List.of(
                new Plot(1L, "t1", Instant.EPOCH, 10.0, 20.0, 100.0),
                new Plot(2L, "t2", Instant.EPOCH.plusSeconds(1), 12.0, 24.0, 200.0),
                new Plot(3L, "t3", Instant.EPOCH.plusSeconds(2), 14.0, 28.0, 300.0));

        LocalEnuProjector projector = new LocalEnuProjector();
        projector.project(plots);
        EnuOrigin origin = projector.getOrigin();

        assertEquals(12.0, origin.getLatitudeDegrees(), 1e-12);
        assertEquals(24.0, origin.getLongitudeDegrees(), 1e-12);
        assertEquals(200.0, origin.getAltitudeMeters(), 1e-12);
        // Middle plot matches the mean origin and projects to (0, 0, 0).
        assertEquals(0.0, plots.get(1).getEast(), 1e-9);
        assertEquals(0.0, plots.get(1).getNorth(), 1e-9);
        assertEquals(0.0, plots.get(1).getUp(), 1e-9);
    }

    @Test
    void roundTripsHighLatitudeNorthernSouthernAndPolarCoordinates() {
        double[][] testRegions = {
                {51.5196, 5.8584, 35.0},
                {-33.8688, 151.2093, 500.0},
                {89.9999999, 15.0, 1200.0},
                {-89.9999999, -45.0, 800.0},
                {0.0, 179.99, 250.0}
        };

        for (double[] region : testRegions) {
            double lat = region[0];
            double lon = region[1];
            double alt = region[2];
            double latDelta = lat > 0 ? -0.002 : 0.002;
            List<Plot> plots = List.of(
                    new Plot(1L, "t1", Instant.EPOCH, lat, lon, alt),
                    new Plot(2L, "t2", Instant.EPOCH.plusSeconds(1), lat + latDelta, lon - 0.002, alt + 45.0));

            LocalEnuProjector projector = new LocalEnuProjector();
            projector.project(plots);

            for (Plot plot : plots) {
                double[] recovered = projector.enu2geodetic(plot.getEast(), plot.getNorth(), plot.getUp());
                assertEquals(plot.getLatitude(), recovered[0], 1e-6,
                        "Latitude round-trip mismatch near lat=" + lat);
                if (Math.abs(lat) < 89.99) {
                    assertEquals(plot.getLongitude(), recovered[1], 1e-6,
                            "Longitude round-trip mismatch near lon=" + lon);
                }
                assertEquals(plot.getAltitude(), recovered[2], 1e-4,
                        "Altitude round-trip mismatch near lat=" + lat);
            }
        }
    }

    @Test
    void northwardDisplacementProducesPositiveNorthAndZeroEast() {
        List<Plot> plots = List.of(
                new Plot(1L, "t1", Instant.EPOCH, 0.0, 10.0, 0.0),
                new Plot(2L, "t2", Instant.EPOCH.plusSeconds(1), 0.01, 10.0, 0.0));

        new LocalEnuProjector().project(plots);

        assertEquals(0.0, plots.get(0).getEast(), 1e-6);
        assertEquals(0.0, plots.get(1).getEast(), 1e-6);
        assertTrue(plots.get(1).getNorth() > 500.0);
        assertEquals(-plots.get(0).getNorth(), plots.get(1).getNorth(), 1e-3);
    }
}

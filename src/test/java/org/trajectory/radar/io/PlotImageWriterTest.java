package org.trajectory.radar.io;

import net.sf.geographiclib.Geodesic;
import net.sf.geographiclib.GeodesicData;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.TrackerConfig;
import org.trajectory.radar.tracking.MultiTargetTracker;
import org.trajectory.radar.tracking.ReconstructionResult;

import javax.imageio.ImageIO;
import java.awt.Color;
import java.awt.image.BufferedImage;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.ArrayList;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PlotImageWriterTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void rendersConfirmedRejectedAndUnassignedPlotsToDiagnosticPng() throws Exception {
        List<Plot> plots = new ArrayList<>();
        for (int i = 0; i < 6; i++) {
            plots.add(plotAtEnu(i + 1, i, 25.0 * i, 5.0 * i, 100.0 + 3.0 * i));
        }
        // Far isolated point becomes a rejected clutter track.
        plots.add(plotAtEnu(99, 2.5, 700.0, -500.0, 220.0));

        ReconstructionResult result = new MultiTargetTracker(TrackerConfig.defaults()).reconstruct(plots);
        assertEquals(1, result.getConfirmed().size());
        assertEquals(1, result.getRejected().size());

        // Add an extra projected plot not present in confirmed or rejected to exercise the square marker branch.
        Plot unassigned = plotAtEnu(100, 3.0, 150.0, 200.0, 140.0);
        unassigned.setEnu(150.0, 200.0, 140.0);
        List<Plot> renderPlots = new ArrayList<>(plots);
        renderPlots.add(unassigned);

        Path output = temporaryDirectory.resolve("nested/dir/diagnostic.png");
        new PlotImageWriter().write(output, renderPlots, result);

        assertTrue(Files.isRegularFile(output));
        BufferedImage image = ImageIO.read(output.toFile());
        assertNotNull(image);
        assertEquals(1400, image.getWidth());
        assertEquals(760, image.getHeight());
        assertTrue(countNonWhitePixels(image) > 5_000, "Expected rendered axes, colorbar and plot markers");
    }

    @Test
    void rendersSinglePointAndIdenticalTimestampsWithoutDivisionByZero() throws Exception {
        Plot p1 = new Plot(1L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"),
                10.0, 20.0, 150.0);
        p1.setEnu(0.0, 0.0, 0.0);
        Plot p2 = new Plot(2L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"),
                10.0, 20.0, 150.0);
        p2.setEnu(0.0, 0.0, 0.0);

        Path output = temporaryDirectory.resolve("degenerate.png");
        new PlotImageWriter().write(output, List.of(p1, p2), ReconstructionResult.empty());

        BufferedImage image = ImageIO.read(output.toFile());
        assertNotNull(image);
        assertEquals(1400, image.getWidth());
        assertEquals(760, image.getHeight());
    }

    @Test
    void rendersEmptyInputPlaceholderImage() throws Exception {
        Path output = temporaryDirectory.resolve("empty.png");
        new PlotImageWriter().write(output, List.of(), ReconstructionResult.empty());

        BufferedImage image = ImageIO.read(output.toFile());
        assertNotNull(image);
        assertEquals(1400, image.getWidth());
        assertEquals(760, image.getHeight());
        assertTrue(countNonWhitePixels(image) > 100);
    }

    @Test
    void rejectsNonFinitePlotValues() {
        Plot badEast = new Plot(1L, "2026-01-01T00:00:00Z", Instant.EPOCH, 0.0, 0.0, 100.0);
        badEast.setEnu(Double.NaN, 0.0, 0.0);

        Path output = temporaryDirectory.resolve("bad.png");
        IllegalArgumentException ex = assertThrows(
                IllegalArgumentException.class,
                () -> new PlotImageWriter().write(output, List.of(badEast), ReconstructionResult.empty()));
        assertTrue(ex.getMessage().contains("finite"));

        Plot badAlt = new Plot(2L, "2026-01-01T00:00:00Z", Instant.EPOCH, 0.0, 0.0, Double.POSITIVE_INFINITY);
        assertThrows(
                IllegalArgumentException.class,
                () -> new PlotImageWriter().write(output, List.of(badAlt), ReconstructionResult.empty()));
    }

    private static Plot plotAtEnu(long id, double t, double east, double north, double altitude) {
        double distance = Math.hypot(east, north);
        double azimuth = Math.toDegrees(Math.atan2(east, north));
        GeodesicData position = Geodesic.WGS84.Direct(0.0, 0.0, azimuth, distance);
        Instant instant = Instant.ofEpochSecond(
                1700000000L + (long) Math.floor(t),
                Math.round((t - Math.floor(t)) * 1e9));
        return new Plot(id, Double.toString(1700000000.0 + t), instant,
                position.lat2, position.lon2, altitude);
    }

    private static int countNonWhitePixels(BufferedImage image) {
        int white = Color.WHITE.getRGB();
        int nonWhite = 0;
        for (int y = 0; y < image.getHeight(); y++) {
            for (int x = 0; x < image.getWidth(); x++) {
                if (image.getRGB(x, y) != white) {
                    nonWhite++;
                }
            }
        }
        return nonWhite;
    }
}

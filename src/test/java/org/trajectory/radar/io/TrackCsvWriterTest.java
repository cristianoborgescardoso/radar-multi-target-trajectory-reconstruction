package org.trajectory.radar.io;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPoint;

import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TrackCsvWriterTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void writesFlatCsvWithExactColumnsAndMultipleTracks() throws Exception {
        Plot p1 = new Plot(1L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"),
                1.0, 2.0, 100.0);
        Plot p2 = new Plot(2L, "2026-01-01T00:00:01Z", Instant.parse("2026-01-01T00:00:01Z"),
                1.1, 2.1, 105.0);
        Plot p3 = new Plot(3L, "2026-01-01T00:00:02Z", Instant.parse("2026-01-01T00:00:02Z"),
                3.0, 4.0, 200.0);

        TrackPoint tp1 = new TrackPoint(p1, 1.01, 2.01, 100.5, null, null, 0.85, 50.0);
        TrackPoint tp2 = new TrackPoint(p2, 1.11, 2.11, 105.5, 15.2, 45.0, 0.92, 70.0);
        TrackPoint tp3 = new TrackPoint(p3, 3.0, 4.0, 200.0, 0.0, null, 0.75, 60.0);

        ReconstructedTrack t1 = new ReconstructedTrack("T1", 0.9, 70.0, List.of(1L, 2L), 15.2, 45.0,
                List.of(tp1, tp2));
        ReconstructedTrack t2 = new ReconstructedTrack("T2", 0.75, 60.0, List.of(3L), 0.0, null,
                List.of(tp3));

        Path csv = temporaryDirectory.resolve("tracks.csv");
        new TrackCsvWriter().write(csv, List.of(t1, t2));

        List<String> lines = Files.readAllLines(csv);
        assertEquals(4, lines.size());
        assertEquals(
                "track_id,track_confidence,track_certainty,average_speed_mps,average_heading_deg,"
                        + "plot_id,timestamp,latitude,longitude,altitude,"
                        + "raw_latitude,raw_longitude,raw_altitude,"
                        + "speed_mps,heading_deg,confidence,certainty",
                lines.get(0));

        String[] row1 = lines.get(1).split(",", -1);
        assertEquals(17, row1.length);
        assertEquals("T1", row1[0]);
        assertEquals("0.9", row1[1]);
        assertEquals("70.0", row1[2]);
        assertEquals("15.2", row1[3]);
        assertEquals("45.0", row1[4]);
        assertEquals("1", row1[5]);
        assertEquals("2026-01-01T00:00:00Z", row1[6]);
        assertEquals("1.01", row1[7]);
        assertEquals("1.0", row1[10]);
        assertEquals("", row1[13]);
        assertEquals("", row1[14]);
        assertEquals("0.85", row1[15]);
        assertEquals("50.0", row1[16]);

        String[] row3 = lines.get(3).split(",", -1);
        assertEquals("T2", row3[0]);
        assertEquals("", row3[4]);
        assertEquals("0.0", row3[13]);
        assertEquals("", row3[14]);
    }

    @Test
    void writesPerTrackPointsCsvWithPointColumnsOnly() throws Exception {
        Plot p1 = new Plot(10L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"),
                -10.0, 20.0, 300.0);
        TrackPoint tp1 = new TrackPoint(p1, -10.0, 20.0, 300.0, 12.5, 180.0, 0.99, 100.0);
        ReconstructedTrack track = new ReconstructedTrack("T1", 0.99, 100.0, List.of(10L), 12.5, 180.0,
                List.of(tp1));

        Path pointsCsv = temporaryDirectory.resolve("T1_points.csv");
        new TrackCsvWriter().writePoints(pointsCsv, track);

        List<String> lines = Files.readAllLines(pointsCsv);
        assertEquals(2, lines.size());
        assertEquals(
                "plot_id,timestamp,latitude,longitude,altitude,"
                        + "raw_latitude,raw_longitude,raw_altitude,"
                        + "speed_mps,heading_deg,confidence,certainty",
                lines.get(0));
        String[] cells = lines.get(1).split(",", -1);
        assertEquals(12, cells.length);
        assertEquals("10", cells[0]);
        assertEquals("12.5", cells[8]);
        assertEquals("180.0", cells[9]);
    }

    @Test
    void escapesSpecialCsvCharactersAndHandlesNullTimestamp() throws Exception {
        Plot commaPlot = new Plot(1L, "2026,01,\"01\"", Instant.EPOCH, 0.0, 0.0, 0.0);
        Plot nullTsPlot = new Plot(2L, null, Instant.EPOCH, 0.0, 0.0, 0.0);
        TrackPoint tp1 = new TrackPoint(commaPlot, 0.0, 0.0, 0.0, null, null, 0.5, 50.0);
        TrackPoint tp2 = new TrackPoint(nullTsPlot, 0.0, 0.0, 0.0, null, null, 0.5, 50.0);
        ReconstructedTrack track = new ReconstructedTrack("T1", 0.5, 50.0, List.of(1L, 2L), 0.0, null,
                List.of(tp1, tp2));

        Path csv = temporaryDirectory.resolve("escaped.csv");
        new TrackCsvWriter().writePoints(csv, track);

        List<String> lines = Files.readAllLines(csv);
        assertEquals(3, lines.size());
        assertTrue(lines.get(1).startsWith("1,\"2026,01,\"\"01\"\"\",0.0"));
        assertTrue(lines.get(2).startsWith("2,,0.0"));
    }

    @Test
    void writesHeaderOnlyWhenTrackListIsEmpty() throws Exception {
        Path csv = temporaryDirectory.resolve("empty.csv");
        new TrackCsvWriter().write(csv, List.of());

        List<String> lines = Files.readAllLines(csv);
        assertEquals(1, lines.size());
        assertTrue(lines.get(0).startsWith("track_id,track_confidence,"));
    }
}

package org.trajectory.radar.io;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPoint;

import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.List;
import java.util.stream.Stream;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TrackFolderExporterTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void exportsOneSubfolderPerTrackWithJsonAndPointsCsv() throws Exception {
        Plot p1 = new Plot(1L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"),
                10.0, 20.0, 100.0);
        Plot p2 = new Plot(2L, "2026-01-01T00:00:01Z", Instant.parse("2026-01-01T00:00:01Z"),
                10.001, 20.001, 101.0);
        Plot p3 = new Plot(3L, "2026-01-01T00:00:02Z", Instant.parse("2026-01-01T00:00:02Z"),
                -5.0, 15.0, 250.0);

        ReconstructedTrack t1 = new ReconstructedTrack(
                "T1", 0.95, 90.0, List.of(1L, 2L), 14.0, 45.0,
                List.of(
                        new TrackPoint(p1, 10.0, 20.0, 100.0, null, null, 0.9, 70.0),
                        new TrackPoint(p2, 10.001, 20.001, 101.0, 14.0, 45.0, 0.95, 90.0)));
        ReconstructedTrack t2 = new ReconstructedTrack(
                "T2", 0.80, 60.0, List.of(3L), 0.0, null,
                List.of(new TrackPoint(p3, -5.0, 15.0, 250.0, null, null, 0.8, 60.0)));

        Path baseFolder = temporaryDirectory.resolve("nested/diagnostics/tracks");
        new TrackFolderExporter().export(List.of(t1, t2), baseFolder);

        Path t1Json = baseFolder.resolve("T1/T1_track.json");
        Path t1Csv = baseFolder.resolve("T1/T1_points.csv");
        Path t2Json = baseFolder.resolve("T2/T2_track.json");
        Path t2Csv = baseFolder.resolve("T2/T2_points.csv");

        assertTrue(Files.isRegularFile(t1Json));
        assertTrue(Files.isRegularFile(t1Csv));
        assertTrue(Files.isRegularFile(t2Json));
        assertTrue(Files.isRegularFile(t2Csv));

        ObjectMapper mapper = new ObjectMapper();
        JsonNode t1Node = mapper.readTree(t1Json.toFile());
        assertEquals("T1", t1Node.get("track_id").asText());
        assertEquals(2, t1Node.get("points").size());

        JsonNode t2Node = mapper.readTree(t2Json.toFile());
        assertEquals("T2", t2Node.get("track_id").asText());
        assertEquals(1, t2Node.get("points").size());

        assertEquals(3, Files.readAllLines(t1Csv).size());
        assertEquals(2, Files.readAllLines(t2Csv).size());
    }

    @Test
    void createsEmptyBaseDirectoryWhenNoTracksExist() throws Exception {
        Path baseFolder = temporaryDirectory.resolve("empty-tracks");
        new TrackFolderExporter().export(List.of(), baseFolder);

        assertTrue(Files.isDirectory(baseFolder));
        try (Stream<Path> entries = Files.list(baseFolder)) {
            assertEquals(0L, entries.count());
        }
    }
}

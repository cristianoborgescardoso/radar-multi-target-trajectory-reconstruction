package org.trajectory.radar.io;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPoint;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Path;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TrackJsonWriterTest {
    @TempDir
    Path temporaryDirectory;

    @Test
    void writesTheRequiredTrackAndPointFieldNamesInOrder() throws Exception {
        Instant time = Instant.parse("2026-01-01T00:00:00Z");
        Plot plot = new Plot(7L, time.toString(), time, 1.0, 2.0, 3.0);
        ReconstructedTrack track = new ReconstructedTrack(
                "T1",
                0.5,
                30.0,
                List.of(7L),
                0.0,
                null,
                List.of(new TrackPoint(plot, 1.0, 2.0, 3.0, null, null, 0.5, 30.0)));
        Path output = temporaryDirectory.resolve("tracks.json");

        new TrackJsonWriter().write(output, List.of(track));

        JsonNode written = new ObjectMapper().readTree(output.toFile()).get(0);
        assertFieldOrder(written,
                "track_id", "confidence", "certainty", "plot_ids",
                "average_speed_mps", "average_heading_deg", "points");
        assertEquals("T1", written.get("track_id").asText());
        assertEquals(7L, written.get("plot_ids").get(0).asLong());
        assertTrue(written.get("average_heading_deg").isNull());

        JsonNode point = written.get("points").get(0);
        assertFieldOrder(point,
                "plot_id", "timestamp", "latitude", "longitude", "altitude",
                "raw_latitude", "raw_longitude", "raw_altitude",
                "speed_mps", "heading_deg", "confidence", "certainty");
        assertEquals(7L, point.get("plot_id").asLong());
        assertEquals(time.toString(), point.get("timestamp").asText());
        assertEquals(1.0, point.get("raw_latitude").asDouble());
        assertEquals(2.0, point.get("raw_longitude").asDouble());
        assertEquals(3.0, point.get("raw_altitude").asDouble());
        assertTrue(point.get("speed_mps").isNull());
        assertTrue(point.get("heading_deg").isNull());
        assertEquals(0.5, point.get("confidence").asDouble());
        assertEquals(30.0, point.get("certainty").asDouble());
    }

    private static void assertFieldOrder(JsonNode node, String... expected) {
        List<String> actual = new ArrayList<>();
        node.fieldNames().forEachRemaining(actual::add);
        assertEquals(Arrays.asList(expected), actual);
    }
}

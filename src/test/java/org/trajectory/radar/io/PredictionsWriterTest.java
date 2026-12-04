package org.trajectory.radar.io;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.domain.PredictedPoint;
import org.trajectory.radar.domain.TrackPrediction;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PredictionsWriterTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void writesFormattedPredictionsSnapshotWithCovarianceMatrix() throws Exception {
        double[][] covariance = {
                {4.25, 0.0, 0.0},
                {0.0, 5.5, 0.0},
                {0.0, 0.0, 6.75}
        };
        PredictedPoint pt1 = new PredictedPoint(
                1700000011.0, 1.0, 20.0, 10.0, 5.0, 20.0, 0.0, 0.0, covariance,
                0.0001, 0.0002, 155.0);
        PredictedPoint pt2 = new PredictedPoint(
                1700000012.0, 2.0, 40.0, 10.0, 5.0, 20.0, 0.0, 0.0, covariance,
                0.0001, 0.0004, 155.0);

        TrackPrediction confirmed = new TrackPrediction(
                1, true, 1700000010.0, 1700000010.0, 2.0, List.of(pt1, pt2));
        TrackPrediction tentative = new TrackPrediction(
                2, false, 1700000009.0, 1700000010.0, 2.0, List.of());

        Path file = temporaryDirectory.resolve("tracks_predictions.json");
        new PredictionsWriter().write(file, List.of(confirmed, tentative));

        String raw = Files.readString(file);
        assertTrue(raw.contains("\n"), "Expected indented JSON output");

        JsonNode root = new ObjectMapper().readTree(raw);
        assertTrue(root.isArray());
        assertEquals(2, root.size());

        JsonNode first = root.get(0);
        assertEquals(1, first.get("internal_track_id").asInt());
        assertTrue(first.get("is_confirmed").asBoolean());
        assertEquals(1700000010.0, first.get("last_detection_timestamp").asDouble(), 0.0);
        assertEquals(1700000010.0, first.get("as_of_timestamp").asDouble(), 0.0);
        assertEquals(2.0, first.get("horizon_s").asDouble(), 0.0);
        assertEquals(2, first.get("points").size());
        assertEquals(1.0, first.get("points").get(0).get("offset_s").asDouble(), 0.0);
        assertEquals(4.25, first.get("points").get(0).get("position_covariance_enu_m2").get(0).get(0).asDouble(), 0.0);
        assertEquals(6.75, first.get("points").get(0).get("position_covariance_enu_m2").get(2).get(2).asDouble(), 0.0);

        JsonNode second = root.get(1);
        assertEquals(2, second.get("internal_track_id").asInt());
        assertFalse(second.get("is_confirmed").asBoolean());
        assertEquals(0, second.get("points").size());
    }

    @Test
    void writesEmptyArrayWhenPredictionsListIsEmpty() throws Exception {
        Path file = temporaryDirectory.resolve("empty_predictions.json");
        new PredictionsWriter().write(file, List.of());

        JsonNode root = new ObjectMapper().readTree(file.toFile());
        assertTrue(root.isArray());
        assertEquals(0, root.size());
    }
}

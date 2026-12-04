package org.trajectory.radar.domain;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.trajectory.radar.geography.EnuOrigin;

import java.time.Instant;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertArrayEquals;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

class DomainModelTest {

    private final ObjectMapper mapper = new ObjectMapper();

    @Test
    void plotRetainsSourceFieldsAndMutableAnnotations() {
        Instant time = Instant.parse("2026-06-10T05:43:32.305Z");
        Plot plot = new Plot(42L, "2026-06-10T05:43:32.305Z", time, -29.33, 22.09, 200.5);

        assertEquals(42L, plot.getId());
        assertEquals("2026-06-10T05:43:32.305Z", plot.getTimestamp());
        assertEquals(time, plot.getTime());
        assertEquals(-29.33, plot.getLatitude(), 0.0);
        assertEquals(22.09, plot.getLongitude(), 0.0);
        assertEquals(200.5, plot.getAltitude(), 0.0);
        assertNull(plot.getTrackId());
        assertNull(plot.getSpeedMps());
        assertNull(plot.getHeadingDeg());
        assertNull(plot.getConfidence());
        assertNull(plot.getCertainty());

        plot.setEnu(12.5, -4.25, 3.75);
        plot.setTrackId("T1");
        plot.setSpeedMps(18.4);
        plot.setHeadingDeg(135.0);
        plot.setConfidence(0.92);
        plot.setCertainty(80.0);

        assertEquals(12.5, plot.getEast(), 0.0);
        assertEquals(-4.25, plot.getNorth(), 0.0);
        assertEquals(3.75, plot.getUp(), 0.0);
        assertEquals("T1", plot.getTrackId());
        assertEquals(18.4, plot.getSpeedMps(), 0.0);
        assertEquals(135.0, plot.getHeadingDeg(), 0.0);
        assertEquals(0.92, plot.getConfidence(), 0.0);
        assertEquals(80.0, plot.getCertainty(), 0.0);
    }

    @Test
    void trackPointSerializesFieldsInCanonicalOrder() throws Exception {
        Plot plot = new Plot(7L, "2026-06-10T05:43:33Z", Instant.parse("2026-06-10T05:43:33Z"),
                10.1, 20.2, 300.3);
        TrackPoint point = new TrackPoint(plot, 10.11, 20.22, 300.33, 25.5, 90.25, 0.88, 70.0);

        assertEquals(7L, point.getPlotId());
        assertEquals("2026-06-10T05:43:33Z", point.getTimestamp());
        assertEquals(10.11, point.getLatitude(), 0.0);
        assertEquals(20.22, point.getLongitude(), 0.0);
        assertEquals(300.33, point.getAltitude(), 0.0);
        assertEquals(10.1, point.getRawLatitude(), 0.0);
        assertEquals(20.2, point.getRawLongitude(), 0.0);
        assertEquals(300.3, point.getRawAltitude(), 0.0);
        assertEquals(25.5, point.getSpeedMps(), 0.0);
        assertEquals(90.25, point.getHeadingDeg(), 0.0);
        assertEquals(0.88, point.getConfidence(), 0.0);
        assertEquals(70.0, point.getCertainty(), 0.0);

        JsonNode json = mapper.readTree(mapper.writeValueAsString(point));
        assertEquals(
                List.of("plot_id", "timestamp", "latitude", "longitude", "altitude",
                        "raw_latitude", "raw_longitude", "raw_altitude",
                        "speed_mps", "heading_deg", "confidence", "certainty"),
                fieldNames(json));
        assertEquals(7L, json.get("plot_id").asLong());
        assertEquals(10.1, json.get("raw_latitude").asDouble(), 0.0);
    }

    @Test
    void reconstructedTrackSerializesSchemaAndNullableHeading() throws Exception {
        Plot p1 = new Plot(1L, "2026-01-01T00:00:00Z", Instant.parse("2026-01-01T00:00:00Z"), 0, 0, 10);
        TrackPoint tp1 = new TrackPoint(p1, 0, 0, 10, null, null, 0.5, 50.0);
        ReconstructedTrack track = new ReconstructedTrack("T1", 0.91, 80.0, List.of(1L), 0.0, null, List.of(tp1));

        assertEquals("T1", track.getTrackId());
        assertEquals(0.91, track.getConfidence(), 0.0);
        assertEquals(80.0, track.getCertainty(), 0.0);
        assertEquals(List.of(1L), track.getPlotIds());
        assertEquals(0.0, track.getAverageSpeedMps(), 0.0);
        assertNull(track.getAverageHeadingDeg());
        assertEquals(1, track.getPoints().size());

        JsonNode json = mapper.readTree(mapper.writeValueAsString(track));
        assertEquals(
                List.of("track_id", "confidence", "certainty", "plot_ids",
                        "average_speed_mps", "average_heading_deg", "points"),
                fieldNames(json));
        assertTrue(json.get("average_heading_deg").isNull());
        assertTrue(json.get("points").get(0).get("speed_mps").isNull());
    }

    @Test
    void predictedPointAndTrackPredictionSerializeInCanonicalOrder() throws Exception {
        double[][] cov = {
                {4.0, 0.1, 0.0},
                {0.1, 5.0, 0.0},
                {0.0, 0.0, 6.0}
        };
        PredictedPoint point = new PredictedPoint(
                1700000010.0, 2.0, 100.0, 200.0, 50.0, 10.0, 5.0, 0.5, cov,
                -29.3, 22.1, 250.0);

        assertEquals(1700000010.0, point.getTimestamp(), 0.0);
        assertEquals(2.0, point.getOffsetS(), 0.0);
        assertEquals(100.0, point.getX(), 0.0);
        assertEquals(200.0, point.getY(), 0.0);
        assertEquals(50.0, point.getZ(), 0.0);
        assertEquals(10.0, point.getVx(), 0.0);
        assertEquals(5.0, point.getVy(), 0.0);
        assertEquals(0.5, point.getVz(), 0.0);
        assertEquals(-29.3, point.getLatitude(), 0.0);
        assertEquals(22.1, point.getLongitude(), 0.0);
        assertEquals(250.0, point.getAltitude(), 0.0);
        assertEquals(5.0, point.getPositionCovarianceEnuM2()[1][1], 0.0);
        assertTrue(point.toString().contains("x=100.0"));
        assertTrue(point.toString().contains("cov="));

        JsonNode pointJson = mapper.readTree(mapper.writeValueAsString(point));
        assertEquals(
                List.of("timestamp", "offset_s", "x", "y", "z", "vx", "vy", "vz",
                        "position_covariance_enu_m2", "latitude", "longitude", "altitude"),
                fieldNames(pointJson));

        TrackPrediction prediction = new TrackPrediction(
                3, true, 1700000008.0, 1700000008.0, 5.0, List.of(point));
        assertEquals(3, prediction.getInternalTrackId());
        assertTrue(prediction.isConfirmed());
        assertEquals(1700000008.0, prediction.getLastDetectionTimestamp(), 0.0);
        assertEquals(1700000008.0, prediction.getAsOfTimestamp(), 0.0);
        assertEquals(5.0, prediction.getHorizonS(), 0.0);
        assertEquals(1, prediction.getPoints().size());

        JsonNode predJson = mapper.readTree(mapper.writeValueAsString(prediction));
        assertEquals(
                List.of("internal_track_id", "is_confirmed", "last_detection_timestamp",
                        "as_of_timestamp", "horizon_s", "points"),
                fieldNames(predJson));
        assertTrue(predJson.get("is_confirmed").asBoolean());
    }

    @Test
    void predictionHistoryModelsAndEnuOriginExposeAllFields() throws Exception {
        double[] state = {1.0, 2.0, 3.0, 4.0, 5.0, 6.0};
        PredictionHistoryTrack historyTrack = new PredictionHistoryTrack(2, false, 1700000001.0, state);
        assertEquals(2, historyTrack.getInternalTrackId());
        assertFalse(historyTrack.isConfirmed());
        assertEquals(1700000001.0, historyTrack.getLastT(), 0.0);
        assertArrayEquals(state, historyTrack.getState(), 0.0);
        assertNull(historyTrack.getTrackId());

        historyTrack.setTrackId("Candidate 2");
        assertEquals("Candidate 2", historyTrack.getTrackId());

        JsonNode historyJson = mapper.readTree(mapper.writeValueAsString(historyTrack));
        assertEquals(2, historyJson.get("internal_track_id").asInt());
        assertFalse(historyJson.get("is_confirmed").asBoolean());
        assertEquals(1700000001.0, historyJson.get("last_t").asDouble(), 0.0);
        assertEquals("Candidate 2", historyJson.get("track_id").asText());

        PredictionHistoryFrame frame = new PredictionHistoryFrame(1700000002.0, List.of(historyTrack));
        assertEquals(1700000002.0, frame.getTimestamp(), 0.0);
        assertEquals(1, frame.getTracks().size());

        EnuOrigin origin = new EnuOrigin(-29.5, 22.25, 180.0);
        assertEquals(-29.5, origin.getLatitudeDegrees(), 0.0);
        assertEquals(22.25, origin.getLongitudeDegrees(), 0.0);
        assertEquals(180.0, origin.getAltitudeMeters(), 0.0);
    }

    private static List<String> fieldNames(JsonNode node) {
        List<String> names = new ArrayList<>();
        Iterator<String> iterator = node.fieldNames();
        while (iterator.hasNext()) {
            names.add(iterator.next());
        }
        return names;
    }
}

package org.trajectory.radar.cli;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.config.PropertiesFileNotFoundException;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class TrackerCommandEdgeCasesTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void appliesPropertiesFileAndEqualsSyntaxOverridesWithoutImage() throws Exception {
        Path input = temporaryDirectory.resolve("plots.json");
        Path output = temporaryDirectory.resolve("out/result.json");
        Files.createDirectories(output.getParent());
        Path config = temporaryDirectory.resolve("custom.properties");

        Files.writeString(config,
                "min_confirmed_hits = 5\n"
                        + "prediction_horizon_s = 3.0\n"
                        + "prediction_step_s = 1.0\n");

        Files.writeString(input,
                "["
                        + "{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0.0,\"longitude\":0.0000,\"altitude\":100},"
                        + "{\"id\":2,\"timestamp\":\"2026-01-01T00:00:01Z\",\"latitude\":0.0,\"longitude\":0.0002,\"altitude\":100},"
                        + "{\"id\":3,\"timestamp\":\"2026-01-01T00:00:02Z\",\"latitude\":0.0,\"longitude\":0.0004,\"altitude\":100}"
                        + "]");

        // CLI override (--min_confirmed_hits=2) takes precedence over custom.properties (5).
        TrackerCommand.run(new String[] {
                input.toString(),
                output.toString(),
                "--config=" + config,
                "--min_confirmed_hits=2",
                "--kinematic-filter-method",
                "raw"
        });

        ObjectMapper mapper = new ObjectMapper();
        JsonNode tracks = mapper.readTree(output.toFile());
        assertEquals(1, tracks.size());
        assertEquals("T1", tracks.get(0).get("track_id").asText());
        assertEquals(3, tracks.get(0).get("plot_ids").size());

        Path csv = temporaryDirectory.resolve("out/result.csv");
        Path predictions = temporaryDirectory.resolve("out/result_predictions.json");
        Path t1Json = temporaryDirectory.resolve("out/tracks/T1/T1_track.json");
        Path t1Csv = temporaryDirectory.resolve("out/tracks/T1/T1_points.csv");

        assertTrue(Files.isRegularFile(csv));
        assertTrue(Files.isRegularFile(predictions));
        assertTrue(Files.isRegularFile(t1Json));
        assertTrue(Files.isRegularFile(t1Csv));

        JsonNode predNode = mapper.readTree(predictions.toFile());
        assertEquals(1, predNode.size());
        assertEquals(3.0, predNode.get(0).get("horizon_s").asDouble(), 0.0);
        // Forecast includes offset 0.0 plus steps 1.0, 2.0, 3.0.
        assertEquals(4, predNode.get(0).get("points").size());
        assertEquals(0.0, predNode.get(0).get("points").get(0).get("offset_s").asDouble(), 1e-6);
        assertEquals(3.0, predNode.get(0).get("points").get(3).get("offset_s").asDouble(), 1e-6);
    }

    @Test
    void handlesShortConfigFlagAndNonJsonOutputExtension() throws Exception {
        Path input = temporaryDirectory.resolve("plots.json");
        Path output = temporaryDirectory.resolve("subdir/tracks.out");
        Files.createDirectories(output.getParent());
        Path config = temporaryDirectory.resolve("short.properties");

        Files.writeString(config, "min_confirmed_hits = 2\n");
        Files.writeString(input,
                "["
                        + "{\"id\":1,\"timestamp\":1700000000,\"latitude\":0.0,\"longitude\":0.0,\"altitude\":50},"
                        + "{\"id\":2,\"timestamp\":1700000001,\"latitude\":0.0,\"longitude\":0.0001,\"altitude\":50}"
                        + "]");

        TrackerCommand.run(new String[] {
                "-c", config.toString(),
                input.toString(),
                output.toString()
        });

        assertTrue(Files.isRegularFile(output));
        assertTrue(Files.isRegularFile(temporaryDirectory.resolve("subdir/tracks.out.csv")));
        assertTrue(Files.isRegularFile(temporaryDirectory.resolve("subdir/tracks.out_predictions.json")));
        assertFalse(Files.exists(temporaryDirectory.resolve("subdir/plots.png")));
    }

    @Test
    void resolvesTracksFolderDifferentlyForRootVsSubdirectory() {
        Path cwdOutput = Paths.get(System.getProperty("user.dir")).resolve("tracks.json");
        Path rootTracks = TrackerCommand.tracksFolderFor(cwdOutput.toString());
        assertEquals(Paths.get(System.getProperty("user.dir")).resolve("diagnostics").resolve("tracks"), rootTracks);

        Path nestedOutput = temporaryDirectory.resolve("run1/tracks.json");
        Path nestedTracks = TrackerCommand.tracksFolderFor(nestedOutput.toString());
        assertEquals(temporaryDirectory.resolve("run1/tracks"), nestedTracks);
    }

    @Test
    void rejectsUnknownOptionsMissingValuesAndExtraPositionalArgs() throws Exception {
        Path input = temporaryDirectory.resolve("empty.json");
        Path output = temporaryDirectory.resolve("out.json");
        Files.writeString(input, "[]");

        IllegalArgumentException unknown = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerCommand.run(new String[] {input.toString(), output.toString(), "--does-not-exist", "1"}));
        assertTrue(unknown.getMessage().contains("Unknown option"));

        IllegalArgumentException missingAtEnd = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerCommand.run(new String[] {input.toString(), output.toString(), "--scan-window-s"}));
        assertTrue(missingAtEnd.getMessage().contains("Missing value"));

        IllegalArgumentException missingBeforeNextFlag = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerCommand.run(new String[] {
                        input.toString(), output.toString(), "--scan-window-s", "--max-coast-s", "4"}));
        assertTrue(missingBeforeNextFlag.getMessage().contains("Missing value"));

        IllegalArgumentException tooMany = assertThrows(
                IllegalArgumentException.class,
                () -> TrackerCommand.run(new String[] {
                        input.toString(), output.toString(), temporaryDirectory.resolve("a.png").toString(), "extra"}));
        assertTrue(tooMany.getMessage().contains("Too many positional arguments"));

        assertThrows(
                PropertiesFileNotFoundException.class,
                () -> TrackerCommand.run(new String[] {
                        input.toString(), output.toString(), "-c", temporaryDirectory.resolve("missing.properties").toString()}));
    }
}

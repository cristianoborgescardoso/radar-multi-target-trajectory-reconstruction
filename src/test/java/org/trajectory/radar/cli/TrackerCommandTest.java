package org.trajectory.radar.cli;

import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import javax.imageio.ImageIO;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

class TrackerCommandTest {
    @TempDir
    Path temporaryDirectory;

    @Test
    void readsInputAppliesCliConfigurationAndWritesTracks() throws Exception {
        Path input = temporaryDirectory.resolve("plots.json");
        Path output = temporaryDirectory.resolve("tracks.json");
        Path image = temporaryDirectory.resolve("images/plots.png");
        Files.writeString(input,
                "[{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0,\"longitude\":0,\"altitude\":0},"
                        + "{\"id\":2,\"timestamp\":\"2026-01-01T00:00:01Z\",\"latitude\":0,\"longitude\":0.0001,\"altitude\":0}]");

        TrackerCommand.run(new String[] {
                input.toString(),
                output.toString(),
                image.toString(),
                "--min-confirmed-hits",
                "2"
        });

        JsonNode written = new ObjectMapper().readTree(output.toFile());
        assertEquals(1, written.size());
        assertEquals(2, written.get(0).get("plot_ids").size());
        assertNotNull(ImageIO.read(image.toFile()));
    }

    @Test
    void createsImageForEmptyInput() throws Exception {
        Path input = temporaryDirectory.resolve("empty.json");
        Path image = temporaryDirectory.resolve("empty.png");
        Files.writeString(input, "[]");
        TrackerCommand.run(new String[] {input.toString(), temporaryDirectory.resolve("out.json").toString(), image.toString()});
        assertEquals(1400, ImageIO.read(image.toFile()).getWidth());
    }
}

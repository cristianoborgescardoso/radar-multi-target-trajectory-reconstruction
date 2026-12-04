package org.trajectory.radar.io;

import org.trajectory.radar.domain.Plot;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PlotJsonReaderTest {
    @TempDir
    Path temporaryDirectory;

    @Test
    void readsIsoAndUnixSecondTimestamps() throws Exception {
        Path input = temporaryDirectory.resolve("plots.json");
        Files.writeString(input,
                "[{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00.250Z\",\"latitude\":1,\"longitude\":2,\"altitude\":3},"
                        + "{\"id\":2,\"timestamp\":1767225601.5,\"latitude\":4,\"longitude\":5,\"altitude\":6}]");

        List<Plot> plots = new PlotJsonReader().read(input);

        assertEquals(2, plots.size());
        assertEquals(250_000_000, plots.get(0).getTime().getNano());
        assertEquals(1_767_225_601L, plots.get(1).getTime().getEpochSecond());
        assertEquals(500_000_000, plots.get(1).getTime().getNano());
    }

    @Test
    void reportsInvalidRowsWithTheirArrayIndex() throws Exception {
        Path input = temporaryDirectory.resolve("invalid-plots.json");
        Files.writeString(input, "[{\"id\": 1}]");

        IllegalArgumentException error = assertThrows(
                IllegalArgumentException.class,
                () -> new PlotJsonReader().read(input));

        assertTrue(error.getMessage().contains("array index 0"));
    }
}

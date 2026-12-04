package org.trajectory.radar.io;

import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.trajectory.radar.domain.Plot;

import java.nio.file.Files;
import java.nio.file.Path;
import java.time.Instant;
import java.util.List;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

class PlotJsonReaderEdgeCasesTest {

    @TempDir
    Path temporaryDirectory;

    @Test
    void parsesEmptyArrayAndOffsetDateTimeTimestamps() throws Exception {
        Path empty = temporaryDirectory.resolve("empty.json");
        Files.writeString(empty, "[]");
        assertTrue(new PlotJsonReader().read(empty).isEmpty());

        Path offsetFile = temporaryDirectory.resolve("offset.json");
        Files.writeString(offsetFile,
                "["
                        + "{\"id\":1,\"timestamp\":\"2026-06-10T07:43:32.305+02:00\",\"latitude\":-29.3,\"longitude\":22.1,\"altitude\":200},"
                        + "{\"id\":2,\"timestamp\":\"2026-06-10T02:43:32.305-03:00\",\"latitude\":-29.4,\"longitude\":22.2,\"altitude\":205},"
                        + "{\"id\":3,\"timestamp\":1700000000,\"latitude\":0.0,\"longitude\":0.0,\"altitude\":0.0}"
                        + "]");

        List<Plot> plots = new PlotJsonReader().read(offsetFile);
        assertEquals(3, plots.size());
        assertEquals(Instant.parse("2026-06-10T05:43:32.305Z"), plots.get(0).getTime());
        assertEquals("2026-06-10T07:43:32.305+02:00", plots.get(0).getTimestamp());
        assertEquals(Instant.parse("2026-06-10T05:43:32.305Z"), plots.get(1).getTime());
        assertEquals(Instant.ofEpochSecond(1700000000L), plots.get(2).getTime());
        assertEquals("1700000000", plots.get(2).getTimestamp());
    }

    @Test
    void rejectsNonArrayJsonRoot() throws Exception {
        Path objectRoot = temporaryDirectory.resolve("object.json");
        Files.writeString(objectRoot, "{\"id\":1}");

        IllegalArgumentException ex = assertThrows(
                IllegalArgumentException.class,
                () -> new PlotJsonReader().read(objectRoot));
        assertTrue(ex.getMessage().contains("array of plots"));

        Path scalarRoot = temporaryDirectory.resolve("scalar.json");
        Files.writeString(scalarRoot, "123");
        assertThrows(IllegalArgumentException.class, () -> new PlotJsonReader().read(scalarRoot));
    }

    @Test
    void rejectsMissingOrNullRequiredFieldsWithRowIndex() throws Exception {
        String[] brokenRows = {
                "{\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0,\"longitude\":0,\"altitude\":0}",
                "{\"id\":1,\"latitude\":0,\"longitude\":0,\"altitude\":0}",
                "{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00Z\",\"longitude\":0,\"altitude\":0}",
                "{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0,\"altitude\":0}",
                "{\"id\":1,\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0,\"longitude\":0}",
                "{\"id\":1,\"timestamp\":null,\"latitude\":0,\"longitude\":0,\"altitude\":0}",
                "42"
        };
        String[] expectedFields = {"id", "timestamp", "latitude", "longitude", "altitude", "timestamp", "id"};

        String validRow = "{\"id\":0,\"timestamp\":\"2026-01-01T00:00:00Z\",\"latitude\":0,\"longitude\":0,\"altitude\":0}";
        for (int i = 0; i < brokenRows.length; i++) {
            Path file = temporaryDirectory.resolve("broken-" + i + ".json");
            Files.writeString(file, "[" + validRow + "," + brokenRows[i] + "]");

            IllegalArgumentException ex = assertThrows(
                    IllegalArgumentException.class,
                    () -> new PlotJsonReader().read(file));
            assertTrue(ex.getMessage().contains("array index 1"),
                    "Expected index 1 in message: " + ex.getMessage());
            assertTrue(ex.getMessage().contains(expectedFields[i]),
                    "Expected field " + expectedFields[i] + " in message: " + ex.getMessage());
        }
    }

    @Test
    void rejectsInvalidTimestampTypesAndUnparseableStrings() throws Exception {
        Path booleanTs = temporaryDirectory.resolve("bool-ts.json");
        Files.writeString(booleanTs,
                "[{\"id\":1,\"timestamp\":true,\"latitude\":0,\"longitude\":0,\"altitude\":0}]");
        IllegalArgumentException boolEx = assertThrows(
                IllegalArgumentException.class,
                () -> new PlotJsonReader().read(booleanTs));
        assertTrue(boolEx.getMessage().contains("ISO-8601 text or Unix seconds"));

        Path badIso = temporaryDirectory.resolve("bad-iso.json");
        Files.writeString(badIso,
                "[{\"id\":1,\"timestamp\":\"not-a-date\",\"latitude\":0,\"longitude\":0,\"altitude\":0}]");
        IllegalArgumentException isoEx = assertThrows(
                IllegalArgumentException.class,
                () -> new PlotJsonReader().read(badIso));
        assertTrue(isoEx.getMessage().contains("array index 0"));
    }
}

package org.trajectory.radar.io;

import org.trajectory.radar.domain.Plot;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;

import java.io.IOException;
import java.nio.file.Path;
import java.time.Instant;
import java.time.OffsetDateTime;
import java.time.format.DateTimeParseException;
import java.util.ArrayList;
import java.util.List;

/** Parses the input file and normalizes ISO-8601 or numeric Unix-second timestamps. */
public final class PlotJsonReader {
    private static final double NANOS_PER_SECOND = 1_000_000_000.0;
    private static final int FIRST_ROW_INDEX = 0;

    private final ObjectMapper mapper;
    public PlotJsonReader() {
        this(new ObjectMapper());
    }

    public PlotJsonReader(ObjectMapper mapper) {
        this.mapper = mapper;
    }

    public List<Plot> read(Path path) throws IOException {
        JsonNode root = mapper.readTree(path.toFile());
        if (root == null || !root.isArray()) {
            throw new IllegalArgumentException("Input JSON must be an array of plots");
        }
        List<Plot> plots = new ArrayList<>();
        int index = FIRST_ROW_INDEX;
        for (JsonNode row : root) {
            try {
                long id = required(row, "id").longValue();
                JsonNode timestampNode = required(row, "timestamp");
                String timestamp;
                Instant time;
                if (timestampNode.isNumber()) {
                    double epoch = timestampNode.doubleValue();
                    if (!Double.isFinite(epoch)) {
                        throw new IllegalArgumentException("timestamp must be finite");
                    }
                    long seconds = (long) Math.floor(epoch);
                    long nanos = Math.round((epoch - seconds) * NANOS_PER_SECOND);
                    time = Instant.ofEpochSecond(seconds, nanos);
                    timestamp = timestampNode.asText();
                } else if (timestampNode.isTextual()) {
                    timestamp = timestampNode.textValue();
                    time = parseInstant(timestamp);
                } else {
                    throw new IllegalArgumentException("timestamp must be ISO-8601 text or Unix seconds");
                }
                plots.add(new Plot(id, timestamp, time,
                        required(row, "latitude").doubleValue(),
                        required(row, "longitude").doubleValue(),
                        required(row, "altitude").doubleValue()));
            } catch (RuntimeException ex) {
                throw new IllegalArgumentException("Invalid plot at array index " + index + ": " + ex.getMessage(), ex);
            }
            index++;
        }
        return plots;
    }

    private static JsonNode required(JsonNode row, String name) {
        if (row == null || !row.isObject() || row.get(name) == null || row.get(name).isNull()) {
            throw new IllegalArgumentException("missing required field '" + name + "'");
        }
        return row.get(name);
    }

    private static Instant parseInstant(String text) {
        try {
            return Instant.parse(text);
        } catch (DateTimeParseException ignored) {
            return OffsetDateTime.parse(text).toInstant();
        }
    }
}

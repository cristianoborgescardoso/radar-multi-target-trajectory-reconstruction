package org.trajectory.radar.io;

import org.trajectory.radar.domain.TrackPrediction;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

/** Writes the latest prediction snapshot ({@code <stem>_predictions.json}, indent 2). */
public final class PredictionsWriter {
    private final ObjectMapper mapper;

    public PredictionsWriter() {
        mapper = new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);
    }

    public void write(Path path, List<TrackPrediction> predictions) throws IOException {
        mapper.writeValue(path.toFile(), predictions);
    }
}

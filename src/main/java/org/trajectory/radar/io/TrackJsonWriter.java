package org.trajectory.radar.io;

import org.trajectory.radar.domain.ReconstructedTrack;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;

import java.io.IOException;
import java.nio.file.Path;
import java.util.List;

/** Writes the required machine-readable tracks.json schema. */
public final class TrackJsonWriter {
    private final ObjectMapper mapper;

    public TrackJsonWriter() {
        mapper = new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);
    }

    public void write(Path path, List<ReconstructedTrack> tracks) throws IOException {
        mapper.writeValue(path.toFile(), tracks);
    }
}

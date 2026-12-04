package org.trajectory.radar.io;

import org.trajectory.radar.domain.ReconstructedTrack;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;

/**
 * Per-track export mirroring the Python
 * {@code tracker.py::export_track_folders}: one folder per confirmed track
 * containing {@code <Tn>_<track>.json} (indent 2) and
 * {@code <Tn>_points.csv} (point columns, no index).
 */
public final class TrackFolderExporter {
    private final ObjectMapper mapper;
    private final TrackCsvWriter csvWriter = new TrackCsvWriter();

    public TrackFolderExporter() {
        mapper = new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);
    }

    public void export(List<ReconstructedTrack> tracks, Path baseFolder) throws IOException {
        Files.createDirectories(baseFolder);
        for (ReconstructedTrack track : tracks) {
            String tid = track.getTrackId();
            Path trackDir = baseFolder.resolve(tid);
            Files.createDirectories(trackDir);
            mapper.writeValue(trackDir.resolve(tid + "_track.json").toFile(), track);
            csvWriter.writePoints(trackDir.resolve(tid + "_points.csv"), track);
        }
    }
}

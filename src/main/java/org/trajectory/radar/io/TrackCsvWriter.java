package org.trajectory.radar.io;

import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPoint;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

/**
 * CSV exporters mirroring the Python source of truth
 * ({@code tracker.py::export_tracks_csv} for the flat file and the per-track
 * {@code Tn_points.csv} of {@code export_track_folders}): identical columns and
 * order, nulls exported as empty cells.
 */
public final class TrackCsvWriter {
    private static final List<String> FLAT_COLUMNS = List.of(
            "track_id", "track_confidence", "track_certainty",
            "average_speed_mps", "average_heading_deg",
            "plot_id", "timestamp", "latitude", "longitude", "altitude",
            "raw_latitude", "raw_longitude", "raw_altitude",
            "speed_mps", "heading_deg", "confidence", "certainty");

    private static final List<String> POINT_COLUMNS = List.of(
            "plot_id", "timestamp", "latitude", "longitude", "altitude",
            "raw_latitude", "raw_longitude", "raw_altitude",
            "speed_mps", "heading_deg", "confidence", "certainty");

    /** Writes the flat {@code <stem>.csv} with all confirmed tracks' points. */
    public void write(Path path, List<ReconstructedTrack> tracks) throws IOException {
        List<String> lines = new ArrayList<>();
        lines.add(String.join(",", FLAT_COLUMNS));
        for (ReconstructedTrack track : tracks) {
            for (TrackPoint point : track.getPoints()) {
                lines.add(String.join(",", flatValues(track, point)));
            }
        }
        Files.write(path, lines, StandardCharsets.UTF_8);
    }

    /** Writes the per-track {@code Tn_points.csv} (point columns only). */
    public void writePoints(Path path, ReconstructedTrack track) throws IOException {
        List<String> lines = new ArrayList<>();
        lines.add(String.join(",", POINT_COLUMNS));
        for (TrackPoint point : track.getPoints()) {
            lines.add(String.join(",", pointValues(point)));
        }
        Files.write(path, lines, StandardCharsets.UTF_8);
    }

    private static List<String> flatValues(ReconstructedTrack track, TrackPoint point) {
        List<String> values = new ArrayList<>();
        values.add(track.getTrackId());
        values.add(number(track.getConfidence()));
        values.add(number(track.getCertainty()));
        values.add(number(track.getAverageSpeedMps()));
        values.add(numberOrNull(track.getAverageHeadingDeg()));
        values.addAll(pointValues(point));
        return values;
    }

    private static List<String> pointValues(TrackPoint point) {
        List<String> values = new ArrayList<>();
        values.add(Long.toString(point.getPlotId()));
        values.add(escape(point.getTimestamp()));
        values.add(number(point.getLatitude()));
        values.add(number(point.getLongitude()));
        values.add(number(point.getAltitude()));
        values.add(number(point.getRawLatitude()));
        values.add(number(point.getRawLongitude()));
        values.add(number(point.getRawAltitude()));
        values.add(numberOrNull(point.getSpeedMps()));
        values.add(numberOrNull(point.getHeadingDeg()));
        values.add(number(point.getConfidence()));
        values.add(number(point.getCertainty()));
        return values;
    }

    private static String number(double value) {
        return Double.toString(value);
    }

    private static String numberOrNull(Double value) {
        return value == null ? "" : Double.toString(value);
    }

    /** Minimal CSV quoting (only when the value needs it), as pandas does. */
    private static String escape(String value) {
        if (value == null) {
            return "";
        }
        if (value.contains(",") || value.contains("\"")
                || value.contains("\n") || value.contains("\r")) {
            return "\"" + value.replace("\"", "\"\"") + "\"";
        }
        return value;
    }
}

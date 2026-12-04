package org.trajectory.radar.domain;

import java.util.List;

/** One captured frame of the prediction history at a batch boundary. */
public final class PredictionHistoryFrame {
    private final double timestamp;
    private final List<PredictionHistoryTrack> tracks;

    public PredictionHistoryFrame(double timestamp, List<PredictionHistoryTrack> tracks) {
        this.timestamp = timestamp;
        this.tracks = tracks;
    }

    public double getTimestamp() {
        return timestamp;
    }

    public List<PredictionHistoryTrack> getTracks() {
        return tracks;
    }
}

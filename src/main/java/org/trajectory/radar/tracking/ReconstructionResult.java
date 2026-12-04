package org.trajectory.radar.tracking;

import org.trajectory.radar.domain.Plot;
import org.trajectory.radar.domain.PredictionHistoryFrame;
import org.trajectory.radar.domain.ReconstructedTrack;
import org.trajectory.radar.domain.TrackPrediction;

import java.util.Collections;
import java.util.List;

/**
 * End-to-end reconstruction result, mirroring the Python
 * {@code MultiTargetTracker.reconstruct} return contract:
 * {@code (output_tracks, confirmed, rejected, plots)} plus the latest
 * prediction snapshot and the optional prediction history.
 */
public final class ReconstructionResult {
    private final List<RadarTrack3D> confirmed;
    private final List<RadarTrack3D> rejected;
    private final List<Plot> plots;
    private final List<TrackPrediction> predictions;
    private final List<PredictionHistoryFrame> predictionHistory;
    private final List<ReconstructedTrack> outputTracks;

    public ReconstructionResult(
            List<RadarTrack3D> confirmed,
            List<RadarTrack3D> rejected,
            List<Plot> plots,
            List<TrackPrediction> predictions,
            List<PredictionHistoryFrame> predictionHistory,
            List<ReconstructedTrack> outputTracks) {
        this.confirmed = confirmed;
        this.rejected = rejected;
        this.plots = plots;
        this.predictions = predictions;
        this.predictionHistory = predictionHistory;
        this.outputTracks = outputTracks;
    }

    public static ReconstructionResult empty() {
        return new ReconstructionResult(
                Collections.emptyList(),
                Collections.emptyList(),
                Collections.emptyList(),
                Collections.emptyList(),
                Collections.emptyList(),
                Collections.emptyList());
    }

    public List<RadarTrack3D> getConfirmed() {
        return confirmed;
    }

    public List<RadarTrack3D> getRejected() {
        return rejected;
    }

    public List<Plot> getPlots() {
        return plots;
    }

    public List<TrackPrediction> getPredictions() {
        return predictions;
    }

    public List<PredictionHistoryFrame> getPredictionHistory() {
        return predictionHistory;
    }

    public List<ReconstructedTrack> getOutputTracks() {
        return outputTracks;
    }
}

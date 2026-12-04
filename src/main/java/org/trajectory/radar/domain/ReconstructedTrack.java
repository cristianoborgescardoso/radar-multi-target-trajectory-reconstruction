package org.trajectory.radar.domain;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.annotation.JsonPropertyOrder;

import java.util.List;

/**
 * A confirmed reconstructed track in the required output schema, mirroring the
 * Python track record of {@code tracker.py::_format_confirmed_track} (same keys,
 * same order): {@code track_id, confidence, certainty, plot_ids,
 * average_speed_mps, average_heading_deg, points}.
 */
@JsonPropertyOrder({
        "track_id", "confidence", "certainty", "plot_ids",
        "average_speed_mps", "average_heading_deg", "points"
})
public final class ReconstructedTrack {
    private final String trackId;
    private final double confidence;
    private final double certainty;
    private final List<Long> plotIds;
    private final double averageSpeedMps;
    private final Double averageHeadingDeg;
    private final List<TrackPoint> points;

    public ReconstructedTrack(
            String trackId,
            double confidence,
            double certainty,
            List<Long> plotIds,
            double averageSpeedMps,
            Double averageHeadingDeg,
            List<TrackPoint> points) {
        this.trackId = trackId;
        this.confidence = confidence;
        this.certainty = certainty;
        this.plotIds = plotIds;
        this.averageSpeedMps = averageSpeedMps;
        this.averageHeadingDeg = averageHeadingDeg;
        this.points = points;
    }

    @JsonProperty("track_id")
    public String getTrackId() {
        return trackId;
    }

    public double getConfidence() {
        return confidence;
    }

    public double getCertainty() {
        return certainty;
    }

    @JsonProperty("plot_ids")
    public List<Long> getPlotIds() {
        return plotIds;
    }

    @JsonProperty("average_speed_mps")
    public double getAverageSpeedMps() {
        return averageSpeedMps;
    }

    @JsonProperty("average_heading_deg")
    public Double getAverageHeadingDeg() {
        return averageHeadingDeg;
    }

    public List<TrackPoint> getPoints() {
        return points;
    }
}

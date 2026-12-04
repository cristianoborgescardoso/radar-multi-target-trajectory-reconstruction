package org.trajectory.radar.domain;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.annotation.JsonPropertyOrder;

import java.util.List;

/** Forecast snapshot for a single track at one batch boundary. */
@JsonPropertyOrder({
        "internal_track_id", "is_confirmed", "last_detection_timestamp",
        "as_of_timestamp", "horizon_s", "points"
})
public final class TrackPrediction {
    private final int internalTrackId;
    private final boolean isConfirmed;
    private final double lastDetectionTimestamp;
    private final double asOfTimestamp;
    private final double horizonS;
    private final List<PredictedPoint> points;

    public TrackPrediction(
            int internalTrackId,
            boolean isConfirmed,
            double lastDetectionTimestamp,
            double asOfTimestamp,
            double horizonS,
            List<PredictedPoint> points) {
        this.internalTrackId = internalTrackId;
        this.isConfirmed = isConfirmed;
        this.lastDetectionTimestamp = lastDetectionTimestamp;
        this.asOfTimestamp = asOfTimestamp;
        this.horizonS = horizonS;
        this.points = points;
    }

    @JsonProperty("internal_track_id")
    public int getInternalTrackId() {
        return internalTrackId;
    }

    @JsonProperty("is_confirmed")
    public boolean isConfirmed() {
        return isConfirmed;
    }

    @JsonProperty("last_detection_timestamp")
    public double getLastDetectionTimestamp() {
        return lastDetectionTimestamp;
    }

    @JsonProperty("as_of_timestamp")
    public double getAsOfTimestamp() {
        return asOfTimestamp;
    }

    @JsonProperty("horizon_s")
    public double getHorizonS() {
        return horizonS;
    }

    public List<PredictedPoint> getPoints() {
        return points;
    }
}

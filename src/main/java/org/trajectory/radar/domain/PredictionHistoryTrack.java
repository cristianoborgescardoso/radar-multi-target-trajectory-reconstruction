package org.trajectory.radar.domain;

import com.fasterxml.jackson.annotation.JsonProperty;

import java.util.List;

/** Per-track state captured in a prediction-history frame. */
public final class PredictionHistoryTrack {
    private final int internalTrackId;
    private final boolean isConfirmed;
    private final double lastT;
    private final double[] state;
    private String trackId;

    public PredictionHistoryTrack(int internalTrackId, boolean isConfirmed, double lastT, double[] state) {
        this.internalTrackId = internalTrackId;
        this.isConfirmed = isConfirmed;
        this.lastT = lastT;
        this.state = state;
    }

    @JsonProperty("internal_track_id")
    public int getInternalTrackId() {
        return internalTrackId;
    }

    @JsonProperty("is_confirmed")
    public boolean isConfirmed() {
        return isConfirmed;
    }

    @JsonProperty("last_t")
    public double getLastT() {
        return lastT;
    }

    public double[] getState() {
        return state;
    }

    @JsonProperty("track_id")
    public String getTrackId() {
        return trackId;
    }

    public void setTrackId(String trackId) {
        this.trackId = trackId;
    }
}

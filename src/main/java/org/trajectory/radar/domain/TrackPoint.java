package org.trajectory.radar.domain;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.annotation.JsonPropertyOrder;

/**
 * Output point mirroring the Python point record of
 * {@code tracker.py::_format_confirmed_track}: final coordinates (RTS-smoothed
 * for the {@code *_kalman_rts} pipelines, raw otherwise), the raw
 * measurement, the motion estimates and the association quality
 * (confidence/certainty).
 */
@JsonPropertyOrder({
        "plot_id", "timestamp", "latitude", "longitude", "altitude",
        "raw_latitude", "raw_longitude", "raw_altitude",
        "speed_mps", "heading_deg", "confidence", "certainty"
})
public final class TrackPoint {
    private final long plotId;
    private final String timestamp;
    private final double latitude;
    private final double longitude;
    private final double altitude;
    private final double rawLatitude;
    private final double rawLongitude;
    private final double rawAltitude;
    private final Double speedMps;
    private final Double headingDeg;
    private final double confidence;
    private final double certainty;

    public TrackPoint(
            Plot plot,
            double latitude,
            double longitude,
            double altitude,
            Double speedMps,
            Double headingDeg,
            double confidence,
            double certainty) {
        this.plotId = plot.getId();
        this.timestamp = plot.getTimestamp();
        this.latitude = latitude;
        this.longitude = longitude;
        this.altitude = altitude;
        this.rawLatitude = plot.getLatitude();
        this.rawLongitude = plot.getLongitude();
        this.rawAltitude = plot.getAltitude();
        this.speedMps = speedMps;
        this.headingDeg = headingDeg;
        this.confidence = confidence;
        this.certainty = certainty;
    }

    @JsonProperty("plot_id")
    public long getPlotId() {
        return plotId;
    }

    public String getTimestamp() {
        return timestamp;
    }

    public double getLatitude() {
        return latitude;
    }

    public double getLongitude() {
        return longitude;
    }

    public double getAltitude() {
        return altitude;
    }

    @JsonProperty("raw_latitude")
    public double getRawLatitude() {
        return rawLatitude;
    }

    @JsonProperty("raw_longitude")
    public double getRawLongitude() {
        return rawLongitude;
    }

    @JsonProperty("raw_altitude")
    public double getRawAltitude() {
        return rawAltitude;
    }

    @JsonProperty("speed_mps")
    public Double getSpeedMps() {
        return speedMps;
    }

    @JsonProperty("heading_deg")
    public Double getHeadingDeg() {
        return headingDeg;
    }

    public double getConfidence() {
        return confidence;
    }

    public double getCertainty() {
        return certainty;
    }
}

package org.trajectory.radar.domain;

import java.time.Instant;

/** Immutable input measurement, retaining the source timestamp representation. */
public final class Plot {
    private final long id;
    private final String timestamp;
    private final Instant time;
    private final double latitude;
    private final double longitude;
    private final double altitude;
    private double east;
    private double north;
    private double up;

    // Mutable output annotations (mirror the Python plot-dict side effects).
    private String trackId;
    private Double speedMps;
    private Double headingDeg;
    private Double confidence;
    private Double certainty;

    public Plot(long id, String timestamp, Instant time, double latitude, double longitude, double altitude) {
        this.id = id;
        this.timestamp = timestamp;
        this.time = time;
        this.latitude = latitude;
        this.longitude = longitude;
        this.altitude = altitude;
    }

    public long getId() {
        return id;
    }

    public String getTimestamp() {
        return timestamp;
    }

    public Instant getTime() {
        return time;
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

    public double getEast() {
        return east;
    }

    public double getNorth() {
        return north;
    }

    public double getUp() {
        return up;
    }

    public void setEnu(double east, double north, double up) {
        this.east = east;
        this.north = north;
        this.up = up;
    }

    public String getTrackId() {
        return trackId;
    }

    public void setTrackId(String trackId) {
        this.trackId = trackId;
    }

    public Double getSpeedMps() {
        return speedMps;
    }

    public void setSpeedMps(Double speedMps) {
        this.speedMps = speedMps;
    }

    public Double getHeadingDeg() {
        return headingDeg;
    }

    public void setHeadingDeg(Double headingDeg) {
        this.headingDeg = headingDeg;
    }

    public Double getConfidence() {
        return confidence;
    }

    public void setConfidence(Double confidence) {
        this.confidence = confidence;
    }

    public Double getCertainty() {
        return certainty;
    }

    public void setCertainty(Double certainty) {
        this.certainty = certainty;
    }
}

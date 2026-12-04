package org.trajectory.radar.domain;

import com.fasterxml.jackson.annotation.JsonProperty;
import com.fasterxml.jackson.annotation.JsonPropertyOrder;

import java.util.Arrays;

/** One forecast point in ENU meters, optionally with geodetic coordinates. */
@JsonPropertyOrder({
        "timestamp", "offset_s", "x", "y", "z", "vx", "vy", "vz",
        "position_covariance_enu_m2", "latitude", "longitude", "altitude"
})
public final class PredictedPoint {
    private final double timestamp;
    private final double offsetS;
    private final double x;
    private final double y;
    private final double z;
    private final double vx;
    private final double vy;
    private final double vz;
    private final double[][] positionCovarianceEnuM2;
    private final double latitude;
    private final double longitude;
    private final double altitude;

    public PredictedPoint(
            double timestamp,
            double offsetS,
            double x,
            double y,
            double z,
            double vx,
            double vy,
            double vz,
            double[][] positionCovarianceEnuM2,
            double latitude,
            double longitude,
            double altitude) {
        this.timestamp = timestamp;
        this.offsetS = offsetS;
        this.x = x;
        this.y = y;
        this.z = z;
        this.vx = vx;
        this.vy = vy;
        this.vz = vz;
        this.positionCovarianceEnuM2 = positionCovarianceEnuM2;
        this.latitude = latitude;
        this.longitude = longitude;
        this.altitude = altitude;
    }

    public double getTimestamp() {
        return timestamp;
    }

    @JsonProperty("offset_s")
    public double getOffsetS() {
        return offsetS;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getZ() {
        return z;
    }

    public double getVx() {
        return vx;
    }

    public double getVy() {
        return vy;
    }

    public double getVz() {
        return vz;
    }

    @JsonProperty("position_covariance_enu_m2")
    public double[][] getPositionCovarianceEnuM2() {
        return positionCovarianceEnuM2;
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

    @Override
    public String toString() {
        return "PredictedPoint{timestamp=" + timestamp + ", x=" + x + ", y=" + y + ", z=" + z
                + ", cov=" + Arrays.deepToString(positionCovarianceEnuM2) + "}";
    }
}

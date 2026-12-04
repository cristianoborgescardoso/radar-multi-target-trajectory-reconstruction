package org.trajectory.radar.geography;

/** Geodetic reference origin (WGS-84) of a local east-north-up frame. */
public final class EnuOrigin {
    private final double latitudeDegrees;
    private final double longitudeDegrees;
    private final double altitudeMeters;

    public EnuOrigin(double latitudeDegrees, double longitudeDegrees, double altitudeMeters) {
        this.latitudeDegrees = latitudeDegrees;
        this.longitudeDegrees = longitudeDegrees;
        this.altitudeMeters = altitudeMeters;
    }

    public double getLatitudeDegrees() {
        return latitudeDegrees;
    }

    public double getLongitudeDegrees() {
        return longitudeDegrees;
    }

    public double getAltitudeMeters() {
        return altitudeMeters;
    }
}

package org.trajectory.radar.config;

/** Raised when an explicitly requested properties file does not exist. */
public class PropertiesFileNotFoundException extends RuntimeException {
    public PropertiesFileNotFoundException(String path) {
        super("Properties file not found: " + path);
    }
}

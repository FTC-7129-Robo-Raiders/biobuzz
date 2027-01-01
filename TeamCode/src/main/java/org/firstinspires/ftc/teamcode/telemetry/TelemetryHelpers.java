package org.firstinspires.ftc.teamcode.telemetry;

import java.util.Locale;

public class TelemetryHelpers {
    private static final Locale locale = Locale.US;

    /**
     * Get a number represented as colored HTML. If the number is less than the threshold,
     * color it green. If it is above the threshold color it white
     */
    public static String getThresholdComparedNumber(double value, double threshold) {
        // Green for success
        String color = Math.abs(value) < Math.abs(threshold) ? "#00A854" : "white";
        return String.format(locale, "<font color='%s'>%.4f</font>", color, value);
    }
}

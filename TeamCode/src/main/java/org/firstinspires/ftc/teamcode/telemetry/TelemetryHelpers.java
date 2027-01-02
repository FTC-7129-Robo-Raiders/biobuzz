package org.firstinspires.ftc.teamcode.telemetry;

import java.util.Locale;

public class TelemetryHelpers {
    private static final Locale locale = Locale.US;
    private static final String green = "#00A854";
    private static final String white = "white";

    /**
     * Get a number represented as colored HTML. If the number is less than the threshold,
     * color it green. If it is above the threshold color it white
     */
    public static String getThresholdComparedNumber(double value, double threshold) {
        String color = Math.abs(value) < Math.abs(threshold) ? green : white;
        return String.format(locale, "<font color='%s'>%.4f</font>", color, value);
    }

    /**
     * Get a value represented as colored HTML. If the value matches the desired value,
     * color it green. If does not match, color it white
     */
    public static String getTargetComparedString(Object value, Object desired) {
        String color = value.equals(desired) ? green : white;
        return String.format(locale, "<font color='%s'>%s</font>", color, value);
    }
}

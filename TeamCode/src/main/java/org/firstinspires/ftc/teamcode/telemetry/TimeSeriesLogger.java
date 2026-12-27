package org.firstinspires.ftc.teamcode.telemetry;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.apache.commons.lang3.ArrayUtils;
import org.firstinspires.ftc.robotcore.internal.files.DataLogger;

import java.io.IOException;
import java.util.Arrays;
import java.util.Map;

/**
 * This class is used to log a time series of telemetry out to a file.
 * This is useful for more in-depth analysis of telemetry data
 * over the course of an experiment, match, etc.
 */
public class TimeSeriesLogger {
    private final String[] fieldNames;
    // DataLogger used to record telemetry data to a file
    private final DataLogger dataLogger;
    private final ElapsedTime elapsedRuntime = new ElapsedTime();

    /**
     * Reset the run timer; this is often useful if you initialize a time-series logger, but also run other wait/init
     * methods before a run is officially started.
     */
    public void resetRunTimer() {
        this.elapsedRuntime.reset();
    }

    /**
     * Initialize a new time-series logger. This will create the
     * underlying file and add the header line to that file
     * @param filename The filename of the log file to create
     * @param fieldNames The name of all fields that will be logged.
     *                   One additional "runtimeInMillis" field will automatically
     *                   be prepended to record the timestamp of each set of measurements
     */
    public TimeSeriesLogger(String filename, String[] fieldNames) {
        this.fieldNames = fieldNames;
        try {
            this.dataLogger = new DataLogger(filename);
            String[] csvHeader = ArrayUtils.addFirst(fieldNames, "runtimeInMillis");
            dataLogger.addHeaderLine(csvHeader);
        } catch (IOException e) {
            String message = String.format("Failed to initialize the underlying data logger for the time-series logger. Filename: %s", filename);
            throw new RuntimeException(message, e);
        }
    }

    /**
     * Add telemetry data to the log file. This method automatically includes
     * the elapsed runtime (in milliseconds) in the log line
     * @param telemetryData The telemetry data to add. This should contain keys
     *                      matching the field names used by this time-series logger.
     */
    public void addTelemetryData(Map<String, Object> telemetryData) {
        Object[] dataLine = Arrays.stream(fieldNames).map(telemetryData::get).toArray();
        dataLine = ArrayUtils.addFirst(dataLine, elapsedRuntime.milliseconds());
        try {
            dataLogger.addDataLine(dataLine);
        } catch (IOException e) {
            throw new RuntimeException("Failed to send data to the time-series logger", e);
        }
    }

    /**
     * Close the time-series logger. This method only closes the data logger
     * if it has been started
     */
    public void close() {
        if (dataLogger != null) {
            dataLogger.close();
        }
    }
}

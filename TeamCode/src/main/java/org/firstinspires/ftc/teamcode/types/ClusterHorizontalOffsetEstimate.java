package org.firstinspires.ftc.teamcode.types;

/**
 * An estimate (using April tags) of how far away the camera is from the center
 * of an April tag cluster
 */
public class ClusterHorizontalOffsetEstimate {
    // + right, - left from camera axis
    public double lateralOffsetIn;
    // Forward distance to cluster plane
    public double averageDepthIn;
    // Angle to feed into heading P/PID
    public double txClusterDeg;
    // How many tags were used to calculate this estimate?
    public int tagsUsed;

    public ClusterHorizontalOffsetEstimate(double lateralOffsetIn, double averageDepthIn, double txClusterDeg, int tagsUsed) {
        this.lateralOffsetIn = lateralOffsetIn;
        this.averageDepthIn = averageDepthIn;
        this.txClusterDeg = txClusterDeg;
        this.tagsUsed = tagsUsed;
    }
}

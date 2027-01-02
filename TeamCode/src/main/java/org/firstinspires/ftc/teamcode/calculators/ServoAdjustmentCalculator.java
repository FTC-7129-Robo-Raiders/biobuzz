package org.firstinspires.ftc.teamcode.calculators;

/**
 * Given a target angle, figure out how to adjust a servo
 * to move towards that angle
 */
public class ServoAdjustmentCalculator {
    public static String noAdjustment = "No adjustment";

    /**
     * Determine which direction the servo should move to spin towards the target
     *
     * @param degreesToTarget How many degrees from the current location to the target
     * @param acceptableDegreesFromCenter How many degrees are considered close enough to the target
     *                                angle. This prevents infinitely adjusting on minute differences
     *                                between the servo and its target
     * @return A string representing how to move the servo to center on the target
     */
    public static String getServoMovementDirection(double degreesToTarget, double acceptableDegreesFromCenter, boolean positiveDegreesIndicatesTargetLeft) {
        if (Math.abs(degreesToTarget) < acceptableDegreesFromCenter) {
            return noAdjustment;
        }
        if (positiveDegreesIndicatesTargetLeft) {
            return degreesToTarget < 0 ? "Turn right" : "Turn left";
        }
        else {
            return degreesToTarget < 0 ? "Turn left" : "Turn right";
        }
    }
}

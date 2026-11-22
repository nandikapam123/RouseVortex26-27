package org.firstinspires.ftc.teamcode.subsystems;

/**
 * Where the turret aims: the center of the alliance's Hive.
 *
 * Written once for red. For blue, the red point is mirrored across the field.
 */
public class HiveTargets {

    public enum Alliance { RED, BLUE }

    /** How the blue half relates to the red half of the field (Pedro coords, 0-144). */
    public enum Mirror {
        ACROSS_X_CENTER,  // (x, y) -> (144 - x, y)        left/right mirror
        ACROSS_Y_CENTER,  // (x, y) -> (x, 144 - y)        top/bottom mirror
        ROTATE_180,       // (x, y) -> (144 - x, 144 - y)  point symmetry
        NONE              // blue uses the exact same coordinates
    }

    // ---- RED Hive center (inches, Pedro coordinates) ----
    // Halfway between the two red cells measured earlier (57.75, 89.75) and (57.75, 52.75).
    public static double RED_CENTER_X = 57.75, RED_CENTER_Y = 71.25;

    public static Mirror BLUE_MIRROR = Mirror.ACROSS_X_CENTER;   // VERIFY against your field
    public static double FIELD_SIZE = 144.0;

    /** @return {x, y} of the alliance's Hive center. */
    public double[] center(Alliance alliance) {
        double[] hive = {RED_CENTER_X, RED_CENTER_Y};
        return alliance == Alliance.BLUE ? mirror(hive) : hive;
    }

    /** Every mirror here is its own inverse, so the same function goes both directions. */
    private static double[] mirror(double[] p) {
        switch (BLUE_MIRROR) {
            case ACROSS_X_CENTER: return new double[]{FIELD_SIZE - p[0], p[1]};
            case ACROSS_Y_CENTER: return new double[]{p[0], FIELD_SIZE - p[1]};
            case ROTATE_180:      return new double[]{FIELD_SIZE - p[0], FIELD_SIZE - p[1]};
            default:              return new double[]{p[0], p[1]};
        }
    }
}
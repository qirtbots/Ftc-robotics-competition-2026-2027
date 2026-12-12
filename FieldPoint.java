
package org.firstinspires.ftc.teamcode;

public class FieldPoint {

    public final double x;
    public final double y;

    public FieldPoint(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public double distanceTo(FieldPoint other) {
        return Math.hypot(
                other.x - x,
                other.y - y
        );
    }
}

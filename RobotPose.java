
package org.firstinspires.ftc.teamcode;

public class RobotPose {

    public double x;
    public double y;
    public double heading;

    public RobotPose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    public FieldPoint getPosition() {
        return new FieldPoint(x, y);
    }
}

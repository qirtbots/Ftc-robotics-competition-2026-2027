package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class Parking {
    private final LinearOpMode opMode;
    private final Navigation navigation;
    public Parking(LinearOpMode opMode, Navigation navigation) { this.opMode = opMode; this.navigation = navigation; }

    public boolean regionCanFitRobot() {
        try {
            FieldRegion r = FieldGrid.getParkingRegion();
            return r.width >= AutonomousConfig.ROBOT_WIDTH_IN
                    && r.height >= AutonomousConfig.ROBOT_LENGTH_IN;
        } catch (IllegalArgumentException e) { return false; }
    }

    public boolean park() {
        if (!regionCanFitRobot() || !opMode.opModeIsActive()) return false;
        return navigation.driveToPoint(FieldGrid.getParkingCenter());
    }
}

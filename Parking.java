
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class Parking {

    private final LinearOpMode opMode;
    private final Navigation navigation;

    public Parking(
            LinearOpMode opMode,
            Navigation navigation) {

        this.opMode = opMode;
        this.navigation = navigation;
    }

    public boolean regionCanFitRobot() {

        FieldRegion region = FieldGrid.getParkingRegion();

        double robotWidth =
                AutonomousConfig.ROBOT_WIDTH_IN;

        double robotLength =
                AutonomousConfig.ROBOT_LENGTH_IN;

        if (robotWidth <= 0 || robotLength <= 0) {
            return false;
        }

        return region.width >= robotWidth
                && region.height >= robotLength;
    }

    public boolean park() {

        if (!regionCanFitRobot()) {

            opMode.telemetry.addLine(
                    "PARKING ERROR: invalid dimensions or region too small."
            );

            opMode.telemetry.update();

            return false;
        }

        FieldPoint target = FieldGrid.getParkingCenter();

        return navigation.driveToPoint(target);
    }
}

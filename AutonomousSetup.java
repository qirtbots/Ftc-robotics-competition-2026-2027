
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class AutonomousSetup {

    private final LinearOpMode opMode;

    private int cursorCol = 0;
    private int cursorRow = 0;

    // 0 = Start, 1 = HIVE, 2 = Parking
    private int selectionMode = 0;

    private boolean ready = false;

    private boolean lastUp;
    private boolean lastDown;
    private boolean lastLeft;
    private boolean lastRight;
    private boolean lastA;
    private boolean lastB;
    private boolean lastX;
    private boolean lastY;
    private boolean lastLB;
    private boolean lastRB;

    public AutonomousSetup(LinearOpMode opMode) {
        this.opMode = opMode;
    }

    public boolean run() {

        resetConfiguration();

        while (!opMode.isStarted() && !opMode.isStopRequested()) {

            readControls();

            display();

            opMode.idle();
        }

        return ready && !opMode.isStopRequested();
    }

    private void readControls() {

        boolean up = opMode.gamepad1.dpad_up;
        boolean down = opMode.gamepad1.dpad_down;
        boolean left = opMode.gamepad1.dpad_left;
        boolean right = opMode.gamepad1.dpad_right;

        boolean a = opMode.gamepad1.a;
        boolean b = opMode.gamepad1.b;
        boolean x = opMode.gamepad1.x;
        boolean y = opMode.gamepad1.y;

        boolean lb = opMode.gamepad1.left_bumper;
        boolean rb = opMode.gamepad1.right_bumper;

        if (up && !lastUp) {
            cursorRow = Math.min(cursorRow + 1, maxRow());
        }

        if (down && !lastDown) {
            cursorRow = Math.max(cursorRow - 1, 0);
        }

        if (left && !lastLeft) {
            cursorCol = Math.max(cursorCol - 1, 0);
        }

        if (right && !lastRight) {
            cursorCol = Math.min(cursorCol + 1, maxCol());
        }

        // A: Select the current rectangular region.
        if (a && !lastA) {
            selectRegion();
        }

        // B: Clear the currently selected region.
        if (b && !lastB) {
            clearRegion();
        }

        // X: Cycle between configuration sections.
        if (x && !lastX) {
            selectionMode = (selectionMode + 1) % 3;

            cursorCol = 0;
            cursorRow = 0;
        }

        // Y: Switch alliance.
        if (y && !lastY) {
            AutonomousConfig.ALLIANCE =
                    AutonomousConfig.ALLIANCE.equals("RED")
                            ? "BLUE" : "RED";
        }

        // Bumpers: Rotate starting heading by 90 degrees.
        if (lb && !lastLB) {
            AutonomousConfig.START_HEADING_DEG =
                    normalizeHeading(
                            AutonomousConfig.START_HEADING_DEG - 90
                    );
        }

        if (rb && !lastRB) {
            AutonomousConfig.START_HEADING_DEG =
                    normalizeHeading(
                            AutonomousConfig.START_HEADING_DEG + 90
                    );
        }

        lastUp = up;
        lastDown = down;
        lastLeft = left;
        lastRight = right;

        lastA = a;
        lastB = b;
        lastX = x;
        lastY = y;

        lastLB = lb;
        lastRB = rb;
    }

    private int maxCol() {
        return selectionMode == 1 ? 8 : 10;
    }

    private int maxRow() {
        return 10;
    }

    private void selectRegion() {

        int width = selectionMode == 1 ? 4 : 2;
        int height = 2;

        int[][] cells = new int[width * height][2];

        int index = 0;

        for (int row = cursorRow; row < cursorRow + height; row++) {
            for (int col = cursorCol; col < cursorCol + width; col++) {

                cells[index][0] = col;
                cells[index][1] = row;

                index++;
            }
        }

        if (overlapsOtherRegion(cells)) {
            return;
        }

        try {

            if (selectionMode == 0) {

                FieldRegion.fromCells(
                        "Starting tile", cells, 4, 2, 2
                );

                AutonomousConfig.START_CELLS = cells;

                FieldPoint center =
                        FieldGrid.getStartingRegion().getCenter();

                AutonomousConfig.START_X_IN = center.x;
                AutonomousConfig.START_Y_IN = center.y;

            } else if (selectionMode == 1) {

                try {
                    FieldRegion.fromCells("HIVE", cells, 8, 4, 2);
                } catch (IllegalArgumentException horizontalError) {
                    FieldRegion.fromCells("HIVE", cells, 8, 2, 4);
                }
                AutonomousConfig.HIVE_CELLS = cells;

            } else {

                FieldRegion.fromCells(
                        "Parking region", cells, 4, 2, 2
                );

                AutonomousConfig.PARK_CELLS = cells;
            }

        } catch (IllegalArgumentException e) {

            ready = false;
        }

        ready = configurationValid();
    }

    private void clearRegion() {

        if (selectionMode == 0) {
            AutonomousConfig.START_CELLS = new int[0][2];

        } else if (selectionMode == 1) {
            AutonomousConfig.HIVE_CELLS = new int[0][2];

        } else {
            AutonomousConfig.PARK_CELLS = new int[0][2];
        }

        ready = false;
    }

    private boolean overlapsOtherRegion(int[][] candidate) {
        int[][] first;
        int[][] second;
        if (selectionMode == 0) {
            first = AutonomousConfig.HIVE_CELLS;
            second = AutonomousConfig.PARK_CELLS;
        } else if (selectionMode == 1) {
            first = AutonomousConfig.START_CELLS;
            second = AutonomousConfig.PARK_CELLS;
        } else {
            first = AutonomousConfig.START_CELLS;
            second = AutonomousConfig.HIVE_CELLS;
        }
        int[][][] regions = {first, second};
        for (int[][] region : regions) {
            if (region == null) continue;
            for (int[] a : candidate) {
                for (int[] b : region) {
                    if (b != null && b.length >= 2 && a[0] == b[0] && a[1] == b[1]) return true;
                }
            }
        }
        return false;
    }

    private boolean configurationValid() {

        try {

            FieldGrid.getStartingRegion();
            FieldGrid.getHiveRegion();
            FieldGrid.getParkingRegion();

            return true;

        } catch (IllegalArgumentException e) {
            return false;
        }
    }

    private void resetConfiguration() {

        AutonomousConfig.START_CELLS = new int[0][2];
        AutonomousConfig.PARK_CELLS = new int[0][2];
        AutonomousConfig.HIVE_CELLS = new int[0][2];

        AutonomousConfig.START_HEADING_DEG = 0.0;
        AutonomousConfig.START_X_IN = 0.0;
        AutonomousConfig.START_Y_IN = 0.0;

        AutonomousConfig.ALLIANCE = "RED";

        ready = false;
    }

    private double normalizeHeading(double heading) {

        heading %= 360;

        if (heading < 0) {
            heading += 360;
        }

        return heading;
    }

    private String getModeName() {

        if (selectionMode == 0) return "STARTING AREA (2 x 2)";

        if (selectionMode == 1) return "HIVE AREA (4 x 2)";

        return "PARKING AREA (2 x 2)";
    }

    private void display() {

        StringBuilder grid = new StringBuilder();

        for (int row = 11; row >= 0; row--) {

            for (int col = 0; col < 12; col++) {

                char symbol = '.';

                if (contains(
                        AutonomousConfig.START_CELLS, col, row)) {
                    symbol = 'S';
                }

                if (contains(
                        AutonomousConfig.HIVE_CELLS, col, row)) {
                    symbol = 'H';
                }

                if (contains(
                        AutonomousConfig.PARK_CELLS, col, row)) {
                    symbol = 'P';
                }

                if (cursorCol == col && cursorRow == row) {
                    symbol = 'X';
                }

                grid.append(symbol).append(' ');
            }

            grid.append('\n');
        }

        opMode.telemetry.addLine("===== BIOBUZZ AUTO SETUP =====");

        opMode.telemetry.addData(
                "Alliance", AutonomousConfig.ALLIANCE
        );

        opMode.telemetry.addData(
                "Selection", getModeName()
        );

        opMode.telemetry.addData(
                "Cursor", "%d, %d", cursorCol, cursorRow
        );

        opMode.telemetry.addData(
                "Starting heading",
                "%.0f degrees",
                AutonomousConfig.START_HEADING_DEG
        );

        opMode.telemetry.addLine("");
        opMode.telemetry.addData("Grid", grid.toString());

        opMode.telemetry.addLine(
                "D-pad: Move cursor | A: Select"
        );

        opMode.telemetry.addLine(
                "X: Change region | B: Clear region"
        );

        opMode.telemetry.addLine(
                "Y: Change alliance"
        );

        opMode.telemetry.addLine(
                "LB/RB: Rotate starting direction"
        );

        opMode.telemetry.addLine("");

        opMode.telemetry.addData(
                "Start selected",
                AutonomousConfig.START_CELLS.length == 4
        );

        opMode.telemetry.addData(
                "HIVE selected",
                AutonomousConfig.HIVE_CELLS.length == 8
        );

        opMode.telemetry.addData(
                "Parking selected",
                AutonomousConfig.PARK_CELLS.length == 4
        );

        opMode.telemetry.addData(
                "Configuration valid",
                configurationValid()
        );

        opMode.telemetry.addLine(
                "Press Driver Station START when ready."
        );

        opMode.telemetry.update();
    }

    private boolean contains(int[][] cells, int col, int row) {

        if (cells == null) return false;

        for (int[] cell : cells) {

            if (cell[0] == col && cell[1] == row) {
                return true;
            }
        }

        return false;
    }
}


package org.firstinspires.ftc.teamcode;

public final class FieldGrid {

    private FieldGrid() {}

    public static double cellSizeInches() {
        return AutonomousConfig.CELL_SIZE_IN;
    }

    // Compatibility method used by older classes.
    public static double getCellSize() {
        return cellSizeInches();
    }

    public static FieldPoint cellCenter(int col, int row) {

        checkCell(col, row);

        double size = cellSizeInches();

        return new FieldPoint(
                (col + 0.5) * size,
                (row + 0.5) * size
        );
    }

    public static FieldPoint cellBoundary(int col, int row) {

        if (col < 0 || col > 12 || row < 0 || row > 12) {
            throw new IllegalArgumentException(
                    "Grid boundary must be between 0 and 12."
            );
        }

        double size = cellSizeInches();

        return new FieldPoint(
                col * size,
                row * size
        );
    }

    public static FieldRegion getStartingRegion() {
        return FieldRegion.fromCells(
                "Starting tile",
                AutonomousConfig.START_CELLS,
                4,
                2,
                2
        );
    }

    public static FieldRegion getParkingRegion() {
        return FieldRegion.fromCells(
                "Parking region",
                AutonomousConfig.PARK_CELLS,
                4,
                2,
                2
        );
    }

    public static FieldRegion getHiveRegion() {

        try {
            return FieldRegion.fromCells(
                    "HIVE",
                    AutonomousConfig.HIVE_CELLS,
                    8,
                    4,
                    2
            );
        } catch (IllegalArgumentException horizontalError) {
            return FieldRegion.fromCells(
                    "HIVE",
                    AutonomousConfig.HIVE_CELLS,
                    8,
                    2,
                    4
            );
        }
    }

    public static FieldPoint getParkingCenter() {
        return getParkingRegion().getCenter();
    }

    private static void checkCell(int col, int row) {

        if (col < 0 || col >= 12 ||
                row < 0 || row >= 12) {

            throw new IllegalArgumentException(
                    "Grid cell must be between 0 and 11."
            );
        }
    }
}

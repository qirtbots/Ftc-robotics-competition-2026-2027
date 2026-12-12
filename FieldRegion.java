
package org.firstinspires.ftc.teamcode;

import java.util.HashSet;
import java.util.Set;

public class FieldRegion {

    public final String name;

    public final int minCol;
    public final int maxCol;
    public final int minRow;
    public final int maxRow;

    public final double minX;
    public final double maxX;
    public final double minY;
    public final double maxY;

    public final double centerX;
    public final double centerY;

    public final double width;
    public final double height;

    private FieldRegion(
            String name,
            int minCol,
            int maxCol,
            int minRow,
            int maxRow,
            double cellSize
    ) {

        this.name = name;

        this.minCol = minCol;
        this.maxCol = maxCol;
        this.minRow = minRow;
        this.maxRow = maxRow;

        minX = minCol * cellSize;
        maxX = (maxCol + 1) * cellSize;

        minY = minRow * cellSize;
        maxY = (maxRow + 1) * cellSize;

        centerX = (minX + maxX) / 2.0;
        centerY = (minY + maxY) / 2.0;

        width = maxX - minX;
        height = maxY - minY;
    }

    public static FieldRegion fromCells(
            String name,
            int[][] cells,
            int expectedCount,
            int expectedWidth,
            int expectedHeight
    ) {

        if (cells == null || cells.length != expectedCount) {
            throw new IllegalArgumentException(
                    name + " must contain exactly " + expectedCount + " cells."
            );
        }

        int minCol = 12;
        int maxCol = -1;
        int minRow = 12;
        int maxRow = -1;

        Set<String> uniqueCells = new HashSet<>();

        for (int[] cell : cells) {

            if (cell == null || cell.length != 2) {
                throw new IllegalArgumentException(
                        name + " contains an invalid coordinate."
                );
            }

            int col = cell[0];
            int row = cell[1];

            if (col < 0 || col >= 12 || row < 0 || row >= 12) {
                throw new IllegalArgumentException(
                        name + " contains a coordinate outside the field."
                );
            }

            if (!uniqueCells.add(col + "," + row)) {
                throw new IllegalArgumentException(
                        name + " contains a duplicate cell."
                );
            }

            minCol = Math.min(minCol, col);
            maxCol = Math.max(maxCol, col);
            minRow = Math.min(minRow, row);
            maxRow = Math.max(maxRow, row);
        }

        int regionWidth = maxCol - minCol + 1;
        int regionHeight = maxRow - minRow + 1;

        if (regionWidth != expectedWidth
                || regionHeight != expectedHeight) {

            throw new IllegalArgumentException(
                    name + " must form a " +
                            expectedWidth + " × " + expectedHeight +
                            " rectangle of mini-cells."
            );
        }

        if (regionWidth * regionHeight != expectedCount) {
            throw new IllegalArgumentException(
                    name + " does not form a complete rectangle."
            );
        }

        // Ensure every cell inside the rectangle was selected.
        for (int row = minRow; row <= maxRow; row++) {
            for (int col = minCol; col <= maxCol; col++) {

                if (!uniqueCells.contains(col + "," + row)) {
                    throw new IllegalArgumentException(
                            name + " has a missing cell."
                    );
                }
            }
        }

        double cellSize = AutonomousConfig.TILE_SIZE_IN / 2.0;

        return new FieldRegion(
                name,
                minCol,
                maxCol,
                minRow,
                maxRow,
                cellSize
        );
    }

    public FieldPoint getCenter() {
        return new FieldPoint(centerX, centerY);
    }

    public boolean containsPoint(double x, double y) {
        return x >= minX && x <= maxX
                && y >= minY && y <= maxY;
    }
}

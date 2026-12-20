package org.firstinspires.ftc.teamcode.opmodes.auto;

/**
 * Reusable BIOBUZZ field coordinate map.
 *
 * Coordinates are inches, viewed from the audience side: +X points to the blue
 * alliance wall, +Y points away from the audience, and (0, 0) is field center.
 * The official field is a 6 x 6 grid of nominal 24-inch tiles.
 *
 * To enter a mode's start X/Y/heading:
 * 1. Mark the center of the field (the crossing of the C/D and 3/4 tile seams).
 * 2. Measure from that mark to the center of the robot chassis. Enter the
 *    rightward distance as +X and the distance away from the audience as +Y;
 *    reverse the sign when the robot center is on the other side of an axis.
 * 3. Measure the robot's forward direction with a floor square or angle finder.
 *    Enter 0 degrees when forward points +X; positive angles turn counterclockwise
 *    toward +Y. Use the same field axes for Auto and TeleOp starting poses.
 * 4. Confirm the pose in Auto telemetry after INIT or TeleOp telemetry after START;
 *    compare it with the tape-measured position and correct the start values before aiming.
 */
public final class BioBuzzField {
    private BioBuzzField() { }

    public static final double FIELD_SIZE_INCHES = 144.0;
    public static final double FIELD_HALF_SIZE_INCHES = FIELD_SIZE_INCHES / 2.0;
    public static final double TILE_SIZE_INCHES = 24.0;
    public static final int TILE_COUNT = 6;
    public static final double HIVE_CENTER_SPACING_INCHES = 25.5;
    public static final double HIVE_CELL_CENTER_SPACING_INCHES = 18.8;
    public static final double HIVE_OPENING_BOTTOM_INCHES = 53.5;
    public static final double HIVE_OPENING_TOP_INCHES = 65.6;
    public static final double HIVE_OPENING_CENTER_INCHES =
            (HIVE_OPENING_BOTTOM_INCHES + HIVE_OPENING_TOP_INCHES) / 2.0;

    public enum Alliance {
        RED,
        BLUE
    }

    /** Shared places that can be selected by name in an autonomous mode. */
    public enum Location {
        START_POSE,
        FIELD_CENTER,
        HIVE_FRAME_CENTER,
        LOADING_ZONE,
        GARDEN,
        FLOWER_TOP_APPROACH,
        FLOWER_RIGHT_APPROACH,
        FLOWER_BOTTOM_APPROACH,
        FLOWER_LEFT_APPROACH,
        TILE_A1, TILE_A2, TILE_A3, TILE_A4, TILE_A5, TILE_A6,
        TILE_B1, TILE_B2, TILE_B3, TILE_B4, TILE_B5, TILE_B6,
        TILE_C1, TILE_C2, TILE_C3, TILE_C4, TILE_C5, TILE_C6,
        TILE_D1, TILE_D2, TILE_D3, TILE_D4, TILE_D5, TILE_D6,
        TILE_E1, TILE_E2, TILE_E3, TILE_E4, TILE_E5, TILE_E6,
        TILE_F1, TILE_F2, TILE_F3, TILE_F4, TILE_F5, TILE_F6
    }

    /** Immutable point in the field coordinate system. */
    public static final class Point {
        public final double xInches;
        public final double yInches;

        public Point(double xInches, double yInches) {
            this.xInches = xInches;
            this.yInches = yInches;
        }
    }

    public enum HiveCellSide {
        AUDIENCE,
        SCORING
    }

    public static final Point FIELD_CENTER = new Point(0.0, 0.0);
    /** The supporting frame is centered over tiles C3, C4, D3, and D4. */
    public static final Point HIVE_FRAME_CENTER = FIELD_CENTER;

    /**
     * Returns the center of a field tile. Columns are A-F from red to blue;
     * rows are 1-6 from the audience side toward the far side.
     */
    public static Point tileCenter(char column, int row) {
        char normalizedColumn = Character.toUpperCase(column);
        int columnIndex = normalizedColumn - 'A';
        if (columnIndex < 0 || columnIndex >= TILE_COUNT || row < 1 || row > TILE_COUNT) {
            throw new IllegalArgumentException("Tile must be A1 through F6.");
        }
        double x = -FIELD_HALF_SIZE_INCHES + (columnIndex + 0.5) * TILE_SIZE_INCHES;
        double y = -FIELD_HALF_SIZE_INCHES + (row - 0.5) * TILE_SIZE_INCHES;
        return new Point(x, y);
    }

    /**
     * Returns a named target. Loading Zone and Garden resolve to the selected
     * alliance's official field corner.
     */
    public static Point location(Location location, Alliance alliance) {
        String name = location.name();
        if (name.startsWith("TILE_")) {
            String tile = name.substring(5);
            return tileCenter(tile.charAt(0), tile.charAt(1) - '0');
        }
        switch (location) {
            case FIELD_CENTER:
            case HIVE_FRAME_CENTER:
                return FIELD_CENTER;
            case LOADING_ZONE:
                // The Loading Zones are 11 inches deep and centered on tiles A5/F2.
                return alliance == Alliance.RED
                        ? new Point(-FIELD_HALF_SIZE_INCHES + 5.5, tileCenter('A', 5).yInches)
                        : new Point(FIELD_HALF_SIZE_INCHES - 5.5, tileCenter('F', 2).yInches);
            case GARDEN:
                // Garden tape is in the A1/F6 corner, approximately 2 inches inside the wall.
                return alliance == Alliance.RED
                        ? new Point(tileCenter('A', 1).xInches, -FIELD_HALF_SIZE_INCHES + 1.0)
                        : new Point(tileCenter('F', 6).xInches, FIELD_HALF_SIZE_INCHES - 1.0);
            case FLOWER_TOP_APPROACH:
                return new Point(0.0, FIELD_HALF_SIZE_INCHES - 18.0);
            case FLOWER_RIGHT_APPROACH:
                return new Point(FIELD_HALF_SIZE_INCHES - 18.0, 0.0);
            case FLOWER_BOTTOM_APPROACH:
                return new Point(0.0, -FIELD_HALF_SIZE_INCHES + 18.0);
            case FLOWER_LEFT_APPROACH:
                return new Point(-FIELD_HALF_SIZE_INCHES + 18.0, 0.0);
            case START_POSE:
                throw new IllegalArgumentException("START_POSE requires a start point.");
            default:
                throw new IllegalArgumentException("Unsupported field location: " + location);
        }
    }

    public static Point location(Location location, Alliance alliance, Point startPose) {
        return location == Location.START_POSE ? startPose : location(location, alliance);
    }

    /** Approximate center of an upright HIVE CELL in the centered field frame. */
    public static Point hiveCellTarget(Alliance alliance, HiveCellSide side) {
        double hiveX = alliance == Alliance.RED
                ? -HIVE_CENTER_SPACING_INCHES / 2.0
                : HIVE_CENTER_SPACING_INCHES / 2.0;
        double cellY = side == HiveCellSide.AUDIENCE
                ? -HIVE_CELL_CENTER_SPACING_INCHES / 2.0
                : HIVE_CELL_CENTER_SPACING_INCHES / 2.0;
        return new Point(hiveX, cellY);
    }

    /** AprilTag IDs used on the four sides of each Hive, ordered left to right. */
    public static int[] hiveAprilTagIds(Alliance alliance, boolean audienceSide) {
        if (alliance == Alliance.RED) {
            return audienceSide
                    ? new int[]{34, 35, 36, 37}
                    : new int[]{33, 32, 31, 30};
        }
        return audienceSide
                ? new int[]{38, 39, 40, 41}
                : new int[]{45, 44, 43, 42};
    }

    /** Positive X faces red-to-blue, negative X faces blue-to-red. */
    public static double headingTowardCenterRadians(Alliance alliance) {
        return alliance == Alliance.RED ? 0.0 : Math.PI;
    }

    public static boolean isInsideField(Point point) {
        return Double.isFinite(point.xInches) && Double.isFinite(point.yInches)
                && Math.abs(point.xInches) <= FIELD_HALF_SIZE_INCHES
                && Math.abs(point.yInches) <= FIELD_HALF_SIZE_INCHES;
    }
}

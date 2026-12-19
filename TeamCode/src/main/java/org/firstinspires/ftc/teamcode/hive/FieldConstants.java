package org.firstinspires.ftc.teamcode.hive;

/** Sources and frame evidence are in TeamCode/HIVE_FOLLOW.md. All distances are inches. */
public final class FieldConstants {
    private FieldConstants() {}
    public static final double FIELD_SIZE_IN = 144;
    public static final double HIVE_PIVOT_HEIGHT_IN = 43.95;
    public static final double TIP_ANGLE_DEG = 30;
    public static final double UP_CELL_OFFSET_Y_IN = 16.483;
    public static final int[] RED_FAR_TAG_IDS = {33, 32, 31, 30};
    public static final int[] RED_AUDIENCE_TAG_IDS = {34, 35, 36, 37};
    public static final int[] BLUE_AUDIENCE_TAG_IDS = {38, 39, 40, 41};
    public static final int[] BLUE_FAR_TAG_IDS = {45, 44, 43, 42};

    public static double hiveX(Alliance alliance) { return alliance == Alliance.RED ? 59.25 : 84.75; }
    public static double cellY(HiveCellDetector.Cell cell) {
        if (cell == HiveCellDetector.Cell.UNKNOWN) throw new IllegalArgumentException("Unknown cell");
        return 72 + (cell == HiveCellDetector.Cell.FAR ? 1 : -1) * UP_CELL_OFFSET_Y_IN;
    }

    /** Identity is supported by both red shooting starts and the red loading-zone endpoint. */
    public static Point sigmazToPedro(double x, double y) { return new Point(x, y); }

    public static final class Point {
        public final double x, y;
        public Point(double x, double y) { this.x = x; this.y = y; }
        public double distance(Point other) { return Math.hypot(x - other.x, y - other.y); }
        public boolean finite() { return Double.isFinite(x) && Double.isFinite(y); }
        @Override public String toString() { return String.format("(%.1f, %.1f)", x, y); }
    }
}

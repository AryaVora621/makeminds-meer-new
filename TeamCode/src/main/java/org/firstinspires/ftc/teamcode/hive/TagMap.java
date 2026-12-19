package org.firstinspires.ftc.teamcode.hive;

/** Generated from MakEMinds_Sigmaz field_sim/data/field_model/field_constants.json,
 * commit 29f0410, apriltags. Inches in the Pedro frame; sticker placement is unverified. */
public final class TagMap {
    private TagMap() {}
    public static final double NORMAL_Z = -0.866;

    public static final class Entry {
        public final int id;
        public final Alliance alliance;
        public double normalY(HiveCellDetector.Cell up) {
            return up == HiveCellDetector.Cell.AUDIENCE ? -0.5 : 0.5;
        }
        public final double audienceX, audienceY, audienceZ, farX, farY, farZ;
        private Entry(int id, Alliance alliance, double ax, double ay, double az,
                      double fx, double fy, double fz) {
            this.id = id; this.alliance = alliance;
            audienceX = ax; audienceY = ay; audienceZ = az;
            farX = fx; farY = fy; farZ = fz;
        }
    }
    public static final java.util.List<Entry> TAGS = java.util.Collections.unmodifiableList(java.util.Arrays.asList(
        new Entry(30, Alliance.RED, 65.758, 83.608, 35.518, 65.758, 85.106, 49.787),
        new Entry(31, Alliance.RED, 62.008, 83.608, 35.518, 62.008, 85.106, 49.787),
        new Entry(32, Alliance.RED, 56.508, 83.608, 35.518, 56.508, 85.106, 49.787),
        new Entry(33, Alliance.RED, 52.758, 83.608, 35.518, 52.758, 85.106, 49.787),
        new Entry(34, Alliance.RED, 52.758, 58.894, 49.787, 52.758, 60.392, 35.518),
        new Entry(35, Alliance.RED, 56.508, 58.894, 49.787, 56.508, 60.392, 35.518),
        new Entry(36, Alliance.RED, 62.008, 58.894, 49.787, 62.008, 60.392, 35.518),
        new Entry(37, Alliance.RED, 65.758, 58.894, 49.787, 65.758, 60.392, 35.518),
        new Entry(38, Alliance.BLUE, 78.258, 58.894, 49.787, 78.258, 60.392, 35.518),
        new Entry(39, Alliance.BLUE, 82.008, 58.894, 49.787, 82.008, 60.392, 35.518),
        new Entry(40, Alliance.BLUE, 87.508, 58.894, 49.787, 87.508, 60.392, 35.518),
        new Entry(41, Alliance.BLUE, 91.258, 58.894, 49.787, 91.258, 60.392, 35.518),
        new Entry(42, Alliance.BLUE, 91.258, 83.608, 35.518, 91.258, 85.106, 49.787),
        new Entry(43, Alliance.BLUE, 87.508, 83.608, 35.518, 87.508, 85.106, 49.787),
        new Entry(44, Alliance.BLUE, 82.008, 83.608, 35.518, 82.008, 85.106, 49.787),
        new Entry(45, Alliance.BLUE, 78.258, 83.608, 35.518, 78.258, 85.106, 49.787)
    ));
}

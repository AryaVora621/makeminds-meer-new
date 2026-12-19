package org.firstinspires.ftc.teamcode.hive;

import java.util.*;
import org.junit.Test;
import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

public class TagPoseTest {
    private List<TagAngles.Observation> project(Alliance a, Cell c, Point robot, double h) {
        List<TagAngles.Observation> result = new ArrayList<>();
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        for (TagMap.Entry e : TagMap.TAGS) if (e.alliance == a) {
            double dx = (c == Cell.AUDIENCE ? e.audienceX : e.farX)-robot.x;
            double dy = (c == Cell.AUDIENCE ? e.audienceY : e.farY)-robot.y;
            double f = dx*Math.cos(h)+dy*Math.sin(h)-RobotGeometry.cameraForwardIn();
            double l = -dx*Math.sin(h)+dy*Math.cos(h)-RobotGeometry.cameraLeftIn();
            double z = (c == Cell.AUDIENCE ? e.audienceZ : e.farZ)-HiveCellDetector.CAMERA_HEIGHT_IN;
            double depth = f*Math.cos(p)+z*Math.sin(p), up = z*Math.cos(p)-f*Math.sin(p);
            result.add(new TagAngles.Observation(e.id,Math.toDegrees(Math.atan2(-l,depth)),Math.toDegrees(Math.atan2(up,depth))));
        }
        return result;
    }
    private List<TagAngles.Observation> real() {
        return Arrays.asList(new TagAngles.Observation(36,.1,11.3),new TagAngles.Observation(33,-6.7,-8.4),
                new TagAngles.Observation(32,-3.9,-8.4),new TagAngles.Observation(30,3,-8.4));
    }
    @Test public void realFrameRecoversLostOdometryAndRequiresSixDistinctFrames() {
        TagAngles detector = new TagAngles(); Point wrong = new Point(9,97);
        for (int i=0;i<3;i++) detector.update(real(),Alliance.RED,wrong,Math.PI,i,i*.02);
        for (Cell c : new Cell[]{Cell.AUDIENCE,Cell.FAR}) {
            TagAngles.Hypothesis fit = TagAngles.solve(real(),Alliance.RED,c,wrong,Math.PI);
            System.out.println(c + ": " + fit.reason + " baseline " + fit.baseline);
        }
        assertNotNull(detector.status,detector.winner);
        assertEquals(Cell.AUDIENCE,detector.winner.cell);
        TagAngles.Hypothesis p = detector.winner;
        assertTrue(p.x>=59 && p.x<=65); assertTrue(p.y>=4 && p.y<=12);
        assertTrue(Math.toDegrees(p.heading)>=86 && Math.toDegrees(p.heading)<=94);
        assertTrue(p.pitchTrim>=.5 && p.pitchTrim<=1.75); assertTrue(p.rms<2);
        Relocalizer.Fix fix = Relocalizer.solve(p,9,97,Math.PI);
        assertTrue(fix.reason,fix.valid); assertTrue(fix.fullReset); assertEquals(p.heading,fix.heading,0);
        Relocalizer gate = new Relocalizer();
        for(int i=0;i<5;i++) {
            assertFalse(gate.ready(fix,i,Cell.AUDIENCE,0,0,true));
            assertFalse(gate.ready(fix,i,Cell.AUDIENCE,0,0,true));
        }
        assertTrue(gate.ready(fix,5,Cell.AUDIENCE,0,0,true));
        assertTrue(gate.status.contains("FULL RESET from tags"));
    }
    @Test public void roundTripsIndependentOfOdometryAndPreservesTrustedHeading() {
        boolean saved = TagAngles.PITCH_TRIM_ENABLED;
        double savedElevation = TagAngles.MAX_ELEVATION_DEG;
        try {
            TagAngles.PITCH_TRIM_ENABLED = false;
            // Pure maths round trip from poses that include close-up views; the close-range guard has its own test.
            TagAngles.MAX_ELEVATION_DEG = 90;
            for(Alliance a : Alliance.values()) for(Cell c : new Cell[]{Cell.AUDIENCE,Cell.FAR})
                for(double offset : new double[]{-.4,0,.4}) {
                    Point robot = new Point(a==Alliance.RED?62:82,c==Cell.AUDIENCE?8:136);
                    double h = (c==Cell.AUDIENCE?Math.PI/2:-Math.PI/2)+offset;
                    TagAngles.Hypothesis p = TagAngles.solve(project(a,c,robot,h),a,c,new Point(9,97),Math.PI);
                    assertTrue(p.reason,p.possible);
                    assertEquals(robot.x,p.x,1e-6); assertEquals(robot.y,p.y,1e-6); assertEquals(h,p.heading,1e-6);
                    assertEquals(0,p.rms,1e-6); assertEquals(0,p.pitchTrim,0);
                    Relocalizer.Fix fix = Relocalizer.solve(p,robot.x+2,robot.y-1,h+.05);
                    assertTrue(fix.reason,fix.valid); assertFalse(fix.fullReset); assertEquals(h+.05,fix.heading,0);
                    Relocalizer.Fix lostHeading = Relocalizer.solve(p,robot.x,robot.y,h+.5);
                    assertTrue(lostHeading.valid); assertTrue(lostHeading.fullReset);
                }
        } finally { TagAngles.MAX_ELEVATION_DEG = savedElevation; TagAngles.PITCH_TRIM_ENABLED = saved; }
    }
    @Test public void sameClusterCannotFullResetAndKeepsConfiguredPitch() {
        List<TagAngles.Observation> obs = project(Alliance.RED,Cell.AUDIENCE,new Point(62,8),Math.PI/2);
        obs.removeIf(o -> o.id != 32 && o.id != 33);
        TagAngles.Hypothesis p = TagAngles.solve(obs,Alliance.RED,Cell.AUDIENCE,new Point(9,97),Math.PI);
        assertTrue(p.reason,p.possible); assertEquals(0,p.pitchTrim,0); assertEquals(3.75,p.baseline,1e-6);
        assertFalse(Relocalizer.solve(p,9,97,Math.PI).valid);
    }
    @Test public void closeUpAndWrongHeightViewsAreRefused() {
        // The recorded frame, but with every tag 8 degrees higher in the picture: the robot would be right under
        // the hive, where the solve is not trusted for either cell.
        java.util.List<TagAngles.Observation> steep = java.util.Arrays.asList(
                new TagAngles.Observation(36, 0.1, 19.3), new TagAngles.Observation(33, -6.7, -0.4),
                new TagAngles.Observation(32, -3.9, -0.4), new TagAngles.Observation(30, 3.0, -0.4));
        for (HiveCellDetector.Cell c : new HiveCellDetector.Cell[]{HiveCellDetector.Cell.AUDIENCE, HiveCellDetector.Cell.FAR})
            assertFalse(TagAngles.solve(steep, Alliance.RED, c, new FieldConstants.Point(9, 97), Math.PI).possible);
        // One lowered cluster alone (tags 33, 32, 30 of the recorded frame): the spacing only fits the lowered height,
        // so the FAR-up reading of the same tags is refused instead of being a coin toss.
        java.util.List<TagAngles.Observation> lowOnly = java.util.Arrays.asList(
                new TagAngles.Observation(33, -6.7, -8.4), new TagAngles.Observation(32, -3.9, -8.4),
                new TagAngles.Observation(30, 3.0, -8.4));
        TagAngles.Hypothesis aud = TagAngles.solve(lowOnly, Alliance.RED, HiveCellDetector.Cell.AUDIENCE, new FieldConstants.Point(9, 97), Math.PI);
        TagAngles.Hypothesis far = TagAngles.solve(lowOnly, Alliance.RED, HiveCellDetector.Cell.FAR, new FieldConstants.Point(9, 97), Math.PI);
        assertTrue(aud.reason, aud.possible);
        assertFalse(far.reason, far.possible);
    }
    @Test public void sightingMustMatchTheHalfOfTheFieldTheRobotIsOn() {
        java.util.List<TagAngles.Observation> lowOnly = java.util.Arrays.asList(
                new TagAngles.Observation(33, -6.7, -8.4), new TagAngles.Observation(32, -3.9, -8.4),
                new TagAngles.Observation(30, 3.0, -8.4));
        // One cluster, robot known to be on the far half: an AUDIENCE reading is dropped, the latch does not move.
        TagAngles wrongSide = new TagAngles();
        for (int i = 0; i < 20; i++) wrongSide.update(lowOnly, Alliance.RED, new FieldConstants.Point(56, 130), -Math.PI / 2, i, i * 0.02);
        assertEquals(HiveCellDetector.Cell.UNKNOWN, wrongSide.latched());
        // Same tags with the robot on the audience half: accepted.
        TagAngles rightSide = new TagAngles();
        for (int i = 0; i < 20; i++) rightSide.update(lowOnly, Alliance.RED, new FieldConstants.Point(62, 8), Math.PI / 2, i, i * 0.02);
        assertEquals(HiveCellDetector.Cell.AUDIENCE, rightSide.latched());
        // The full recorded frame (two heights, four tags) is strong enough to overrule a lost odometry pose.
        java.util.List<TagAngles.Observation> full = java.util.Arrays.asList(
                new TagAngles.Observation(36, 0.1, 11.3), new TagAngles.Observation(33, -6.7, -8.4),
                new TagAngles.Observation(32, -3.9, -8.4), new TagAngles.Observation(30, 3.0, -8.4));
        TagAngles lost = new TagAngles();
        for (int i = 0; i < 20; i++) lost.update(full, Alliance.RED, new FieldConstants.Point(9, 97), Math.PI, i, i * 0.02);
        assertEquals(HiveCellDetector.Cell.AUDIENCE, lost.latched());
    }
}

package org.firstinspires.ftc.teamcode.hive;

import org.junit.Test;
import java.util.List;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;
import static org.junit.Assert.*;

public class GeometryTest {
    @Test public void identityMatchesBothRedStartsAndParking() {
        double[][] points = {{56,8},{59.26,8.5},{9,97},{84.74,135.5}};
        for (double[] p : points) {
            Point result = FieldConstants.sigmazToPedro(p[0],p[1]);
            assertEquals(p[0],result.x,0); assertEquals(p[1],result.y,0);
        }
    }
    @Test public void shotRayHitsOpeningForAllFourCases() {
        for (Alliance alliance : Alliance.values()) for (Cell cell : new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            Point opening = ShootingZone.opening(alliance,cell);
            for (ShootingZone.Target target : ShootingZone.candidates(alliance,cell,40,1.7)) {
                double dx = opening.x-target.point.x, dy = opening.y-target.point.y;
                assertEquals(40,Math.hypot(dx,dy),1e-9);
                assertEquals(1.7,-Math.sin(target.heading)*dx+Math.cos(target.heading)*dy,1e-9);
                assertTrue(Math.cos(target.heading)*dx+Math.sin(target.heading)*dy>0);
                assertTrue(cell==Cell.FAR ? target.point.y>opening.y : target.point.y<opening.y);
            }
        }
    }
    @Test public void pointReflectionPreservesRobotHandedness() {
        List<ShootingZone.Target> red = ShootingZone.candidates(Alliance.RED,Cell.AUDIENCE,40,1.7);
        List<ShootingZone.Target> blue = ShootingZone.candidates(Alliance.BLUE,Cell.FAR,40,1.7);
        for (int i=0;i<red.size();i++) {
            ShootingZone.Target a=red.get(i), b=blue.get(blue.size()-1-i);
            assertEquals(144-a.point.x,b.point.x,1e-9);
            assertEquals(144-a.point.y,b.point.y,1e-9);
            assertEquals(-Math.cos(a.heading),Math.cos(b.heading),1e-9);
            assertEquals(-Math.sin(a.heading),Math.sin(b.heading),1e-9);
        }
    }
    @Test public void trussCrossingReroutesWithAtMostTwoWaypoints() {
        TrussAvoid avoid = new TrussAvoid(14);
        Point a = new Point(59,20), b = new Point(85,124);
        assertFalse(avoid.clear(a,b));
        List<Point> route = avoid.plan(a,b);
        assertTrue(route.size()>=3 && route.size()<=4);
        for (int i=1;i<route.size();i++) assertTrue(avoid.clear(route.get(i-1),route.get(i)));
    }
    @Test public void insideObstacleWallsAndNonfiniteAreRefused() {
        TrussAvoid avoid = new TrussAvoid(14);
        // A corner post is never a legal start; the lane under the hive between the posts now is.
        assertTrue(avoid.plan(new Point(50,57),new Point(59,20)).isEmpty());
        assertFalse(avoid.plan(new Point(72,72),new Point(59,20)).isEmpty());
        // The proven shot pose (robot against the wall) must be legal; closer than the wall limit is refused.
        assertFalse(avoid.plan(new Point(56,8),new Point(59,20)).isEmpty());
        assertTrue(avoid.plan(new Point(56,5),new Point(59,20)).isEmpty());
        assertTrue(avoid.plan(new Point(Double.NaN,20),new Point(59,20)).isEmpty());
        assertFalse(avoid.clear(new Point(20,avoid.minY),new Point(124,avoid.minY)));
    }
    @Test public void clearLineAndNearestLegalCandidate() {
        TrussAvoid avoid = new TrussAvoid(14);
        assertEquals(2,avoid.plan(new Point(30,20),new Point(59,20)).size());
        for (Alliance alliance:Alliance.values()) for (Cell cell:new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            ShootingZone.Target target = ShootingZone.plan(alliance,cell,new Point(25,25),avoid);
            assertNotNull(target);
            for(int i=1;i<target.route.size();i++) assertTrue(avoid.clear(target.route.get(i-1),target.route.get(i)));
        }
        assertNull(ShootingZone.plan(Alliance.RED,Cell.UNKNOWN,new Point(25,25),avoid));
    }
    @Test public void followUsesTheProvenAutoShotPose() {
        ShootingZone.Target redAud = ShootingZone.known(Alliance.RED,Cell.AUDIENCE);
        assertEquals(56,redAud.point.x,0); assertEquals(8,redAud.point.y,0);
        assertEquals(Math.toRadians(90),redAud.heading,0);
        ShootingZone.Target redFar = ShootingZone.known(Alliance.RED,Cell.FAR);
        assertEquals(56,redFar.point.x,0); assertEquals(136,redFar.point.y,0);
        assertEquals(Math.toRadians(-90),redFar.heading,0);
        ShootingZone.Target blueFar = ShootingZone.known(Alliance.BLUE,Cell.FAR);
        assertEquals(88,blueFar.point.x,0); assertEquals(136,blueFar.point.y,0);
        ShootingZone.Target blueAud = ShootingZone.known(Alliance.BLUE,Cell.AUDIENCE);
        assertEquals(88,blueAud.point.x,0); assertEquals(8,blueAud.point.y,0);
        // Every case sits the same distance and side offset from its cell as the proven red shot.
        for (Alliance alliance:Alliance.values()) for (Cell cell:new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            ShootingZone.Target t = ShootingZone.known(alliance,cell);
            Point o = ShootingZone.opening(alliance,cell);
            assertEquals(3.25,Math.abs(o.x-t.point.x),1e-9);
            assertEquals(47.517,Math.abs(o.y-t.point.y),1e-9);
            assertTrue(Math.sin(t.heading)*(o.y-t.point.y)>0);
        }
        // From where the autos end (9, 97) and its blue rotation (135, 47) every shot pose has a clear route.
        TrussAvoid avoid = TrussAvoid.forRobot();
        Point[] starts = {new Point(9,97), new Point(135,47)};
        Alliance[] alliances = {Alliance.RED, Alliance.BLUE};
        for (int k=0;k<2;k++) for (Cell cell:new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            ShootingZone.Target t = ShootingZone.plan(alliances[k],cell,starts[k],avoid);
            assertNotNull(t);
            for(int i=1;i<t.route.size();i++) assertTrue(avoid.clear(t.route.get(i-1),t.route.get(i)));
        }
    }
    @Test public void headingLockAtTheShotPoseEqualsTheProvenHeading() {
        for (Alliance alliance:Alliance.values()) for (Cell cell:new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            ShootingZone.Target shot = ShootingZone.known(alliance,cell);
            Point aim = ShootingZone.aimPoint(alliance,cell);
            double lock = Math.atan2(aim.y-shot.point.y, aim.x-shot.point.x);
            assertEquals(0, Math.atan2(Math.sin(lock-shot.heading), Math.cos(lock-shot.heading)), 1e-9);
            // The aim point stays inside the 20 in wide cell opening.
            assertTrue(Math.abs(aim.x-ShootingZone.opening(alliance,cell).x) < 10);
        }
        assertNull(ShootingZone.aimPoint(Alliance.RED,Cell.UNKNOWN));
    }
    @Test public void escapeLeadsOutOfTheMarginButNotOutOfTheTruss() {
        TrussAvoid avoid = TrussAvoid.forRobot();
        // Two inches inside the inflated box on the audience side: pushed back out through the same edge.
        Point inside = new Point(60, avoid.minY + 2);
        assertFalse(avoid.free(inside));
        Point out = avoid.escape(inside);
        assertNotNull(out);
        assertTrue(avoid.free(out));
        assertEquals(60, out.x, 1e-9);
        assertTrue(out.y < avoid.minY);
        // Past the wall limit: pulled back inside it.
        Point wall = avoid.escape(new Point(56, 4));
        assertNotNull(wall);
        assertTrue(avoid.free(wall));
        // Centre of the truss cannot be a real robot position.
        assertNull(avoid.escape(new Point(50, 57)));
        assertFalse(avoid.plan(out, new Point(56, 8)).isEmpty());
    }
    @Test public void laneUnderTheHiveIsUsedAndStaysBetweenThePosts() {
        TrussAvoid avoid = TrussAvoid.forRobot();
        assertTrue(avoid.laneOpen());
        // Robot half diagonal plus margin keeps the centre this far from the posts' inner faces (53.54 and 90.47).
        assertTrue(avoid.laneMinX > 53.54 + 11 && avoid.laneMaxX < 90.47 - 11);
        List<Point> through = avoid.plan(new Point(56, 8), new Point(56, 136));
        assertEquals(4, through.size());
        for (int i = 1; i < 3; i++) assertTrue(through.get(i).x >= avoid.laneMinX && through.get(i).x <= avoid.laneMaxX);
        double length = 0;
        for (int i = 1; i < through.size(); i++) {
            assertTrue(avoid.clear(through.get(i-1), through.get(i)));
            length += through.get(i-1).distance(through.get(i));
        }
        // Around the outside of the truss the same trip is over 140 in.
        assertTrue(length < 136);
        // Crossing a side rail is still blocked, lane or not.
        assertFalse(avoid.clear(new Point(20, 72), new Point(72, 72)));
        CurveRoute curve = CurveRoute.plan(through, avoid);
        assertNotNull(curve);
        assertTrue(curve.continuous);
        boolean saved = TrussAvoid.CENTER_LANE_ENABLED;
        try {
            TrussAvoid.CENTER_LANE_ENABLED = false;
            assertFalse(TrussAvoid.forRobot().free(new Point(72, 72)));
        } finally { TrussAvoid.CENTER_LANE_ENABLED = saved; }
    }
    @Test public void driverAlwaysWinsAndMustReleaseToRearm() {
        DriverOverride driver=new DriverOverride();
        assertTrue(driver.engaged(true,.1,0,0,0,0));
        assertFalse(driver.engaged(true,.1,0,.2,0,0));
        assertFalse(driver.engaged(true,.1,0,0,0,0));
        assertFalse(driver.engaged(false,.1,0,0,0,0));
        assertTrue(driver.engaged(true,.1,0,0,0,0));
        assertFalse(driver.engaged(true,.1,0,0,0,.2));
    }
    @Test public void offsetsAreFromRobotCentre() {
        assertTrue(RobotGeometry.ready());
        // Shooter is on the centre line; the lens is 3.9 mm left of it and 25.5 mm ahead of the robot centre.
        assertEquals(0.0, RobotGeometry.shooterLeftIn(), 1e-9);
        assertEquals(3.9 / 25.4, RobotGeometry.cameraLeftIn(), 1e-9);
        assertEquals(25.5 / 25.4, RobotGeometry.cameraForwardIn(), 1e-9);
    }
    @Test public void unresolvedGeometryFailsClosed() {
        double saved = RobotGeometry.TRACKING_CAD_X_MM;
        try { RobotGeometry.TRACKING_CAD_X_MM = Double.NaN; assertFalse(RobotGeometry.ready()); }
        finally { RobotGeometry.TRACKING_CAD_X_MM = saved; }
    }
}

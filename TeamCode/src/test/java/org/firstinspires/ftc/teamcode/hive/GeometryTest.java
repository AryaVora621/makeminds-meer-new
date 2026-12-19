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
        assertTrue(avoid.plan(new Point(72,72),new Point(59,20)).isEmpty());
        assertTrue(avoid.plan(new Point(56,8),new Point(59,20)).isEmpty());
        assertTrue(avoid.plan(new Point(Double.NaN,20),new Point(59,20)).isEmpty());
        assertFalse(avoid.clear(new Point(20,avoid.minY),new Point(124,avoid.minY)));
    }
    @Test public void clearLineAndNearestLegalCandidate() {
        TrussAvoid avoid = new TrussAvoid(14);
        assertEquals(2,avoid.plan(new Point(30,20),new Point(59,20)).size());
        for (Alliance alliance:Alliance.values()) for (Cell cell:new Cell[]{Cell.FAR,Cell.AUDIENCE}) {
            ShootingZone.Target target = ShootingZone.nearest(alliance,cell,new Point(25,25),40,1,avoid);
            assertNotNull(target);
            for(int i=1;i<target.route.size();i++) assertTrue(avoid.clear(target.route.get(i-1),target.route.get(i)));
        }
        assertNull(ShootingZone.nearest(Alliance.RED,Cell.UNKNOWN,new Point(25,25),40,1,avoid));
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

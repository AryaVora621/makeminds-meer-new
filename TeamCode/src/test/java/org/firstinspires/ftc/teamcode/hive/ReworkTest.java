package org.firstinspires.ftc.teamcode.hive;

import org.junit.Test;
import static org.junit.Assert.*;
import java.util.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

public class ReworkTest {
    private List<TagAngles.Observation> project(Alliance a, Cell c, Point robot, double h) {
        List<TagAngles.Observation> out = new ArrayList<>();
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        for (TagMap.Entry e : TagMap.TAGS) if (e.alliance == a) {
            double dx=(c==Cell.AUDIENCE?e.audienceX:e.farX)-robot.x;
            double dy=(c==Cell.AUDIENCE?e.audienceY:e.farY)-robot.y;
            double f=dx*Math.cos(h)+dy*Math.sin(h)-RobotGeometry.cameraForwardIn();
            double left=-dx*Math.sin(h)+dy*Math.cos(h)-RobotGeometry.cameraLeftIn();
            double z=(c==Cell.AUDIENCE?e.audienceZ:e.farZ)-HiveCellDetector.CAMERA_HEIGHT_IN;
            double depth=f*Math.cos(p)+z*Math.sin(p), up=z*Math.cos(p)-f*Math.sin(p);
            out.add(new TagAngles.Observation(e.id,Math.toDegrees(Math.atan2(-left,depth)),Math.toDegrees(Math.atan2(up,depth))));
        }
        return out;
    }
    @Test public void anglesRoundTripAndChoiceForAllStates() {
        for (Alliance a:Alliance.values()) for(Cell c:new Cell[]{Cell.AUDIENCE,Cell.FAR}) {
            Point robot=new Point(a==Alliance.RED?56:88,c==Cell.AUDIENCE?8:136);
            double h=c==Cell.AUDIENCE?Math.PI/2:-Math.PI/2;
            List<TagAngles.Observation> obs=project(a,c,robot,h);
            TagAngles.Hypothesis solution=TagAngles.solve(obs,a,c,new Point(robot.x+3,robot.y-2),h);
            assertTrue(solution.reason,solution.possible);
            assertEquals(robot.x,solution.x,1e-8); assertEquals(robot.y,solution.y,1e-8);
            Relocalizer.Fix fix=Relocalizer.solve(solution,robot.x+3,robot.y-2,h);
            assertTrue(fix.reason,fix.valid);
            TagAngles d=new TagAngles();
            for(int i=0;i<TagAngles.DEBOUNCE_FRAMES;i++) d.update(obs,a,new Point(robot.x+3,robot.y-2),h,i,i*.02);
            assertEquals(d.status,c,d.latched());
        }
    }
    @Test public void normalsRejectOppositeWallAndIgnoreOtherAlliance() {
        for(TagMap.Entry e:TagMap.TAGS) {
            assertTrue(TagAngles.facing(e,Cell.AUDIENCE,8));
            assertFalse(TagAngles.facing(e,Cell.AUDIENCE,136));
            assertTrue(TagAngles.facing(e,Cell.FAR,136));
            assertFalse(TagAngles.facing(e,Cell.FAR,8));
        }
        assertFalse(TagAngles.solve(project(Alliance.BLUE,Cell.AUDIENCE,new Point(88,8),Math.PI/2),
                Alliance.RED,Cell.AUDIENCE,new Point(56,8),Math.PI/2).possible);
    }
    private TagAngles latched() {
        TagAngles d=new TagAngles();
        for(int i=0;i<TagAngles.DEBOUNCE_FRAMES;i++) d.update(project(Alliance.RED,Cell.AUDIENCE,new Point(56,8),Math.PI/2),
                Alliance.RED,new Point(56,8),Math.PI/2,i,i*.02);
        return d;
    }
    @Test public void inferenceTimingViewAndDistinctFrames() {
        Point p=new Point(56,8); TagAngles d=latched();
        assertTrue(TagAngles.expectedVisible(Alliance.RED,Cell.AUDIENCE,p,Math.PI/2)>=2);
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,10,1);
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,10,3);
        assertEquals(Cell.AUDIENCE,d.latched());
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,11,1+TagAngles.TIP_INFER_S-0.01);
        assertEquals(Cell.AUDIENCE,d.latched());
        // While the robot is moving, blurred-out tags must not count as a tip, however long they are gone.
        TagAngles moving=latched(); moving.inferenceAllowed=false;
        for(int i=10;i<40;i++) moving.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,i,i);
        assertEquals(Cell.AUDIENCE,moving.latched());
        // Once it stops, the same missing tags are counted from that moment.
        moving.inferenceAllowed=true;
        moving.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,40,40);
        assertEquals(Cell.AUDIENCE,moving.latched());
        moving.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,41,40+TagAngles.TIP_INFER_S+0.01);
        assertEquals(Cell.FAR,moving.latched());
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,12,1+TagAngles.TIP_INFER_S+0.01);
        assertEquals(Cell.FAR,d.latched()); assertEquals("TIP INFERRED",d.source);
        for(int i=13;i<30;i++) d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,i,i);
        assertEquals(Cell.FAR,d.latched());
        d=latched();
        d.update(Collections.emptyList(),Alliance.RED,p,-Math.PI/2,10,1);
        d.update(Collections.emptyList(),Alliance.RED,p,-Math.PI/2,11,2);
        assertEquals(Cell.AUDIENCE,d.latched());
        d=latched();d.stale();
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,10,1);
        d.update(Collections.emptyList(),Alliance.RED,p,Math.PI/2,11,2);
        assertEquals(Cell.AUDIENCE,d.latched());
    }
    @Test public void repeatedTagFrameCannotLatch() {
        TagAngles d=new TagAngles(); Point p=new Point(56,8);
        for(int i=0;i<20;i++) d.update(project(Alliance.RED,Cell.AUDIENCE,p,Math.PI/2),Alliance.RED,p,Math.PI/2,7,i);
        assertEquals(Cell.UNKNOWN,d.latched());
    }
    @Test public void curvesClearForEveryShotFromBothAutoEnds() {
        TrussAvoid avoid=TrussAvoid.forRobot();
        assertEquals(1,TrussAvoid.MARGIN_IN,0);
        for(Point start:new Point[]{new Point(9,97),new Point(135,47)})
            for(Alliance a:Alliance.values()) for(Cell c:new Cell[]{Cell.AUDIENCE,Cell.FAR}) {
                List<Point> line=avoid.plan(start,ShootingZone.known(a,c).point);
                CurveRoute route=CurveRoute.plan(line,avoid);
                assertNotNull(route);
                assertTrue("Expected continuous route " + start + " to " + a + " " + c, route.continuous);
                if(route.continuous) {
                    assertTrue(Double.isFinite(CurveRoute.clearLength(route.points,avoid)));
                    for(int i=0;i<=2000;i++) assertTrue(avoid.free(CurveRoute.at(route.points,i/2000.0)));
                } else for(int i=1;i<route.points.size();i++) assertTrue(avoid.clear(route.points.get(i-1),route.points.get(i)));
                int stops=route.continuous?0:route.points.size()-2;
                assertTrue(stops<=line.size()-2);
            }
    }
    @Test public void bernsteinMatchesPedro() {
        List<Point> points=Arrays.asList(new Point(9,97),new Point(10,10),new Point(56,8));
        com.pedropathing.math.Pose[] poses=new com.pedropathing.math.Pose[points.size()];
        for(int i=0;i<poses.length;i++) poses[i]=com.pedropathing.api.PoseFactory.degrees().of(points.get(i).x,points.get(i).y,0);
        com.pedropathing.paths.Path path=com.pedropathing.api.Paths.curve(poses);
        for(int i=0;i<=200;i++) {
            Point p=CurveRoute.at(points,i/200.0);
            assertEquals(p.x,path.curve.get(i/200.0).x(),1e-8);
            assertEquals(p.y,path.curve.get(i/200.0).y(),1e-8);
        }
    }
    @Test public void shotCalibrationLeadAndClamps() {
        assertEquals(2300,ShotPhysics.rpmFor(47.517),0);
        Point aim=new Point(0,47.517), robot=new Point(0,0);
        assertEquals(0,ShotPhysics.lead(new Point(0,0),aim,robot).leadRadians,0);
        assertTrue(ShotPhysics.lead(new Point(10,0),aim,robot).heading>Math.PI/2);
        assertTrue(ShotPhysics.flightTime(47.517)>0);
        for(double d:new double[]{0,1,25,30,47.517,80,200,10000,Double.NaN,Double.POSITIVE_INFINITY}) {
            double rpm=ShotPhysics.rpmFor(d);
            assertTrue(Double.isFinite(rpm)); assertTrue(rpm>=1840 && rpm<=2990);
        }
        assertEquals(2990,ShotPhysics.rpmFor(10000),1e-9);
        assertEquals("TOO CLOSE",ShotPhysics.readiness(1));
        assertEquals("TOO FAR",ShotPhysics.readiness(10000));
        assertEquals("READY",ShotPhysics.readiness(47.517));
    }
}

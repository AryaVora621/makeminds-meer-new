package org.firstinspires.ftc.teamcode.hive;

import org.junit.Test;
import static org.junit.Assert.*;
import java.util.*;
import org.firstinspires.ftc.teamcode.hive.HiveCellDetector.Cell;

public class RelocalizerTest {
    private List<Relocalizer.Observation> observations(Alliance alliance, Cell up, double x, double y, double h) {
        List<Relocalizer.Observation> out = new ArrayList<>();
        for (TagMap.Entry e : TagMap.TAGS) if (e.alliance == alliance) {
            double dx = (up == Cell.AUDIENCE ? e.audienceX : e.farX)-x;
            double dy = (up == Cell.AUDIENCE ? e.audienceY : e.farY)-y;
            double forward = dx*Math.cos(h)+dy*Math.sin(h)-RobotGeometry.cameraForwardIn();
            double left = -dx*Math.sin(h)+dy*Math.cos(h)-RobotGeometry.cameraLeftIn();
            double height = (up == Cell.AUDIENCE ? e.audienceZ : e.farZ)-HiveCellDetector.CAMERA_HEIGHT_IN;
            double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
            out.add(new Relocalizer.Observation(e.id, -left,
                    forward*Math.sin(p)-height*Math.cos(p), forward*Math.cos(p)+height*Math.sin(p)));
        }
        return out;
    }
    private Relocalizer.Fix solve(List<Relocalizer.Observation> obs, Cell cell, double x, double y) {
        return Relocalizer.solve(obs, Alliance.RED, cell, x, y, 0);
    }
    @Test public void inverseRecoversBothAlliancesStatesAndHeadings() {
        for (Alliance a : Alliance.values()) for (Cell c : new Cell[]{Cell.AUDIENCE, Cell.FAR})
            for (double h : new double[]{0, Math.PI/2, Math.PI, -Math.PI/2, 0.37, 2.4}) {
                double cx = a == Alliance.RED ? 59 : 85;
                double x = cx-42*Math.cos(h), y = 72-42*Math.sin(h);
                Relocalizer.Fix f = Relocalizer.solve(observations(a,c,x,y,h), a,c,x+2,y-1,h);
                assertTrue(f.reason, f.valid);
                assertEquals(x,f.x,1e-6); assertEquals(y,f.y,1e-6); assertEquals(8,f.tags);
            }
    }
    @Test public void cardinalSignsIndependentOfInverseHelper() {
        // At +90 degrees, forward is field +y and camera-right is field +x.
        double p = Math.toRadians(HiveCellDetector.CAMERA_PITCH_DEG);
        List<Relocalizer.Observation> obs = new ArrayList<>();
        for (TagMap.Entry e : TagMap.TAGS) if (e.id == 34 || e.id == 35) {
            double forward = e.audienceY-20-RobotGeometry.cameraForwardIn();
            double up = e.audienceZ-HiveCellDetector.CAMERA_HEIGHT_IN;
            double right = e.audienceX-40+RobotGeometry.cameraLeftIn();
            obs.add(new Relocalizer.Observation(e.id,right,forward*Math.sin(p)-up*Math.cos(p),
                    forward*Math.cos(p)+up*Math.sin(p)));
        }
        Relocalizer.Fix f = Relocalizer.solve(obs,Alliance.RED,Cell.AUDIENCE,40,20,Math.PI/2);
        assertTrue(f.reason,f.valid); assertEquals(40,f.x,1e-6); assertEquals(20,f.y,1e-6);
    }
    @Test public void refusalRules() {
        List<Relocalizer.Observation> obs = observations(Alliance.RED,Cell.AUDIENCE,20,72,0);
        assertEquals("UNKNOWN UP cell",solve(obs,Cell.UNKNOWN,20,72).reason);
        assertEquals("Too few tags",solve(obs.subList(0,1),Cell.AUDIENCE,20,72).reason);
        assertEquals("Too few tags",solve(null,Cell.AUDIENCE,20,72).reason);
        assertEquals("Tag height / tip state",solve(obs,Cell.FAR,20,72).reason);
        assertEquals("Jump too large",solve(obs,Cell.AUDIENCE,50,72).reason);
        assertEquals("Outside field",solve(observations(Alliance.RED,Cell.AUDIENCE,-1,72,0),Cell.AUDIENCE,1,72).reason);
        assertEquals("Invalid pose/mount",solve(obs,Cell.AUDIENCE,Double.NaN,72).reason);
        List<Relocalizer.Observation> bad = new ArrayList<>(obs);
        Relocalizer.Observation o = bad.get(0);
        bad.set(0,new Relocalizer.Observation(o.id,o.x+10,o.y,o.z));
        assertEquals("Tag spread",solve(bad,Cell.AUDIENCE,20,72).reason);
        bad.set(0,new Relocalizer.Observation(o.id,Double.NaN,o.y,o.z));
        assertEquals("Invalid tag 3D",solve(bad,Cell.AUDIENCE,20,72).reason);
        bad.set(0,new Relocalizer.Observation(o.id,o.x,o.y,-1));
        assertEquals("Invalid tag 3D",solve(bad,Cell.AUDIENCE,20,72).reason);
        bad = new ArrayList<>(obs); bad.add(o);
        assertEquals("Duplicate tag",solve(bad,Cell.AUDIENCE,20,72).reason);
        assertEquals("Too few tags",solve(observations(Alliance.BLUE,Cell.FAR,20,72,0),Cell.AUDIENCE,20,72).reason);
    }
    @Test public void medianRejectsBiasFromOneSmallOutlier() {
        List<Relocalizer.Observation> obs = observations(Alliance.RED,Cell.AUDIENCE,20,72,0);
        Relocalizer.Observation o = obs.get(0);
        obs.set(0,new Relocalizer.Observation(o.id,o.x+2,o.y,o.z));
        Relocalizer.Fix f = solve(obs,Cell.AUDIENCE,20,72);
        assertTrue(f.reason,f.valid); assertEquals(20,f.x,1e-6); assertEquals(72,f.y,1e-6);
    }
    @Test public void temporalAndMotionGates() {
        Relocalizer r = new Relocalizer();
        Relocalizer.Fix f = solve(observations(Alliance.RED,Cell.AUDIENCE,20,72,0),Cell.AUDIENCE,20,72);
        assertFalse(r.ready(f,1,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,1,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,2,Cell.AUDIENCE,0,0,true));
        assertTrue(r.ready(f,3,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,4,Cell.AUDIENCE,2,0,true));
        assertFalse(r.ready(f,5,Cell.AUDIENCE,0,1,true));
        assertFalse(r.ready(f,6,Cell.AUDIENCE,0,0,false));
        assertFalse(r.ready(f,7,Cell.AUDIENCE,0,0,true));
        Relocalizer.Fix shifted = solve(observations(Alliance.RED,Cell.AUDIENCE,23,72,0),Cell.AUDIENCE,20,72);
        assertFalse(r.ready(shifted,8,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(shifted,9,Cell.AUDIENCE,0,0,true));
        assertTrue(r.ready(shifted,10,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,11,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(solve(null,Cell.AUDIENCE,20,72),12,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,13,Cell.AUDIENCE,0,0,true));
        assertFalse(r.ready(f,14,Cell.FAR,0,0,true));
        assertFalse(r.ready(f,15,Cell.FAR,0,0,true));
        assertTrue(r.ready(f,16,Cell.FAR,0,0,true));
    }
}

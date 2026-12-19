package org.firstinspires.ftc.teamcode.hive;

import java.util.*;
import org.firstinspires.ftc.teamcode.hive.FieldConstants.Point;

/** One Bernstein curve, with the proven polyline retained when no sampled curve is clear. */
public final class CurveRoute {
    // Robot run 2026-12-19: the first search (121 x 121 control pushes, 400 samples each) froze the OpMode loop on the
    // Control Hub for seconds, so nothing responded while the trigger was held. The search is now coarse and has a
    // hard time budget; the straight-leg route is the answer when the budget runs out.
    public static int SAMPLES = 120;
    public static double PUSH_STEP_IN = 4, MAX_PUSH_IN = 40;
    public static double TIME_BUDGET_MS = 60;
    public final List<Point> points;
    public final boolean continuous;
    public final double length;
    private CurveRoute(List<Point> points, boolean continuous, double length) {
        this.points = points; this.continuous = continuous; this.length = length;
    }
    public static Point at(List<Point> points, double t) {
        int n = points.size()-1;
        double x = 0, y = 0, choose = 1;
        for (int i = 0; i <= n; i++) {
            if (i > 0) choose *= (double)(n-i+1)/i;
            double b = choose * Math.pow(1-t,n-i) * Math.pow(t,i);
            x += b*points.get(i).x; y += b*points.get(i).y;
        }
        return new Point(x,y);
    }
    public static double clearLength(List<Point> points, TrussAvoid avoid) {
        Point previous = points.get(0);
        if (!avoid.free(previous)) return Double.POSITIVE_INFINITY;
        double length = 0;
        int samples = Math.max(60,SAMPLES);
        for (int i = 1; i <= samples; i++) {
            Point next = at(points,(double)i/samples);
            if (!avoid.clear(previous,next)) return Double.POSITIVE_INFINITY;
            length += previous.distance(next); previous = next;
        }
        return length;
    }
    public static CurveRoute plan(List<Point> polyline, TrussAvoid avoid) {
        if (polyline.size() < 2) return null;
        double polyLength = 0;
        for (int i=1;i<polyline.size();i++) {
            if (!avoid.clear(polyline.get(i-1),polyline.get(i))) return null;
            polyLength += polyline.get(i-1).distance(polyline.get(i));
        }
        if (polyline.size()==2) return new CurveRoute(polyline,true,polyLength);
        CurveRoute best = null;
        long deadline = System.nanoTime() + (long) (TIME_BUDGET_MS * 1e6);
        double cx=(avoid.minX+avoid.maxX)/2, cy=(avoid.minY+avoid.maxY)/2;
        // Independent axis pushes let a curve bend around a corner without forcing its sampled arc through a wall.
        for (double px=0;px<=MAX_PUSH_IN;px+=Math.max(0.5,PUSH_STEP_IN))
            for (double py=0;py<=MAX_PUSH_IN;py+=Math.max(0.5,PUSH_STEP_IN)) {
                if (System.nanoTime() > deadline) return best==null ? new CurveRoute(polyline,false,polyLength) : best;
                List<Point> controls = new ArrayList<>(); controls.add(polyline.get(0));
                for (int i=1;i<polyline.size()-1;i++) {
                    Point p=polyline.get(i);
                    controls.add(new Point(p.x+Math.signum(p.x-cx)*px,p.y+Math.signum(p.y-cy)*py));
                }
                controls.add(polyline.get(polyline.size()-1));
                double length=clearLength(controls,avoid);
                if (Double.isFinite(length) && (best==null || length<best.length)) best=new CurveRoute(controls,true,length);
            }
        return best==null ? new CurveRoute(polyline,false,polyLength) : best;
    }
}

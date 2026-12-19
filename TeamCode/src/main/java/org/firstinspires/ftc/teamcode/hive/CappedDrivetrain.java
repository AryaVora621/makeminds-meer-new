package org.firstinspires.ftc.teamcode.hive;

import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.drivetrain.DrivePowers;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/** Cap before hardware writes, rather than briefly sending full power and clipping it afterward. */
public final class CappedDrivetrain implements Drivetrain {
    private final Drivetrain delegate;
    private final DoubleSupplier cap;
    private final BooleanSupplier boost;
    public CappedDrivetrain(Drivetrain delegate, DoubleSupplier cap, BooleanSupplier boost) {
        this.delegate = delegate; this.cap = cap; this.boost = boost;
    }
    @Override public void drive(DrivePowers powers, boolean flag) {
        double sum = Math.abs(powers.forward()) + Math.abs(powers.strafe()) + Math.abs(powers.turn());
        if (!Double.isFinite(sum)) { delegate.stop(); return; }
        // Far from the target the follower's direction is kept but its size is pushed up to the cap, so the robot
        // cruises flat out; near the target the cap only limits, which leaves the follower's own braking intact.
        double scale = sum < 1e-6 ? 1 : boost.getAsBoolean() ? cap.getAsDouble()/sum : Math.min(1, cap.getAsDouble()/sum);
        delegate.drive(new DrivePowers(powers.forward()*scale, powers.strafe()*scale, powers.turn()*scale), flag);
    }
    @Override public double maxScaling(DrivePowers a, DrivePowers b) { return delegate.maxScaling(a, b); }
    @Override public void stop() { delegate.stop(); }
    @Override public void stop(boolean flag) { delegate.stop(flag); }
    @Override public Map<String, Object> debug() { return delegate.debug(); }
    @Override public double interpolateVelocity(double a, double b, double c) { return delegate.interpolateVelocity(a, b, c); }
    @Override public double interpolateAcceleration(double a, double b, double c) { return delegate.interpolateAcceleration(a, b, c); }
}

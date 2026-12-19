package org.firstinspires.ftc.teamcode.hive;

/** A stick takeover requires releasing follow before it can re-arm. */
public final class DriverOverride {
    private boolean blocked;
    public boolean engaged(boolean held, double deadband, double... sticks) {
        if (!held) { blocked = false; return false; }
        for (double stick : sticks) if (!Double.isFinite(stick) || Math.abs(stick) > deadband) blocked = true;
        return !blocked;
    }
}

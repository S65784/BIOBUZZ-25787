package org.firstinspires.ftc.teamcode.common;

/** Rising-edge detector for a button, so a held button acts once. */
public final class Edge {
    private boolean last = false;

    /** Feed the current button state every loop; true only on the press. */
    public boolean rose(boolean current) {
        boolean pressed = current && !last;
        last = current;
        return pressed;
    }

    public void reset() { last = false; }
}

package org.firstinspires.ftc.teamcode.utils;

/** Turns a held button into an on/off switch that flips once per press. */
public class Toggle {
    private boolean previous = false;
    private boolean state = false;

    /** Call every loop with the button value. Returns the current on/off state. */
    public boolean update(boolean pressed) {
        if (pressed && !previous) {
            state = !state;
        }
        previous = pressed;
        return state;
    }

    public boolean get() {
        return state;
    }
}
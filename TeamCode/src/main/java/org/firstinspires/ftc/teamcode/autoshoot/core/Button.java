package org.firstinspires.ftc.teamcode.autoshoot.core;

/**
 * Gamepad buttons the controls can use (see {@code BioBuzzConstants.Controls}), named like the Xbox labels.
 * PlayStation: cross = A, circle = B, square = X, triangle = Y, options = Menu, share = View.
 */
public enum Button {
    // Direction pad.
    DPAD_UP,
    DPAD_DOWN,
    DPAD_LEFT,
    DPAD_RIGHT,
    // Face buttons (right-hand cluster).
    A,
    B,
    X,
    Y,
    // Bumpers above the triggers (the analog triggers are not Buttons).
    LEFT_BUMPER,
    RIGHT_BUMPER,
    // Pressing a stick down (LS, RS).
    LEFT_STICK_BUTTON,
    RIGHT_STICK_BUTTON,
    // Middle buttons: BACK = View, START = Menu, GUIDE = the Xbox button (SDK names).
    BACK,
    START,
    GUIDE
}

package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.HubFacing;

/** Tests that each {@link HubFacing} maps to the SDK direction of the same name; a missing name would crash the TeleOp at INIT. */
public class HubDirectionMappingTest {

    /**
     * Situation: every direction is mapped to the SDK logo and USB direction.
     * Expected: no exception; the SDK direction has the same name.
     */
    @Test
    public void everyDirectionExistsInTheSdk() {
        for (HubFacing f : HubFacing.values()) {
            assertEquals(f.name(), MecanumDrive.logoDirection(f).name());
            assertEquals(f.name(), MecanumDrive.usbDirection(f).name());
        }
    }

    /** Situation: the shipped hub mount is mapped. Expected: logo LEFT and USB BACKWARD. */
    @Test
    public void theShippedMountMapsToLogoLeftUsbBackward() {
        assertEquals(RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                MecanumDrive.logoDirection(HardwareNames.HUB_LOGO_FACING));
        assertEquals(RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD,
                MecanumDrive.usbDirection(HardwareNames.HUB_USB_FACING));
    }
}

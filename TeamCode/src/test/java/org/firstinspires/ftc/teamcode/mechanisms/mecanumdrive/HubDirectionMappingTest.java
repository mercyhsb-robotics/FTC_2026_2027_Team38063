package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.HubFacing;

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
        assertEquals(com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                MecanumDrive.logoDirection(BioBuzzConstants.Hardware.HUB_LOGO_FACING));
        assertEquals(com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD,
                MecanumDrive.usbDirection(BioBuzzConstants.Hardware.HUB_USB_FACING));
    }
}

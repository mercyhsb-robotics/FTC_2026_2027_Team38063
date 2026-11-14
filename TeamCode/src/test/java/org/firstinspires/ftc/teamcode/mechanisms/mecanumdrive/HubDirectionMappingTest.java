package org.firstinspires.ftc.teamcode.mechanisms.mecanumdrive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import org.firstinspires.ftc.teamcode.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.autoshoot.core.HubFacing;

/**
 * Checks that every {@link HubFacing} direction turns into the SDK direction with the same name, for both the logo and the USB direction. Run with
 * {@code ./gradlew :TeamCode:testDebugUnitTest}.
 *
 * <p>Why: {@code MecanumDrive} finds the SDK direction by name, so a renamed or missing name would crash the TeleOp at INIT. This test catches it on a PC.
 */
public class HubDirectionMappingTest {

    /**
     * Situation: every direction is turned into the SDK's logo direction and USB direction.
     * Expected: no exception, and the SDK direction has the same name.
     * Why: the mapping is by name, so every name must exist in the SDK enums.
     */
    @Test
    public void everyDirectionExistsInTheSdk() {
        for (HubFacing f : HubFacing.values()) {
            assertEquals(f.name(), MecanumDrive.logoDirection(f).name());
            assertEquals(f.name(), MecanumDrive.usbDirection(f).name());
        }
    }

    /**
     * Situation: the shipped hub mount is turned into the SDK's directions.
     * Expected: logo LEFT and USB BACKWARD.
     * Why: it is the pair the team's mounting description gives. (The SDK's own orientation object cannot be built on a PC, because it
     * uses Android's matrix code, so the "at right angles" rule is checked by {@code ConstantsCheck.checkHubOrientation} instead.)
     */
    @Test
    public void theShippedMountMapsToLogoLeftUsbBackward() {
        assertEquals(com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                MecanumDrive.logoDirection(BioBuzzConstants.Hardware.HUB_LOGO_FACING));
        assertEquals(com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD,
                MecanumDrive.usbDirection(BioBuzzConstants.Hardware.HUB_USB_FACING));
    }
}

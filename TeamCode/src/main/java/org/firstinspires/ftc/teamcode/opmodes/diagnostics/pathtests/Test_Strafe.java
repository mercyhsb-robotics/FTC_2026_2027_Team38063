package org.firstinspires.ftc.teamcode.opmodes.diagnostics.pathtests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Strafes 48 in to the RIGHT and back. Keep 4 ft clear on the RIGHT. */
@Autonomous(name = "Pedro Path Test: Strafe", group = "9 Tests")
public class Test_Strafe extends PathTest {
    public Test_Strafe() {
        super(48, 0);
    }
}

package org.firstinspires.ftc.teamcode.opmodes.diagnostics.pathtests;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** 48 in FORWARD and back. Keep 4 ft clear in FRONT. */
@Autonomous(name = "Pedro Path Test: Forward", group = "9 Tests")
public class Test_Forward extends PathTest {
    public Test_Forward() {
        super(0, 48);
    }
}

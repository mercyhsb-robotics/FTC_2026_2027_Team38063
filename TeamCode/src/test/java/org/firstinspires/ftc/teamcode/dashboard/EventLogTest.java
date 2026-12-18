package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import com.kinetic.Kinetic;
import com.kinetic.core.KineticCore;
import com.kinetic.core.LogSink;

import org.junit.After;
import org.junit.Test;

/** Tests {@link EventLog}: one line in the Kinetic log with its level and source; nothing in competition mode. */
public class EventLogTest {
    @After
    public void restore() {
        Kinetic.competitionMode(false);
        KineticCore.get().setLogSink(null);
    }

    /** Lines Kinetic logs from source "pinpoint" while {@code r} runs, as "level|text". */
    private static List<String> pinpointLines(Runnable r) {
        final List<String> out = new ArrayList<String>();
        KineticCore.get().setLogSink(new LogSink() {
            @Override
            public void log(String level, String src, String msg) {
                if ("pinpoint".equals(src)) {
                    out.add(level + "|" + msg);
                }
            }
        });
        try {
            r.run();
        } finally {
            KineticCore.get().setLogSink(null);
        }
        return out;
    }

    /** Situation: one warning event. Expected: one Kinetic log line, level warn, source "pinpoint", the same text. */
    @Test
    public void anEventIsOneKineticLogLine() {
        List<String> got = pinpointLines(new Runnable() {
            @Override
            public void run() {
                EventLog.event("warn", "pinpoint", "settings lost, sent again (1)");
            }
        });
        assertEquals(1, got.size());
        assertEquals("warn|settings lost, sent again (1)", got.get(0));
    }

    /** Situation: competition mode on, then an event. Expected: nothing reaches the Kinetic log, and nothing throws. */
    @Test
    public void competitionModeSendsNothing() {
        Kinetic.competitionMode(true);
        List<String> got = pinpointLines(new Runnable() {
            @Override
            public void run() {
                EventLog.event("warn", "pinpoint", "not sent");
                EventLog.event(null, null, null);
            }
        });
        assertTrue(got.toString(), got.isEmpty());
    }
}

package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/**
 * Tests {@link LinkDiagnosis} (the FAIL reason: no interface, no address, no route, route but no reply, reply but bad data).
 */
public class LinkDiagnosisTest {
    /** Situation: each step missing in turn. Expected: the first missing step is the reason; a good reply means "". */
    @Test
    public void theReasonIsTheFirstStepThatFailed() {
        int none = LinkDiagnosis.REPLY_NONE;
        assertEquals("no interface", LinkDiagnosis.classify(false, false, false, none));
        assertEquals("no address", LinkDiagnosis.classify(true, false, false, none));
        assertEquals("no address", LinkDiagnosis.classify(true, false, true, none));   // a route alone does not help without an address
        assertEquals("no route", LinkDiagnosis.classify(true, true, false, none));
        assertEquals("no route", LinkDiagnosis.classify(false, true, false, none));    // an address implies an interface
        assertEquals("route but no reply", LinkDiagnosis.classify(true, true, true, none));
        assertEquals("reply but bad data", LinkDiagnosis.classify(true, true, true, LinkDiagnosis.REPLY_BAD));
        assertEquals("", LinkDiagnosis.classify(true, true, true, LinkDiagnosis.REPLY_GOOD));
    }

    /** Situation: a reply came although no interface, address or route was seen. Expected: the reply decides (it proves the way). */
    @Test
    public void aReplyWinsOverWhatWasNotSeen() {
        assertEquals("", LinkDiagnosis.classify(false, false, false, LinkDiagnosis.REPLY_GOOD));
        assertEquals("reply but bad data", LinkDiagnosis.classify(false, false, false, LinkDiagnosis.REPLY_BAD));
    }

    /** Situation: GET outcomes. Expected: no HTTP code = none; 200 with JSON = good; any other reply = bad. */
    @Test
    public void replyOutcomes() {
        assertEquals(LinkDiagnosis.REPLY_NONE, LinkDiagnosis.reply(-1, false));
        assertEquals(LinkDiagnosis.REPLY_GOOD, LinkDiagnosis.reply(200, true));
        assertEquals(LinkDiagnosis.REPLY_BAD, LinkDiagnosis.reply(200, false));
        assertEquals(LinkDiagnosis.REPLY_BAD, LinkDiagnosis.reply(404, true));
        assertEquals("none", LinkDiagnosis.replyText(LinkDiagnosis.REPLY_NONE));
        assertEquals("bad", LinkDiagnosis.replyText(LinkDiagnosis.REPLY_BAD));
        assertEquals("good", LinkDiagnosis.replyText(LinkDiagnosis.REPLY_GOOD));
    }

    /** Situation: interface names. Expected: USB network names count as camera-like; Wi-Fi, loopback and tunnels do not. */
    @Test
    public void cameraLikeInterfaceNames() {
        for (String yes : new String[]{"eth0", "eth1", "usb0", "rndis0", "enx00e04c680001", "ETH1"}) {
            assertTrue(yes, LinkDiagnosis.cameraLike(yes));
        }
        for (String no : new String[]{"wlan0", "p2p0", "lo", "dummy0", "sit0", "ip6tnl0", "", null}) {
            assertFalse(String.valueOf(no), LinkDiagnosis.cameraLike(no));
        }
    }
}

package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

/**
 * Tests {@link RouteTable} (read-only parse of /proc/net/route and "which route carries this address") and {@link LinkDiagnosis}
 * (the FAIL reason: no interface, no address, no route, route but no reply, reply but bad data).
 */
public class RouteTableTest {
    /** LL #2's address (DiagnosticsSettings.Bench.LL2_IP). */
    private static final String LL2 = "172.29.1.1";
    /** LL #1's address. */
    private static final String LL1 = "172.29.0.1";

    /** A Control Hub style /proc/net/route: tabs, a header, padded lines, a gateway default route and a route that is down. */
    private static final List<String> PROC = Arrays.asList(
            "Iface\tDestination\tGateway \tFlags\tRefCnt\tUse\tMetric\tMask\t\tMTU\tWindow\tIRTT                       ",
            "wlan0\t0031A8C0\t00000000\t0001\t0\t0\t0\t00FFFFFF\t0\t0\t0                                            ",
            "eth0\t00001DAC\t00000000\t0001\t0\t0\t0\t00FFFFFF\t0\t0\t0",
            "wlan0\t00000000\t0131A8C0\t0003\t0\t0\t0\t00000000\t0\t0\t0",
            "eth1\t00011DAC\t00000000\t0000\t0\t0\t0\t00FFFFFF\t0\t0\t0");

    // ------------------------------------------------------------------------------------------------ RouteTable

    /** Situation: little-endian hex of /proc/net/route. Expected: the right address; bad text gives -1. */
    @Test
    public void readsLittleEndianHexAddresses() {
        assertEquals("192.168.1.0", RouteTable.dotted(RouteTable.hexLe("0001A8C0")));
        assertEquals("172.29.1.0", RouteTable.dotted(RouteTable.hexLe("00011DAC")));
        assertEquals("255.255.255.0", RouteTable.dotted(RouteTable.hexLe("00FFFFFF")));
        assertEquals("0.0.0.0", RouteTable.dotted(RouteTable.hexLe("00000000")));
        assertEquals(-1, RouteTable.hexLe("0001A8C"));       // 7 digits
        assertEquals(-1, RouteTable.hexLe("0001A8CG"));
        assertEquals(-1, RouteTable.hexLe(null));
        assertEquals(0xAC1D0101L, RouteTable.ipValue(LL2));
        assertEquals(-1, RouteTable.ipValue("172.29.1"));
    }

    /** Situation: the file above. Expected: the 3 UP routes (header and the DOWN eth1 route left out), each with source "proc". */
    @Test
    public void parsesTheUpRoutesOnly() {
        List<RouteTable.Route> r = RouteTable.parseProcNetRoute(PROC);
        assertEquals(3, r.size());
        assertEquals("192.168.49.0/24 dev wlan0", r.get(0).toString());
        assertEquals("172.29.0.0/24 dev eth0", r.get(1).toString());
        assertEquals("0.0.0.0/0 via 192.168.49.1 dev wlan0", r.get(2).toString());
        assertTrue(r.get(2).isDefault());
        assertTrue((r.get(2).flags & RouteTable.RTF_GATEWAY) != 0);
        assertEquals("proc", r.get(0).source);
        assertEquals(24, r.get(1).prefixLength());
    }

    /** Situation: broken lines and no file. Expected: skipped, never an exception. */
    @Test
    public void brokenLinesAreSkipped() {
        List<String> bad = new ArrayList<String>(Arrays.asList("", "   ", "eth0 00001DAC", "eth0\tXYZ\t00000000\t0001\t0\t0\t0\t00FFFFFF",
                "eth0\t00001DAC\t00000000\tZZ\t0\t0\t0\t00FFFFFF", null));
        assertTrue(RouteTable.parseProcNetRoute(bad).isEmpty());
        assertTrue(RouteTable.parseProcNetRoute(null).isEmpty());
    }

    /** Situation: routes to LL #1's subnet and a default route. Expected: LL #1 covered; LL #2 only by the default (not counted). */
    @Test
    public void findsTheRouteThatCarriesAnAddress() {
        List<RouteTable.Route> r = RouteTable.parseProcNetRoute(PROC);
        assertEquals("172.29.0.0/24 dev eth0", RouteTable.bestRouteTo(r, LL1, false).toString());
        assertNull(RouteTable.bestRouteTo(r, LL2, false));
        assertTrue(RouteTable.bestRouteTo(r, LL2, true).isDefault());
        assertNull(RouteTable.bestRouteTo(null, LL2, true));
        assertNull(RouteTable.bestRouteTo(r, "not an ip", true));
    }

    /** Situation: Android LinkProperties style routes, a /16 and a /24. Expected: the longest prefix wins; a 0.0.0.0 gateway = none. */
    @Test
    public void androidRoutesAndTheLongestPrefix() {
        List<RouteTable.Route> r = new ArrayList<RouteTable.Route>();
        r.add(RouteTable.of("eth0", "172.29.0.0", 16, "0.0.0.0", "android"));
        r.add(RouteTable.of("eth1", "172.29.1.0", 24, null, "android"));
        r.add(RouteTable.of("wlan0", "0.0.0.0", 0, "192.168.49.1", "android"));
        RouteTable.Route best = RouteTable.bestRouteTo(r, LL2, false);
        assertEquals("172.29.1.0/24 dev eth1", best.toString());
        assertEquals("android", best.source);
        assertEquals("172.29.0.0/16 dev eth0", RouteTable.bestRouteTo(r, LL1, false).toString());
        assertEquals(0, r.get(0).gateway);
        assertEquals("0.0.0.0/0 via 192.168.49.1 dev wlan0", r.get(2).toString());
        assertEquals(32, RouteTable.of("eth1", LL2, 40, null, "android").prefixLength());   // clamped
    }

    // ------------------------------------------------------------------------------------------------ LinkDiagnosis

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

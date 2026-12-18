package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.nio.charset.StandardCharsets;
import java.util.Arrays;

import org.junit.Test;

/**
 * Tests the plain-Java text helpers of the bench OpModes: {@link ResultsJson} (fields of a Limelight /results reply),
 * {@link HttpReply} (our own HTTP/1.0 GET and its reply) and {@link BenchNet} (subnets, signature, short text).
 */
public class BenchTextTest {
    /** A shortened Limelight 3A /results reply: nested objects and arrays use the same key names as the outer object. */
    private static final String RESULTS = "{\"Barcode\":[],\"Fiducial\":[{\"fID\":31,\"ts\":5,\"pID\":9,\"tx\":-3.5},"
            + "{\"fID\":32,\"tx\":2.0,\"note\":\"a } and a ] and \\\" in a string\"}],"
            + "\"botpose\":[1.0,2.0,0,0,0,90.0],\"cl\": 11.25 ,\"pID\":0,\"pTYPE\":\"pipe_fiducial\",\"tl\":3.5,"
            + "\"ts\":123456.75,\"v\":1,\"valid\":true,\"empty\":null,\"PythonOut\":[]}";

    // ------------------------------------------------------------------------------------------------ ResultsJson

    /** Situation: the reply above. Expected: the OUTER ts, pID, cl, tl, v; the ones inside Fiducial are not read. */
    @Test
    public void readsTheTopLevelNumbersOnly() {
        assertEquals(123456.75, ResultsJson.number(RESULTS, "ts"), 0);
        assertEquals(0, ResultsJson.number(RESULTS, "pID"), 0);
        assertEquals(11.25, ResultsJson.number(RESULTS, "cl"), 0);
        assertEquals(3.5, ResultsJson.number(RESULTS, "tl"), 0);
        assertEquals(1, ResultsJson.number(RESULTS, "v"), 0);
        assertEquals(1, ResultsJson.number(RESULTS, "valid"), 0);
        assertTrue(Double.isNaN(ResultsJson.number(RESULTS, "tx")));          // only inside Fiducial
        assertTrue(Double.isNaN(ResultsJson.number(RESULTS, "empty")));
        assertTrue(Double.isNaN(ResultsJson.number(RESULTS, "pTYPE")));        // a string
        assertTrue(Double.isNaN(ResultsJson.number(RESULTS, "missing")));
    }

    /** Situation: arrays of the reply. Expected: their lengths; strings with brackets inside do not confuse the count. */
    @Test
    public void countsTopLevelArrays() {
        assertEquals(2, ResultsJson.arrayLength(RESULTS, "Fiducial"));
        assertEquals(6, ResultsJson.arrayLength(RESULTS, "botpose"));
        assertEquals(0, ResultsJson.arrayLength(RESULTS, "Barcode"));
        assertEquals(0, ResultsJson.arrayLength(RESULTS, "PythonOut"));
        assertEquals(-1, ResultsJson.arrayLength(RESULTS, "ts"));
        assertEquals(-1, ResultsJson.arrayLength(RESULTS, "nothing"));
        assertEquals(-1, ResultsJson.arrayLength("{\"a\":[1,2", "a"));
    }

    /** Situation: broken or empty text. Expected: NaN, -1 and false, never an exception. */
    @Test
    public void badTextNeverThrows() {
        for (String bad : new String[]{null, "", "   ", "[1,2]", "{\"ts\":", "{\"ts\":\"abc", "{\"ts\":--1}", "<html>"}) {
            assertTrue(String.valueOf(bad), Double.isNaN(ResultsJson.number(bad, "ts")));
            assertEquals(String.valueOf(bad), -1, ResultsJson.arrayLength(bad, "ts"));
        }
        assertFalse(ResultsJson.looksLikeObject(null));
        assertFalse(ResultsJson.looksLikeObject("<html>"));
        assertTrue(ResultsJson.looksLikeObject("  {}"));
    }

    // ------------------------------------------------------------------------------------------------ HttpReply

    private static byte[] bytes(String s) {
        return s.getBytes(StandardCharsets.UTF_8);
    }

    private static HttpReply parse(String s) {
        byte[] b = bytes(s);
        return HttpReply.parse(b, b.length);
    }

    /** Situation: the request for /results. Expected: one HTTP/1.0 GET with Host and Connection: close, ending in a blank line. */
    @Test
    public void theRequestIsOnePlainGet() {
        String r = new String(HttpReply.request("172.29.1.1", 5807, "/results"), StandardCharsets.US_ASCII);
        assertTrue(r, r.startsWith("GET /results HTTP/1.0\r\n"));
        assertTrue(r, r.contains("\r\nHost: 172.29.1.1:5807\r\n"));
        assertTrue(r, r.contains("\r\nConnection: close\r\n"));
        assertTrue(r, r.endsWith("\r\n\r\n"));
    }

    /** Situation: a reply with Content-Length, one without, and one with LF-only line ends. Expected: code and body. */
    @Test
    public void readsPlainReplies() {
        HttpReply a = parse("HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: 9\r\n\r\n{\"ts\":1}xtra");
        assertTrue(a.ok());
        assertEquals("{\"ts\":1}x", a.body);
        assertEquals("", a.error);
        HttpReply b = parse("HTTP/1.0 200 OK\r\n\r\n{\"ts\":2}");
        assertEquals("{\"ts\":2}", b.body);
        HttpReply c = parse("HTTP/1.0 404 Not Found\nServer: x\n\nnope");
        assertEquals(404, c.code);
        assertFalse(c.ok());
        assertEquals("nope", c.body);
    }

    /** Situation: a chunked body in two chunks (one with an extension). Expected: the chunks joined. */
    @Test
    public void joinsAChunkedBody() {
        HttpReply r = parse("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n5\r\n{\"ts\"\r\n4;x=y\r\n:42}\r\n0\r\n\r\n");
        assertTrue(r.ok());
        assertEquals("{\"ts\":42}", r.body);
        assertEquals("", r.error);
        assertEquals(42, ResultsJson.number(r.body, "ts"), 0);
    }

    /** Situation: cut-short and garbage replies. Expected: code -1 (or the code with an error) and a reason, no exception. */
    @Test
    public void badRepliesGiveAReason() {
        HttpReply empty = HttpReply.parse(new byte[0], 0);
        assertEquals(-1, empty.code);
        assertFalse(empty.error.isEmpty());
        assertEquals(-1, parse("HTTP/1.1 200 OK\r\nContent-Length: 5").code);          // no end of headers
        assertEquals(-1, parse("hello\r\n\r\nbody").code);                             // no status line
        assertEquals(-1, parse("HTTP/1.1 abc OK\r\n\r\n").code);
        HttpReply shortBody = parse("HTTP/1.1 200 OK\r\nContent-Length: 50\r\n\r\n{\"ts\":1}");
        assertEquals(200, shortBody.code);
        assertTrue(shortBody.error, shortBody.error.startsWith("body cut short"));
        HttpReply shortChunk = parse("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nA\r\n{\"ts\"");
        assertEquals("{\"ts\"", shortChunk.body);
        assertEquals("chunk cut short", shortChunk.error);
        assertEquals("bad chunk size: zz", parse("HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n").error);
    }

    /**
     * Situation: replies read bit by bit from a socket the camera may keep open (keep-alive). Expected: complete as soon as the
     * Content-Length bytes or the size-0 chunk are in; -1 before that, and always -1 for a reply that ends only at the close.
     */
    @Test
    public void knowsWhenAReplyIsComplete() {
        String plain = "HTTP/1.1 200 OK\r\nContent-Length: 8\r\nConnection: keep-alive\r\n\r\n{\"ts\":1}";
        byte[] p = bytes(plain + "NEXT");
        assertEquals(plain.length(), HttpReply.completeLength(p, p.length));
        assertEquals(-1, HttpReply.completeLength(p, plain.length() - 1));        // last body byte missing
        assertEquals(-1, HttpReply.completeLength(p, 20));                        // headers not done
        String chunked = "HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\n\r\n5\r\n{\"ts\"\r\n4\r\n:42}\r\n0\r\n";
        byte[] c = bytes(chunked + "\r\n");
        assertEquals(chunked.length(), HttpReply.completeLength(c, c.length));
        assertEquals(-1, HttpReply.completeLength(c, chunked.length() - 3));      // size-0 line not in yet
        byte[] open = bytes("HTTP/1.0 200 OK\r\n\r\n{\"ts\":2}");
        assertEquals(-1, HttpReply.completeLength(open, open.length));            // no length: only the close ends it
        assertEquals(-1, HttpReply.completeLength(new byte[0], 0));
        assertEquals(-1, HttpReply.completeLength(null, 5));
    }

    // ------------------------------------------------------------------------------------------------ BenchNet

    /** Situation: the Limelight addresses. Expected: same /24 only for the same first three octets; bad text is never a match. */
    @Test
    public void comparesSlash24Subnets() {
        assertTrue(BenchNet.sameSlash24("172.29.1.1", "172.29.1.2"));
        assertFalse(BenchNet.sameSlash24("172.29.1.1", "172.29.0.1"));
        assertFalse(BenchNet.sameSlash24("172.29.1.1", "fe80::1"));
        assertFalse(BenchNet.sameSlash24(null, "172.29.1.1"));
        assertFalse(BenchNet.sameSlash24("172.29.1.256", "172.29.1.1"));
        assertArrayEquals(new int[]{172, 29, 1, 1}, BenchNet.octets(" 172.29.1.1 "));
        assertNull(BenchNet.octets("172.29.1"));
        assertNull(BenchNet.octets("172.29.1.1.5"));
        assertNull(BenchNet.octets("a.b.c.d"));
        assertEquals("172.29.1.x", BenchNet.slash24Text("172.29.1.1"));
        assertEquals("nope", BenchNet.slash24Text("nope"));
    }

    /** Situation: a listing, the same lines in another order, and one changed line. Expected: same, same, different signature. */
    @Test
    public void theSignatureIgnoresOrderButNotChanges() {
        String a = BenchNet.signature(Arrays.asList("eth0 UP 172.29.0.2/24", "wlan0 UP 192.168.43.1/24"));
        String b = BenchNet.signature(Arrays.asList("wlan0 UP 192.168.43.1/24", "eth0 UP 172.29.0.2/24"));
        String c = BenchNet.signature(Arrays.asList("eth0 UP 172.29.0.2/24", "wlan0 UP 192.168.43.1/24", "eth1 UP 172.29.1.2/24"));
        assertEquals(a, b);
        assertFalse(a.equals(c));
        assertEquals(8, a.length());
    }

    /** Situation: the same IPv6 route a minute apart, and a policy rule. Expected: the expires countdown is dropped, nothing else. */
    @Test
    public void routeLinesDropOnlyTheCountdown() {
        String a = BenchNet.stableRouteLine("fe80::/64 dev wlan0 table wlan0 proto kernel metric 256 expires 1799sec pref medium");
        String b = BenchNet.stableRouteLine("fe80::/64 dev wlan0 table wlan0 proto kernel metric 256 expires 1739sec pref medium");
        assertEquals("fe80::/64 dev wlan0 table wlan0 proto kernel metric 256 pref medium", a);
        assertEquals(a, b);
        assertEquals("10000: from all fwmark 0xc0000/0xd0000 lookup legacy_system",
                BenchNet.stableRouteLine("10000: from all fwmark 0xc0000/0xd0000 lookup legacy_system"));
        assertEquals("", BenchNet.stableRouteLine(null));
    }

    /** Situation: long, multi-line and null text, and an exception. Expected: one short line; "Class: message". */
    @Test
    public void shortTextForScreenAndLog() {
        assertEquals("abc", BenchNet.clip("abc", 10));
        assertEquals("abcd...", BenchNet.clip("abcdefghij", 7));
        assertEquals("a b", BenchNet.clip("a\nb", 10));
        assertEquals("", BenchNet.clip(null, 10));
        assertEquals("ab", BenchNet.clip("abcdef", 2));
        assertEquals("IllegalStateException: boom", BenchNet.describe(new IllegalStateException("boom")));
        assertEquals("RuntimeException", BenchNet.describe(new RuntimeException()));
        assertEquals("", BenchNet.describe(null));
    }
}

package org.firstinspires.ftc.teamcode.logic.bench;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.io.File;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import org.junit.Test;

/**
 * Tests the plain-Java parts of "Bench: Python Pipeline (FL-CP-2)": {@link LlPythonUnpacker} (the SnapScript's packed llpython
 * array), {@link ResultsJson#numbers} (the whole PythonOut array from /results), {@link PythonLengthSweep} (the length-cap sweep)
 * and {@link DetectionMark} (one distance mark). One test also reads the SnapScript as text, so its layout cannot drift.
 */
public class PythonPipelineTest {
    private static final double EPS = 1e-9;
    /** Lengths of the sweep, as Bench.PY_SWEEP_LENGTHS. */
    private static final int[] SWEEP = {8, 16, 32, 64, 98, 99, 128, 256, 512};

    /** Packs like pack() in limelight/snapscript/biobuzz_rear_balls.py: balls {cls, tx, ty, w, h, count}, signs {color, tx, ty, w, h}. */
    private static double[] pack(double[][] balls, double[][] signs, double flowerPx, double flowerBlobs, double procMs) {
        double[] out = new double[1 + 1 + 12 * 6 + 1 + 4 * 5 + 3];
        out[0] = 1;
        int nb = Math.min(balls.length, 12);
        out[1] = nb;
        for (int i = 0; i < nb; i++) {
            System.arraycopy(balls[i], 0, out, 2 + i * 6, 6);
        }
        int base = 2 + 12 * 6;
        int ns = Math.min(signs.length, 4);
        out[base] = ns;
        for (int i = 0; i < ns; i++) {
            System.arraycopy(signs[i], 0, out, base + 1 + i * 5, 5);
        }
        out[out.length - 3] = flowerPx;
        out[out.length - 2] = flowerBlobs;
        out[out.length - 1] = procMs;
        return out;
    }

    private static double[] sample() {
        return pack(new double[][]{{1, -3.5, -8.25, 34, 33, 1}, {3, 10.0, -12.0, 41, 40, 2}, {2, 0.5, -2.0, 18, 17, 1}},
                new double[][]{{1, 4.0, 1.5, 27, 12}}, 1520, 3, 12.75);
    }

    private static double[] ramp(int n) {
        double[] a = new double[n];
        for (int i = 0; i < n; i++) {
            a[i] = i;
        }
        return a;
    }

    /** The SDK's getPythonOutput(): the camera's array padded or cut to 32 (LLResult source, SDK 12.0). */
    private static double[] sdk(double[] camera) {
        double[] a = new double[32];
        System.arraycopy(camera, 0, a, 0, Math.min(32, camera.length));
        return a;
    }

    // ------------------------------------------------------------------------------------------------ LlPythonUnpacker

    /** Situation: the layout constants. Expected: 1 + 1 + 72 + 1 + 20 + 3 = 98, and the index of every block as plan 2.1 says. */
    @Test
    public void theLayoutIs98Numbers() {
        assertEquals(98, LlPythonUnpacker.LENGTH);
        assertEquals(2, LlPythonUnpacker.FIRST_BALL);
        assertEquals(74, LlPythonUnpacker.N_SIGN);
        assertEquals(75, LlPythonUnpacker.FIRST_SIGN);
        assertEquals(95, LlPythonUnpacker.FLOWER_PX);
        assertEquals(97, LlPythonUnpacker.PROC_MS);
    }

    /** Situation: 3 balls, 1 sign and the FLOWER numbers packed the way the script does. Expected: every number back in place. */
    @Test
    public void aPackedSampleUnpacksExactly() {
        LlPythonUnpacker.Frame f = LlPythonUnpacker.unpack(sample());
        assertTrue(f.problem, f.ok());
        assertEquals(3, f.balls.size());
        LlPythonUnpacker.Ball b = f.balls.get(1);
        assertEquals(LlPythonUnpacker.NECTAR_BLUE, b.cls);
        assertEquals(10.0, b.txDeg, EPS);
        assertEquals(-12.0, b.tyDeg, EPS);
        assertEquals(41, b.wPx, EPS);
        assertEquals(40, b.hPx, EPS);
        assertEquals(2, b.countEst);
        assertEquals("POLLEN tx -3.5 ty -8.3 w 34 h 33 x1", f.balls.get(0).describe());
        assertEquals(1, f.signs.size());
        assertEquals("SIGN_RED tx 4.0 ty 1.5 w 27 h 12", f.signs.get(0).describe());
        assertEquals(1520, f.flowerColoredPx, EPS);
        assertEquals(3, f.flowerBlobs, EPS);
        assertEquals(12.75, f.procMs, EPS);
        assertEquals(1, f.count(LlPythonUnpacker.POLLEN));
        assertEquals(1, f.count(LlPythonUnpacker.NECTAR_RED));
        assertEquals(1, f.signCount(LlPythonUnpacker.SIGN_RED));
        assertEquals(0, f.signCount(LlPythonUnpacker.SIGN_BLUE));
        assertEquals(18, f.biggest(LlPythonUnpacker.NECTAR_RED).wPx, EPS);
        assertNull(f.biggestSign(LlPythonUnpacker.SIGN_BLUE));
    }

    /** Situation: 14 balls and 6 signs found. Expected: the script keeps 12 and 4; the array is still 98 and reads back. */
    @Test
    public void moreThan12BallsAreCutTo12() {
        double[][] balls = new double[14][];
        for (int i = 0; i < balls.length; i++) {
            balls[i] = new double[]{1 + i % 3, i, -i, 40 - i, 40 - i, 1};
        }
        double[][] signs = new double[6][];
        for (int i = 0; i < signs.length; i++) {
            signs[i] = new double[]{1 + i % 2, i, 0, 30, 10};
        }
        LlPythonUnpacker.Frame f = LlPythonUnpacker.unpack(pack(balls, signs, 0, 0, 5));
        assertTrue(f.problem, f.ok());
        assertEquals(12, f.balls.size());
        assertEquals(4, f.signs.size());
        assertEquals(11.0, f.balls.get(11).txDeg, EPS);
    }

    /** Situation: nothing in view. Expected: a good frame with no balls or signs. */
    @Test
    public void anEmptySceneIsGood() {
        LlPythonUnpacker.Frame f = LlPythonUnpacker.unpack(pack(new double[0][], new double[0][], 0, 0, 4.5));
        assertTrue(f.ok());
        assertEquals(0, f.balls.size());
        assertNull(f.biggest(LlPythonUnpacker.POLLEN));
    }

    /** Situation: zero padding after the 98 numbers, then a non-zero number there. Expected: the first is good, the second is not. */
    @Test
    public void zeroPaddingIsAllowedButExtraNumbersAreNot() {
        double[] padded = new double[128];
        System.arraycopy(sample(), 0, padded, 0, 98);
        assertTrue(LlPythonUnpacker.unpack(padded).ok());
        padded[100] = 7;
        assertEquals("length 128 (want 98)", LlPythonUnpacker.unpack(padded).problem);
    }

    /** Situation: broken arrays. Expected: each named, never an exception, and no balls trusted. */
    @Test
    public void badArraysAreNamed() {
        assertEquals("no array", LlPythonUnpacker.unpack(null).problem);
        assertEquals("no array", LlPythonUnpacker.unpack(new double[0]).problem);
        assertEquals("length 32 (want 98)", LlPythonUnpacker.unpack(sdk(sample())).problem);   // what getPythonOutput() gives
        double[] a = sample();
        a[0] = 2;
        assertEquals("version 2 (want 1)", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[1] = 13;
        assertEquals("nBall 13", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[1] = 2.5;
        assertEquals("nBall 2.5", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[LlPythonUnpacker.N_SIGN] = 5;
        assertEquals("nSign 5", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[LlPythonUnpacker.FIRST_BALL + 6] = 4;
        assertEquals("ball 1 class 4", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[LlPythonUnpacker.FIRST_SIGN] = 0;
        assertEquals("sign 0 color 0", LlPythonUnpacker.unpack(a).problem);
        a = sample();
        a[50] = Double.NaN;
        LlPythonUnpacker.Frame f = LlPythonUnpacker.unpack(a);
        assertEquals("not a number at 50", f.problem);
        assertEquals(0, f.balls.size());
        assertTrue(Double.isNaN(f.procMs));
        assertEquals("length 8 (want 98)", LlPythonUnpacker.unpack(ramp(8)).problem);   // a length-test answer
    }

    /** Situation: length-test answers, whole or padded by the SDK, and a normal array. Expected: the ramp length of each. */
    @Test
    public void rampLengthReadsTheLengthTestAnswer() {
        assertEquals(98, LlPythonUnpacker.rampLength(ramp(98)));
        assertTrue(LlPythonUnpacker.isRamp(ramp(98)));
        assertEquals(8, LlPythonUnpacker.rampLength(sdk(ramp(8))));       // padded with 0 to 32
        assertFalse(LlPythonUnpacker.isRamp(sdk(ramp(8))));
        assertEquals(32, LlPythonUnpacker.rampLength(sdk(ramp(512))));    // cut to 32
        assertEquals(0, LlPythonUnpacker.rampLength(sample()));           // starts with the version, 1
        assertEquals(0, LlPythonUnpacker.rampLength(null));
        assertFalse(LlPythonUnpacker.isRamp(new double[0]));
        assertFalse(LlPythonUnpacker.isRamp(null));
    }

    /** Situation: the inputs for the FLOWER box and a length test. Expected: 8 numbers, the box in 0-3, the length in 4. */
    @Test
    public void inputsPutTheBoxAndTheLengthTestInPlace() {
        assertArrayEquals(new double[]{-5, 2, 5, -3, 98, 0, 0, 0}, LlPythonUnpacker.inputs(-5, 2, 5, -3, 98), EPS);
        assertArrayEquals(new double[8], LlPythonUnpacker.inputs(0, 0, 0, 0, -1), EPS);
    }

    /** Situation: the SnapScript read as text. Expected: its layout constants and ids are the ones this reader uses. */
    @Test
    public void theSnapScriptUsesTheSameLayout() throws IOException {
        String py = readRepoFile("limelight/snapscript/biobuzz_rear_balls.py");
        assertEquals(LlPythonUnpacker.VERSION, pyInt(py, "VERSION"));
        assertEquals(LlPythonUnpacker.MAX_BALLS, pyInt(py, "MAX_BALLS"));
        assertEquals(LlPythonUnpacker.BALL_FIELDS, pyInt(py, "BALL_FIELDS"));
        assertEquals(LlPythonUnpacker.MAX_SIGNS, pyInt(py, "MAX_SIGNS"));
        assertEquals(LlPythonUnpacker.SIGN_FIELDS, pyInt(py, "SIGN_FIELDS"));
        assertEquals(LlPythonUnpacker.POLLEN, pyInt(py, "POLLEN"));
        assertEquals(LlPythonUnpacker.NECTAR_RED, pyInt(py, "NECTAR_RED"));
        assertEquals(LlPythonUnpacker.NECTAR_BLUE, pyInt(py, "NECTAR_BLUE"));
        assertEquals(LlPythonUnpacker.SIGN_RED, pyInt(py, "SIGN_RED"));
        assertEquals(LlPythonUnpacker.SIGN_BLUE, pyInt(py, "SIGN_BLUE"));
        assertEquals(LlPythonUnpacker.LENGTH_TEST_INPUT, pyInt(py, "LENGTH_TEST_INPUT"));
        assertTrue("LENGTH formula", py.contains("LENGTH = 1 + 1 + MAX_BALLS * BALL_FIELDS + 1 + MAX_SIGNS * SIGN_FIELDS + 3"));
        assertTrue("signature", py.contains("def runPipeline(image, llrobot):"));
    }

    // ------------------------------------------------------------------------------------------------ ResultsJson.numbers

    /** Situation: a /results reply with a PythonOut array. Expected: all its numbers; missing, nested or text arrays give null. */
    @Test
    public void readsTheWholePythonOutArray() {
        String json = "{\"Fiducial\":[{\"PythonOut\":[9]}],\"PythonOut\":[1.0, 3, -2.5e1, 0],\"pID\":2,\"ts\":5.5,\"e\":[],"
                + "\"nested\":[[1,2],[3]],\"words\":[\"a]\"]}";
        assertArrayEquals(new double[]{1, 3, -25, 0}, ResultsJson.numbers(json, "PythonOut"), EPS);
        assertArrayEquals(new double[0], ResultsJson.numbers(json, "e"), EPS);
        assertNull(ResultsJson.numbers(json, "nested"));
        assertNull(ResultsJson.numbers(json, "words"));
        assertNull(ResultsJson.numbers(json, "ts"));
        assertNull(ResultsJson.numbers(json, "missing"));
        assertNull(ResultsJson.numbers(null, "PythonOut"));
        assertNull(ResultsJson.numbers("{\"PythonOut\":[1,2", "PythonOut"));
    }

    // ------------------------------------------------------------------------------------------------ PythonLengthSweep

    /** Situation: every length arrives whole in the JSON; the SDK cuts at 32. Expected: "no cap up to 512", 98 fits, SDK 32. */
    @Test
    public void noCapUpTo512() {
        PythonLengthSweep s = new PythonLengthSweep(SWEEP, 0, 2);
        while (!s.done()) {
            int n = s.asked();
            assertTrue(s.offer(ramp(n), LlPythonUnpacker.rampLength(sdk(ramp(n)))));
        }
        assertEquals("no cap up to 512", s.capText());
        assertEquals("", s.problem(98));
        assertEquals(512, s.longestJson());
        assertEquals(32, s.longestSdk());
        assertEquals("N 98: json 98, sdk 32", s.line(4));
        assertEquals("N 8: json 8, sdk 8", s.line(0));
    }

    /**
     * Situation: the camera cuts arrays at 64. After each request 2 frames still hold the length before (skipped), then a normal
     * array, then the answer. Expected: cap 64 found after 3 equal frames, so 98 does NOT fit.
     */
    @Test
    public void aCapAt64IsFoundAndFailsThe98Layout() {
        PythonLengthSweep s = new PythonLengthSweep(SWEEP, 2, 3);
        int before = 0;
        while (!s.done()) {
            int n = s.asked();
            int got = Math.min(n, 64);
            assertFalse(s.offer(ramp(Math.max(1, before)), 0));   // skipped
            assertFalse(s.offer(ramp(Math.max(1, before)), 0));   // skipped
            assertFalse(s.offer(new double[0], 0));                // not a ramp: ignored
            boolean decided = s.offer(ramp(got), 0);
            if (got < n) {
                assertFalse("a short ramp needs 3 frames", decided);
                assertFalse(s.offer(ramp(got), 0));
                decided = s.offer(ramp(got), 0);
            }
            assertTrue("step for N " + n, decided);
            before = got;
        }
        assertEquals("cap 64", s.capText());
        assertEquals("cap 64 < 98", s.problem(98));
        assertEquals("N 98: json 64, sdk 0 CUT", s.line(4));
        assertEquals(64, s.longestJson());
    }

    /** Situation: the script never answers the two longest lengths. Expected: they are named, and the rest still count. */
    @Test
    public void unansweredStepsAreNamed() {
        PythonLengthSweep s = new PythonLengthSweep(SWEEP, 0, 1);
        for (int i = 0; i < SWEEP.length - 2; i++) {
            assertTrue(s.offer(ramp(s.asked()), 32));
        }
        s.timeout();
        s.timeout();
        assertTrue(s.done());
        assertFalse(s.offer(ramp(8), 8));
        assertEquals("no cap up to 128; no answer at 256, 512", s.capText());
        assertEquals("", s.problem(98));
        assertEquals("N 512: NO ANSWER", s.line(8));

        PythonLengthSweep none = new PythonLengthSweep(new int[]{8, 98}, 0, 1);
        none.timeout();
        none.timeout();
        assertEquals("no answer", none.capText());
        assertEquals("no answer", none.problem(98));
    }

    // ------------------------------------------------------------------------------------------------ DetectionMark

    /** Situation: 4 frames at 2 m, POLLEN in 3 (w 22, 24, 23), a red sign in 1, and one bad frame. Expected: counts and sizes. */
    @Test
    public void aMarkCountsEachKindOfTarget() {
        DetectionMark m = new DetectionMark(2.0);
        m.add(LlPythonUnpacker.unpack(pack(new double[][]{{1, 1, -5, 22, 21, 1}, {1, 9, -9, 10, 10, 1}}, new double[0][], 0, 0, 10)));
        m.add(LlPythonUnpacker.unpack(pack(new double[][]{{1, 1, -5, 24, 23, 1}}, new double[][]{{1, 3, 1, 27, 12}}, 0, 0, 10)));
        m.add(LlPythonUnpacker.unpack(pack(new double[][]{{1, 1, -5, 23, 22, 1}}, new double[0][], 0, 0, 10)));
        m.add(LlPythonUnpacker.unpack(pack(new double[0][], new double[0][], 0, 0, 10)));
        m.add(LlPythonUnpacker.unpack(ramp(8)));   // bad: ignored
        m.add(null);
        assertEquals(4, m.frames());
        assertEquals(3, m.seen(0));
        assertEquals(0, m.seen(1));
        assertEquals(1, m.seen(3));
        assertEquals(23.0, m.meanWidthPx(0), EPS);
        assertTrue(Double.isNaN(m.meanWidthPx(2)));
        assertEquals("2.0 m POLLEN seen 3/4 w 23.0 sd 1.0 h 22.0 px tx 1.0 ty -5.0 deg most 2", m.line(0));
        assertEquals("2.0 m NECTAR_BLUE seen 0/4", m.line(2));
        assertEquals("SIGN_RED", DetectionMark.kindName(3));
        assertEquals("2 m: P 3 w23  R 0  B 0  Sr 1 w27  Sb 0 /4", m.shortText());
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static int pyInt(String py, String name) {
        Matcher m = Pattern.compile("(?m)^" + name + " = (\\d+)").matcher(py);
        assertTrue(name + " not found in the SnapScript", m.find());
        return Integer.parseInt(m.group(1));
    }

    /** A repo file as text (Gradle starts in TeamCode, an IDE may start in the repository root). */
    private static String readRepoFile(String relative) throws IOException {
        File a = new File("../" + relative);
        File use = a.exists() ? a : new File(relative);
        return new String(Files.readAllBytes(use.toPath()), StandardCharsets.UTF_8);
    }
}

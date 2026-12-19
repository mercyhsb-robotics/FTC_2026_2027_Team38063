package org.firstinspires.ftc.teamcode.logic.text;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import java.util.Arrays;
import java.util.List;

import org.junit.Test;

/** Tests {@link ScreenText}: lines that fit the Driver Hub in landscape. */
public class ScreenTextTest {

    private static String repeat(String s, int n) {
        StringBuilder b = new StringBuilder();
        for (int i = 0; i < n; i++) {
            b.append(s);
        }
        return b.toString();
    }

    /** Situation: a short text. Expected: one line, unchanged. */
    @Test
    public void aShortTextStaysOneLine() {
        assertEquals(Arrays.asList("About 26 s, 28 points"), ScreenText.wrap("About 26 s, 28 points"));
        assertEquals(Arrays.asList(""), ScreenText.wrap(null));
    }

    /** Situation: a route name of 55 characters. Expected: two lines, broken after a comma, the second indented. */
    @Test
    public void aLongTextBreaksAfterACommaAndTheNextLineIsIndented() {
        List<String> lines = ScreenText.wrap("Route 1/12: SHOOT 4, SIDE FLOWER, SHOOT 4, FLOWER, PARK");
        assertEquals(Arrays.asList("Route 1/12: SHOOT 4, SIDE FLOWER, SHOOT 4,", "  FLOWER, PARK"), lines);
        assertEquals(Arrays.asList("Start C1: Front on audience wall,", "  centered on C1"),
                ScreenText.wrap("Start C1: Front on audience wall, centered on C1"));
    }

    /** Situation: no comma, a word longer than a line. Expected: breaks at a space, then inside the word; every line fits. */
    @Test
    public void everyLineFitsWhateverTheText() {
        String[] texts = {"settings edited after INIT are invalid: [Shooter.SHOT_TABLE row 3 is {0, 1300}: a range of 0 in]",
                repeat("x", 100), repeat("word ", 30)};
        for (String text : texts) {
            List<String> lines = ScreenText.wrap(text);
            assertTrue(text, lines.size() > 1);
            for (String line : lines) {
                assertTrue(line.length() + ": " + line, line.length() <= ScreenText.MAX);
            }
            StringBuilder back = new StringBuilder();
            for (String line : lines) {
                back.append(line.startsWith(ScreenText.MORE) ? line.substring(ScreenText.MORE.length()) : line);
            }
            assertEquals("nothing lost but spaces", text.replace(" ", ""), back.toString().replace(" ", ""));
        }
    }

    /** Situation: a live value that may be long. Expected: cut to the limit, marked with "~". */
    @Test
    public void fitCutsAndMarks() {
        assertEquals("Step 3/12: SHOOT", ScreenText.fit("Step 3/12: SHOOT"));
        String cut = ScreenText.fit(repeat("y", 60));
        assertEquals(ScreenText.MAX, cut.length());
        assertTrue(cut, cut.endsWith("~"));
    }

    /** Situation: settings warnings. Expected: a count on the screen (the texts go to the match log); none = no line. */
    @Test
    public void settingsWarningsAreACount() {
        assertNull(ScreenText.settingsLine(0));
        assertEquals("SETTINGS: 1 warning (match log)", ScreenText.settingsLine(1));
        assertEquals("SETTINGS: 12 warnings (match log)", ScreenText.settingsLine(12));
        assertTrue(("MANUAL " + ScreenText.settingsLine(99)).length() <= ScreenText.MAX);
    }
}

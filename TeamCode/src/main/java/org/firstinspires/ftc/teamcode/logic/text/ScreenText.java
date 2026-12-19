package org.firstinspires.ftc.teamcode.logic.text;

import java.util.ArrayList;
import java.util.List;

/**
 * Driver Station screen text rules. The Driver Hub in landscape fits about 47 characters on a line and shows about 13 lines below
 * its own warnings, so every OpMode line is at most {@link #MAX} characters: one fact per line, the most important first, details
 * in the match log. Pure Java, so tests can check the lines.
 */
public final class ScreenText {
    /** The longest Driver Station line (characters). */
    public static final int MAX = 42;
    /** The start of a line that goes on from the line above. */
    public static final String MORE = "  ";

    private ScreenText() {
    }

    /**
     * {@code text} in lines of at most {@link #MAX} characters, the later ones starting with {@link #MORE}. Breaks after a ", "
     * or "; " if it can, else at a space, else in the middle of a word. Empty text gives one empty line.
     */
    public static List<String> wrap(String text) {
        List<String> out = new ArrayList<String>();
        String rest = text == null ? "" : text;
        String lead = "";
        while (lead.length() + rest.length() > MAX) {
            int room = MAX - lead.length();
            int cut = lastBreak(rest, room);
            out.add(lead + rest.substring(0, cut).trim());
            rest = rest.substring(cut).trim();
            lead = MORE;
        }
        out.add(lead + rest);
        return out;
    }

    /** Where to break {@code s} to keep at most {@code room} characters: after the last ", " / "; ", else the last space, else room. */
    private static int lastBreak(String s, int room) {
        int best = -1;
        for (int i = 1; i <= room && i < s.length(); i++) {
            char c = s.charAt(i);
            char before = s.charAt(i - 1);
            if (c == ' ' && (before == ',' || before == ';')) {
                best = i;
            }
        }
        if (best > room / 3) {
            return best;
        }
        int space = s.lastIndexOf(' ', room);
        return space > 0 ? space : room;
    }

    /** {@code text} cut to {@link #MAX} characters (the last one "~" if it was cut). For live values only; never for a fact the team needs. */
    public static String fit(String text) {
        if (text == null) {
            return "";
        }
        return text.length() <= MAX ? text : text.substring(0, MAX - 1) + "~";
    }

    /** "SETTINGS: 2 warnings (match log)" for a settings check with warnings; null with none. */
    public static String settingsLine(int warnings) {
        if (warnings <= 0) {
            return null;
        }
        return "SETTINGS: " + warnings + " warning" + (warnings == 1 ? "" : "s") + " (match log)";
    }
}

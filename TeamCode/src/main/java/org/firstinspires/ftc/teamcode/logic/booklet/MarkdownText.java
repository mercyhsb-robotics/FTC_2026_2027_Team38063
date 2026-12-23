package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** The bit of Markdown the booklet prints: a README section and one line of text as print HTML. */
final class MarkdownText {
    private MarkdownText() {
    }

    /**
     * The text under heading {@code title} ("### Before every match" -> "Before every match") up to the next heading of the same or a
     * higher level. Throws if the heading is missing, so a renamed README section fails the booklet build instead of printing nothing.
     */
    static String section(String markdown, String title) {
        String[] lines = markdown.replace("\r\n", "\n").split("\n", -1);
        int start = -1;
        int level = 0;
        for (int i = 0; i < lines.length; i++) {
            int lv = headingLevel(lines[i]);
            if (lv > 0 && lines[i].substring(lv).trim().equals(title)) {
                start = i + 1;
                level = lv;
                break;
            }
        }
        if (start < 0) {
            throw new IllegalArgumentException("heading not found: " + title);
        }
        StringBuilder sb = new StringBuilder();
        boolean fence = false;
        for (int i = start; i < lines.length; i++) {
            if (lines[i].startsWith("```")) {
                fence = !fence;
            }
            int lv = fence ? 0 : headingLevel(lines[i]);
            if (lv > 0 && lv <= level) {
                break;
            }
            sb.append(lines[i]).append('\n');
        }
        return sb.toString();
    }

    private static int headingLevel(String line) {
        int n = 0;
        while (n < line.length() && line.charAt(n) == '#') {
            n++;
        }
        return n > 0 && n <= 6 && line.length() > n && line.charAt(n) == ' ' ? n : 0;
    }

    private static final Pattern LINK = Pattern.compile("\\[([^\\]]*)\\]\\([^)]*\\)");
    private static final Pattern RULES = Pattern.compile(
            "\\s*\\((?:rules? )?[A-Z]\\d{3}(?:\\.[A-Z])?(?:(?:, | and )[A-Z]\\d{3}(?:\\.[A-Z])?)*\\)");
    private static final Pattern CODE = Pattern.compile("`([^`]+)`");
    private static final Pattern BOLD = Pattern.compile("\\*\\*([^*]+)\\*\\*");

    /** One line of Markdown to HTML: plain words for links, no rule numbers, bold, and Driver Station words in a box. */
    static String inline(String md) {
        String t = LINK.matcher(md).replaceAll("$1");
        t = RULES.matcher(t).replaceAll("");
        t = esc(t);
        t = CODE.matcher(t).replaceAll("<span class=\"ds\">$1</span>");
        return BOLD.matcher(t).replaceAll("<b>$1</b>");
    }

    static String esc(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;");
    }
}

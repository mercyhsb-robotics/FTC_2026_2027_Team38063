package org.firstinspires.ftc.teamcode.logic.booklet;

import java.util.ArrayList;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * The little Markdown the booklet copies from README.md and docs/AUTOS.md (their match-day text is the only copy), turned into
 * print HTML: tick-box lists, numbered steps, bullets, tables and paragraphs. Links become plain words, and rule numbers in
 * brackets ("(rule G407)") are left out, so the printed page reads plainly.
 */
final class MarkdownText {
    private MarkdownText() {
    }

    /** How a numbered list prints. */
    enum Numbers {
        /** "1." keeps its number. */
        PLAIN,
        /** Each numbered step also gets a tick box. */
        TICK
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

    /** The text of {@code body} before its first sub-heading. */
    static String intro(String body) {
        StringBuilder sb = new StringBuilder();
        for (String line : body.split("\n", -1)) {
            if (headingLevel(line) > 0) {
                break;
            }
            sb.append(line).append('\n');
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

    private static final Pattern TICK = Pattern.compile("^- \\[[ xX]\\] (.*)$");
    private static final Pattern NUMBERED = Pattern.compile("^(\\d+)\\. (.*)$");
    /** The tick boxes under one step. */
    private static final String SUB_OPEN = "<ul class=\"ticks sub\">";
    private static final String SUB_CLOSE = "</ul>";
    private static final Pattern BULLET = Pattern.compile("^[*-] (.*)$");

    /** Markdown blocks to HTML. Sub-headings are skipped (the booklet writes its own). */
    static String toHtml(String body, Numbers numbers) {
        StringBuilder out = new StringBuilder();
        List<String> lines = new ArrayList<String>();
        for (String l : body.replace("\r\n", "\n").split("\n", -1)) {
            lines.add(l);
        }
        String openList = null;
        StringBuilder item = null;
        boolean fence = false;
        List<String> table = new ArrayList<String>();
        for (int i = 0; i <= lines.size(); i++) {
            String raw = i < lines.size() ? lines.get(i) : "";
            if (raw.startsWith("```")) {
                fence = !fence;
                continue;
            }
            if (fence || headingLevel(raw) > 0) {
                continue;
            }
            String line = raw.trim();
            boolean continuation = raw.startsWith("  ") && !line.isEmpty() && item != null;
            Matcher tick = TICK.matcher(raw);
            Matcher num = NUMBERED.matcher(raw);
            Matcher bul = BULLET.matcher(raw);
            if (line.startsWith("|")) {
                item = closeItem(out, item);
                openList = closeList(out, openList);
                table.add(line);
                continue;
            }
            if (!table.isEmpty()) {
                out.append(table(table));
                table.clear();
            }
            if (continuation) {
                Matcher sub = TICK.matcher(line);
                if (sub.matches()) {
                    // "   - [ ] ..." under a step: a smaller tick box of its own, one line each
                    if (item.indexOf(SUB_OPEN) < 0 || item.lastIndexOf(SUB_CLOSE) > item.lastIndexOf(SUB_OPEN)) {
                        item.append(SUB_OPEN);
                    } else {
                        item.setLength(item.length() - SUB_CLOSE.length());
                    }
                    item.append("<li><span class=\"box\"></span>").append(inline(sub.group(1))).append("</li>").append(SUB_CLOSE);
                } else {
                    item.append(item.toString().endsWith(SUB_CLOSE) ? "" : "<br/>").append(inline(line));
                }
                continue;
            }
            if (line.isEmpty()) {
                item = closeItem(out, item);
                continue;
            }
            String kind;
            String text;
            String number = null;
            if (tick.matches()) {
                kind = "ul class=\"ticks\"";
                text = tick.group(1);
            } else if (num.matches()) {
                kind = numbers == Numbers.TICK ? "ol class=\"ticks\"" : "ol";
                number = num.group(1);
                text = num.group(2);
            } else if (bul.matches()) {
                kind = "ul";
                text = bul.group(1);
            } else {
                item = closeItem(out, item);
                openList = closeList(out, openList);
                out.append("<p>").append(inline(line)).append("</p>\n");
                continue;
            }
            item = closeItem(out, item);
            if (!kind.equals(openList)) {
                openList = closeList(out, openList);
                out.append('<').append(kind).append(">\n");
                openList = kind;
            }
            item = new StringBuilder();
            item.append(kind.contains("ticks") ? "<li><span class=\"box\"></span>" : "<li>");
            if (number != null && kind.contains("ticks")) {
                item.append("<span class=\"num\">").append(number).append(".</span> ");
            }
            item.append(inline(text));
        }
        closeItem(out, item);
        closeList(out, openList);
        return out.toString();
    }

    private static StringBuilder closeItem(StringBuilder out, StringBuilder item) {
        if (item != null) {
            out.append(item).append("</li>\n");
        }
        return null;
    }

    private static String closeList(StringBuilder out, String openList) {
        if (openList != null) {
            out.append("</").append(openList.split(" ")[0]).append(">\n");
        }
        return null;
    }

    /** A Markdown table: the first row is the head, the |---| row is skipped. */
    private static String table(List<String> rows) {
        StringBuilder sb = new StringBuilder("<table class=\"md\">\n");
        boolean head = true;
        for (String row : rows) {
            if (row.matches("^\\|[\\s:|-]+\\|$")) {
                continue;
            }
            String[] cells = row.substring(1, row.length() - (row.endsWith("|") ? 1 : 0)).split("\\|", -1);
            sb.append("<tr>");
            for (String c : cells) {
                sb.append(head ? "<th>" : "<td>").append(inline(c.trim())).append(head ? "</th>" : "</td>");
            }
            sb.append("</tr>\n");
            head = false;
        }
        return sb.append("</table>\n").toString();
    }

    private static final Pattern ONLY_LINK_IN_BRACKETS = Pattern.compile("\\s*\\((?:see )?\\[[^\\]]*\\]\\([^)]*\\)\\)");
    private static final Pattern LINK = Pattern.compile("\\[([^\\]]*)\\]\\([^)]*\\)");
    private static final Pattern RULES = Pattern.compile(
            "\\s*\\((?:rules? )?[A-Z]\\d{3}(?:\\.[A-Z])?(?:(?:, | and )[A-Z]\\d{3}(?:\\.[A-Z])?)*\\)");
    private static final Pattern CODE = Pattern.compile("`([^`]+)`");
    private static final Pattern BOLD = Pattern.compile("\\*\\*([^*]+)\\*\\*");

    /** Links to these README / AUTOS sections point to a booklet page instead: {anchor, words}. */
    private static final String[][] LINKS_TO_PAGES = {
            {"#how-to-pick-a-route", "the questions on the left"},
            {"#partner-teams-routes-", "their PARTNER TEAMS page"},     // whatever the route numbers
            {"#on-the-driver-station", "the Driver Station messages page"},
            {"#waiting-and-stopped", "the Waiting and Stopped table"},
    };
    /** A route id in code style (`self_leave_park`): programmers' words, left out of the print. */
    private static final Pattern ROUTE_ID = Pattern.compile(",?\\s*`[a-z0-9]+(?:_[a-z0-9]+)+`");
    /** A bracket that names a setting in code ("(`Vision.CAMERA_*` settings in `BioBuzzConstants`)"): left out. */
    private static final Pattern SETTING_BRACKET = Pattern.compile("\\s*\\([^()]*`[A-Za-z_]+\\.[A-Za-z_.*]+`[^()]*\\)");

    /** One line of Markdown text to HTML: plain words for links, no rule numbers, bold, and Driver Station words in a box. */
    static String inline(String md) {
        String t = ONLY_LINK_IN_BRACKETS.matcher(md).replaceAll("");
        for (String[] l : LINKS_TO_PAGES) {
            t = t.replaceAll("\\[[^\\]]*\\]\\([^)]*" + Pattern.quote(l[0]) + "[^)]*\\)", Matcher.quoteReplacement(l[1]));
        }
        t = LINK.matcher(t).replaceAll("$1");
        t = RULES.matcher(t).replaceAll("");
        t = ROUTE_ID.matcher(t).replaceAll("");
        t = SETTING_BRACKET.matcher(t).replaceAll("");
        t = t.replace(" (table above)", "");
        t = esc(t);
        t = CODE.matcher(t).replaceAll("<span class=\"ds\">$1</span>");
        t = BOLD.matcher(t).replaceAll("<b>$1</b>");
        return t;
    }

    static String esc(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;").replace("\"", "&quot;");
    }
}

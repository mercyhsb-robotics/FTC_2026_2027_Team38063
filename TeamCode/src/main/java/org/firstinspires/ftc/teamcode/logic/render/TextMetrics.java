package org.firstinspires.ftc.teamcode.logic.render;

/**
 * Estimated width of a line of Helvetica / Arial text, so labels can be kept apart and inside the picture.
 * Uses the standard Helvetica glyph widths (1/1000 of the font size) plus a small safety margin.
 */
public final class TextMetrics {
    /** Extra width added to every estimate (share), so a real font a little wider still fits. */
    public static final double SAFETY = 0.04;

    // widths of ASCII 32..126, regular and bold (Helvetica AFM)
    private static final int[] REGULAR = {
        278, 278, 355, 556, 556, 889, 667, 191, 333, 333, 389, 584, 278, 333, 278, 278,
        556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 278, 278, 584, 584, 584, 556,
        1015, 667, 667, 722, 722, 667, 611, 778, 722, 278, 500, 667, 556, 833, 722, 778,
        667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 278, 278, 278, 469, 556,
        333, 556, 556, 500, 556, 556, 278, 556, 556, 222, 222, 500, 222, 833, 556, 556,
        556, 556, 333, 500, 278, 556, 500, 722, 500, 500, 500, 334, 260, 334, 584};
    private static final int[] BOLD = {
        278, 333, 474, 556, 556, 889, 722, 238, 333, 333, 389, 584, 278, 333, 278, 278,
        556, 556, 556, 556, 556, 556, 556, 556, 556, 556, 333, 333, 584, 584, 584, 611,
        975, 722, 722, 722, 722, 667, 611, 778, 722, 278, 556, 722, 611, 833, 722, 778,
        667, 778, 722, 667, 611, 722, 667, 944, 667, 667, 611, 333, 278, 333, 584, 556,
        333, 556, 611, 556, 611, 556, 333, 611, 611, 278, 278, 556, 278, 889, 611, 611,
        611, 611, 389, 556, 333, 611, 556, 778, 556, 556, 500, 389, 280, 389, 584};

    private TextMetrics() {
    }

    /** Width (px) of {@code text} at {@code sizePx}, bold or not. */
    public static double width(String text, double sizePx, boolean bold) {
        return width(text, sizePx, bold, 0.0);
    }

    /** As {@link #width(String, double, boolean)} with {@code letterSpacingPx} added after every character but the last. */
    public static double width(String text, double sizePx, boolean bold, double letterSpacingPx) {
        int[] table = bold ? BOLD : REGULAR;
        double units = 0.0;
        for (int i = 0; i < text.length(); i++) {
            char c = text.charAt(i);
            units += c >= 32 && c <= 126 ? table[c - 32] : 600;
        }
        double spacing = text.isEmpty() ? 0.0 : letterSpacingPx * (text.length() - 1);
        return units / 1000.0 * sizePx * (1.0 + SAFETY) + spacing;
    }

    /** Top of a line's box above its baseline (px): capitals and tall letters. */
    public static double ascent(double sizePx) {
        return 0.80 * sizePx;
    }

    /** Bottom of a line's box below its baseline (px): letters such as g, p and y. */
    public static double descent(double sizePx) {
        return 0.22 * sizePx;
    }
}

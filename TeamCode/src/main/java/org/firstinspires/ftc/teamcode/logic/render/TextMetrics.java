package org.firstinspires.ftc.teamcode.logic.render;

/**
 * Estimated width of a line of Roboto text (the booklet and diagram font), so labels can be kept apart and inside the picture.
 * Uses the Roboto advance widths (1/1000 of the font size, from docs/booklet/fonts with fontTools) plus a small safety margin.
 */
public final class TextMetrics {
    /** Extra width added to every estimate (share), so a fallback font a little wider still fits. */
    public static final double SAFETY = 0.04;

    // widths of ASCII 32..126, regular and bold (Roboto, docs/booklet/fonts)
    private static final int[] REGULAR = {
        248, 258, 320, 616, 562, 732, 622, 175, 342, 348, 431, 567, 197, 276, 264, 413,
        562, 562, 562, 562, 562, 562, 562, 562, 562, 562, 242, 211, 508, 549, 523, 473,
        898, 652, 623, 651, 656, 568, 553, 681, 713, 272, 552, 627, 539, 873, 713, 688,
        631, 688, 616, 594, 597, 648, 637, 887, 627, 601, 599, 265, 411, 265, 418, 451,
        309, 544, 562, 523, 564, 530, 348, 562, 551, 243, 239, 507, 243, 877, 552, 570,
        562, 568, 339, 516, 327, 551, 484, 751, 496, 473, 496, 338, 244, 338, 680};
    private static final int[] BOLD = {
        249, 271, 318, 592, 574, 739, 657, 161, 350, 351, 454, 545, 246, 394, 290, 371,
        574, 574, 574, 574, 574, 574, 574, 574, 574, 574, 282, 263, 510, 574, 516, 498,
        896, 672, 638, 654, 650, 562, 549, 682, 706, 292, 559, 636, 541, 875, 706, 689,
        645, 689, 641, 616, 620, 659, 653, 875, 635, 619, 607, 277, 421, 277, 438, 445,
        330, 535, 562, 521, 563, 540, 358, 571, 560, 265, 260, 534, 265, 866, 561, 564,
        562, 564, 366, 514, 338, 560, 506, 734, 509, 503, 509, 330, 252, 330, 648};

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

package org.firstinspires.ftc.teamcode.logic.bench;

/**
 * Reads the few top-level fields the bench needs from a Limelight {@code /results} reply (plain HTTP method, no SDK):
 * {@code ts} (frame key), {@code pID} (pipeline), {@code cl} and {@code tl} (latencies, ms), {@code v} (target valid), the
 * length of an array such as {@code Fiducial}, and the numbers of a flat array such as {@code PythonOut}. Only keys of the outer
 * object count; nested ones are skipped. Never throws.
 */
public final class ResultsJson {
    private ResultsJson() {
    }

    /** The number at a top-level key; true = 1, false = 0; NaN if missing, null or not a number. */
    public static double number(String json, String key) {
        int i = valueStart(json, key);
        if (i < 0) {
            return Double.NaN;
        }
        if (json.startsWith("true", i)) {
            return 1.0;
        }
        if (json.startsWith("false", i)) {
            return 0.0;
        }
        int end = i;
        while (end < json.length() && "+-0123456789.eE".indexOf(json.charAt(end)) >= 0) {
            end++;
        }
        if (end == i) {
            return Double.NaN;
        }
        try {
            return Double.parseDouble(json.substring(i, end));
        } catch (NumberFormatException e) {
            return Double.NaN;
        }
    }

    /** Elements in the array at a top-level key; -1 if missing or not an array. */
    public static int arrayLength(String json, String key) {
        int i = valueStart(json, key);
        if (i < 0 || json.charAt(i) != '[') {
            return -1;
        }
        int depth = 0;
        int count = 0;
        boolean any = false;
        for (int k = i; k < json.length(); k++) {
            char c = json.charAt(k);
            if (c == '"') {
                k = stringEnd(json, k);
                if (k < 0) {
                    return -1;
                }
                any = true;
            } else if (c == '[' || c == '{') {
                depth++;
                if (depth > 1) {
                    any = true;
                }
            } else if (c == ']' || c == '}') {
                depth--;
                if (depth == 0) {
                    return any ? count + 1 : 0;
                }
            } else if (c == ',' && depth == 1) {
                count++;
            } else if (!Character.isWhitespace(c)) {
                any = true;
            }
        }
        return -1;   // the array never closed
    }

    /**
     * The numbers of a flat number array at a top-level key, such as {@code PythonOut} (the SnapScript's llpython, every number,
     * where the SDK's getPythonOutput() keeps only 32); null if missing, not an array, or holding anything but numbers.
     */
    public static double[] numbers(String json, String key) {
        int i = valueStart(json, key);
        if (i < 0 || json.charAt(i) != '[') {
            return null;
        }
        int close = json.indexOf(']', i);
        if (close < 0) {
            return null;
        }
        String inside = json.substring(i + 1, close).trim();
        if (inside.isEmpty()) {
            return new double[0];
        }
        String[] parts = inside.split(",");
        double[] out = new double[parts.length];
        for (int k = 0; k < parts.length; k++) {
            try {
                out[k] = Double.parseDouble(parts[k].trim());   // a string, object or nested array fails here
            } catch (NumberFormatException e) {
                return null;
            }
        }
        return out;
    }

    /** True if the text holds a JSON object (a '{' first, after blanks). */
    public static boolean looksLikeObject(String json) {
        int i = skipBlanks(json, 0);
        return json != null && i < json.length() && json.charAt(i) == '{';
    }

    /** Index of the first character of the value at a top-level key, or -1. */
    private static int valueStart(String json, String key) {
        if (json == null || key == null) {
            return -1;
        }
        int depth = 0;
        for (int i = 0; i < json.length(); i++) {
            char c = json.charAt(i);
            if (c == '"') {
                int end = stringEnd(json, i);
                if (end < 0) {
                    return -1;
                }
                if (depth == 1) {
                    int colon = skipBlanks(json, end + 1);
                    if (colon < json.length() && json.charAt(colon) == ':' && json.substring(i + 1, end).equals(key)) {
                        int v = skipBlanks(json, colon + 1);
                        return v < json.length() ? v : -1;
                    }
                }
                i = end;
            } else if (c == '{' || c == '[') {
                depth++;
            } else if (c == '}' || c == ']') {
                depth--;
            }
        }
        return -1;
    }

    /** Index of the closing quote of the string that opens at {@code open}, or -1 if it never closes. */
    private static int stringEnd(String json, int open) {
        for (int i = open + 1; i < json.length(); i++) {
            char c = json.charAt(i);
            if (c == '\\') {
                i++;
            } else if (c == '"') {
                return i;
            }
        }
        return -1;
    }

    private static int skipBlanks(String s, int i) {
        if (s == null) {
            return 0;
        }
        while (i < s.length() && Character.isWhitespace(s.charAt(i))) {
            i++;
        }
        return i;
    }
}

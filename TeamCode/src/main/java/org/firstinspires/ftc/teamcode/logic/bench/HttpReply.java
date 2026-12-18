package org.firstinspires.ftc.teamcode.logic.bench;

import java.io.ByteArrayOutputStream;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

/**
 * A plain HTTP/1.0 GET for a socket the bench opened itself (bound to one local address or one Android network), and the reply
 * read back: status code and body (chunked bodies are joined). Plain Java, never throws: a bad reply has code -1 and an error.
 */
public final class HttpReply {
    /** HTTP status "OK". */
    public static final int HTTP_OK = 200;
    /** Base of the chunk sizes in a chunked body (hex). */
    private static final int HEX = 16;

    /** Status code, -1 if the reply could not be read. */
    public final int code;
    /** Body text (UTF-8), "" if none. */
    public final String body;
    /** Why the reply could not be read, "" if it could. */
    public final String error;

    private HttpReply(int code, String body, String error) {
        this.code = code;
        this.body = body;
        this.error = error;
    }

    public boolean ok() {
        return code == HTTP_OK;
    }

    /** The request bytes: one GET, no keep-alive, so the camera closes the socket after the body. */
    public static byte[] request(String host, int port, String path) {
        String text = "GET " + path + " HTTP/1.0\r\n"
                + "Host: " + host + ":" + port + "\r\n"
                + "Accept: application/json\r\n"
                + "Connection: close\r\n\r\n";
        return text.getBytes(StandardCharsets.US_ASCII);
    }

    /** Reads the first {@code length} bytes of a raw reply (status line, headers, blank line, body). */
    public static HttpReply parse(byte[] raw, int length) {
        if (raw == null || length <= 0) {
            return new HttpReply(-1, "", "empty reply");
        }
        int headerEnd = indexOf(raw, length, "\r\n\r\n");
        int bodyStart = headerEnd + "\r\n\r\n".length();
        if (headerEnd < 0) {
            headerEnd = indexOf(raw, length, "\n\n");
            bodyStart = headerEnd + "\n\n".length();
        }
        if (headerEnd < 0) {
            return new HttpReply(-1, "", "no end of headers in " + length + " bytes");
        }
        String head = new String(raw, 0, headerEnd, StandardCharsets.ISO_8859_1);
        String[] lines = head.split("\r?\n");
        String[] status = lines[0].trim().split(" +");
        if (status.length < 2 || !status[0].startsWith("HTTP/")) {
            return new HttpReply(-1, "", "not an HTTP status line: " + lines[0]);
        }
        int code;
        try {
            code = Integer.parseInt(status[1]);
        } catch (NumberFormatException e) {
            return new HttpReply(-1, "", "bad status code: " + lines[0]);
        }
        boolean chunked = false;
        int contentLength = -1;
        for (int i = 1; i < lines.length; i++) {
            String line = lines[i].toLowerCase(Locale.ROOT);
            int colon = line.indexOf(':');
            if (colon < 0) {
                continue;
            }
            String name = line.substring(0, colon).trim();
            String value = line.substring(colon + 1).trim();
            if (name.equals("transfer-encoding") && value.contains("chunked")) {
                chunked = true;
            } else if (name.equals("content-length")) {
                try {
                    contentLength = Integer.parseInt(value);
                } catch (NumberFormatException ignored) {
                    // read to the end instead
                }
            }
        }
        int available = length - bodyStart;
        if (chunked) {
            return dechunk(code, raw, bodyStart, length);
        }
        int n = contentLength >= 0 ? Math.min(contentLength, available) : available;
        String error = contentLength > available ? "body cut short: " + available + " of " + contentLength + " bytes" : "";
        return new HttpReply(code, new String(raw, bodyStart, Math.max(0, n), StandardCharsets.UTF_8), error);
    }

    /**
     * Length of the whole reply once the first {@code length} bytes hold all of it, else -1: the headers and Content-Length body
     * bytes, or a chunked body up to its size-0 chunk. A reply with neither ends only when the camera closes the socket: -1. So a
     * reader can stop without waiting for the close (a keep-alive server keeps the socket open after the body).
     */
    public static int completeLength(byte[] raw, int length) {
        if (raw == null || length <= 0) {
            return -1;
        }
        int headerEnd = indexOf(raw, length, "\r\n\r\n");
        int bodyStart = headerEnd + "\r\n\r\n".length();
        if (headerEnd < 0) {
            headerEnd = indexOf(raw, length, "\n\n");
            bodyStart = headerEnd + "\n\n".length();
        }
        if (headerEnd < 0) {
            return -1;
        }
        String[] lines = new String(raw, 0, headerEnd, StandardCharsets.ISO_8859_1).toLowerCase(Locale.ROOT).split("\r?\n");
        for (int k = 1; k < lines.length; k++) {
            int colon = lines[k].indexOf(':');
            String name = colon < 0 ? "" : lines[k].substring(0, colon).trim();
            String value = colon < 0 ? "" : lines[k].substring(colon + 1).trim();
            if (name.equals("transfer-encoding") && value.contains("chunked")) {
                return chunkedEnd(raw, bodyStart, length);
            }
            if (name.equals("content-length")) {
                try {
                    int n = Integer.parseInt(value);
                    return length >= bodyStart + n ? bodyStart + n : -1;
                } catch (NumberFormatException e) {
                    return -1;
                }
            }
        }
        return -1;
    }

    /** End of a chunked body (just after its size-0 line), or -1 if it has not all arrived. */
    private static int chunkedEnd(byte[] raw, int start, int length) {
        int i = start;
        while (i < length) {
            int lineEnd = indexOf(raw, length, "\r\n", i);
            if (lineEnd < 0) {
                return -1;
            }
            String sizeText = new String(raw, i, lineEnd - i, StandardCharsets.ISO_8859_1).trim();
            int semicolon = sizeText.indexOf(';');
            int size;
            try {
                size = Integer.parseInt(semicolon >= 0 ? sizeText.substring(0, semicolon) : sizeText, HEX);
            } catch (NumberFormatException e) {
                return lineEnd;   // broken: stop reading, parse() gives the reason
            }
            if (size == 0) {
                return lineEnd + "\r\n".length();
            }
            i = lineEnd + "\r\n".length() + size + "\r\n".length();
        }
        return -1;
    }

    /** Joins the chunks of a chunked body ("size in hex CRLF data CRLF", ending with size 0). */
    private static HttpReply dechunk(int code, byte[] raw, int start, int length) {
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        int i = start;
        while (i < length) {
            int lineEnd = indexOf(raw, length, "\r\n", i);
            if (lineEnd < 0) {
                return new HttpReply(code, utf8(out), "chunk size line cut short");
            }
            String sizeText = new String(raw, i, lineEnd - i, StandardCharsets.ISO_8859_1).trim();
            int semicolon = sizeText.indexOf(';');
            if (semicolon >= 0) {
                sizeText = sizeText.substring(0, semicolon);
            }
            int size;
            try {
                size = Integer.parseInt(sizeText, HEX);
            } catch (NumberFormatException e) {
                return new HttpReply(code, utf8(out), "bad chunk size: " + sizeText);
            }
            if (size == 0) {
                return new HttpReply(code, utf8(out), "");
            }
            int dataStart = lineEnd + "\r\n".length();
            if (dataStart + size > length) {
                out.write(raw, dataStart, Math.max(0, length - dataStart));
                return new HttpReply(code, utf8(out), "chunk cut short");
            }
            out.write(raw, dataStart, size);
            i = dataStart + size + "\r\n".length();
        }
        return new HttpReply(code, utf8(out), "no last chunk");
    }

    private static String utf8(ByteArrayOutputStream out) {
        return new String(out.toByteArray(), StandardCharsets.UTF_8);
    }

    private static int indexOf(byte[] raw, int length, String what) {
        return indexOf(raw, length, what, 0);
    }

    private static int indexOf(byte[] raw, int length, String what, int from) {
        byte[] w = what.getBytes(StandardCharsets.US_ASCII);
        for (int i = Math.max(0, from); i + w.length <= length; i++) {
            boolean match = true;
            for (int k = 0; k < w.length && match; k++) {
                match = raw[i + k] == w[k];
            }
            if (match) {
                return i;
            }
        }
        return -1;
    }
}

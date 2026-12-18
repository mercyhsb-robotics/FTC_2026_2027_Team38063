package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.io.ByteArrayOutputStream;
import java.io.Closeable;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.SocketTimeoutException;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.Locale;

import android.net.Network;

import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.HttpReply;

/**
 * The ways the bench can GET a page of a Limelight (port 5807) without the SDK. Each sends ONE request on ONE socket; nothing
 * process-wide is changed (never bindProcessToNetwork: it would move the Driver Station link too). Blocking: worker thread only.
 * <ul>
 * <li>a. DEFAULT: plain {@link HttpURLConnection}, the phone's normal routing (what the SDK's Limelight3A does).</li>
 * <li>b. LOCAL: a socket bound to our own address on the camera's subnet ({@code Socket.bind}).</li>
 * <li>c1. NETWORK: {@code Network.openConnection(url)} on the Android network that carries the camera's subnet.</li>
 * <li>c2. NETWORK_SOCKET: a socket bound to that network ({@code Network.bindSocket}).</li>
 * </ul>
 */
public final class LlHttp {
    /** One GET's outcome. */
    public static final class Result {
        /** HTTP status, -1 if no reply. */
        public final int code;
        public final String body;
        /** Time the GET took (ms). */
        public final double ms;
        /** Exception or reply problem, "" if none. */
        public final String error;

        Result(int code, String body, double ms, String error) {
            this.code = code;
            this.body = body == null ? "" : body;
            this.ms = ms;
            this.error = error == null ? "" : error;
        }

        public boolean ok() {
            return code == HttpReply.HTTP_OK;
        }

        /** "HTTP 200, 2345 bytes, 12.3 ms" or "FAILED after 500.1 ms: SocketTimeoutException: ..." for the log. */
        public String describe() {
            if (code < 0) {
                return String.format(Locale.ROOT, "FAILED after %.1f ms: %s", ms, error);
            }
            return String.format(Locale.ROOT, "HTTP %d, %d bytes, %.1f ms%s", code, body.length(), ms, error.isEmpty() ? "" : " (" + error + ")");
        }
    }

    /** A way to GET a path from one camera, with timeouts (ms). */
    public interface Getter {
        /** GETs {@code path}; {@code worker} is the thread it runs on (its stop() closes the socket). */
        Result get(String path, int connectMs, int readMs, BenchWorker worker);

        /** Short name for the screen and the log ("a:default"). */
        String name();
    }

    /** Nanoseconds in one millisecond. */
    private static final double NANOS_PER_MS = 1e6;

    private LlHttp() {
    }

    /** a. Plain HttpURLConnection with the phone's normal routing. */
    public static Getter direct(final String ip, final int port) {
        return new Getter() {
            @Override
            public Result get(String path, int connectMs, int readMs, BenchWorker worker) {
                long t0 = System.nanoTime();
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) new URL("http://" + ip + ":" + port + path).openConnection();
                    return readConnection(c, connectMs, readMs, t0, worker);
                } catch (Throwable e) {
                    return failed(t0, e);
                } finally {
                    disconnect(c, worker);
                }
            }

            @Override
            public String name() {
                return "a:default";
            }
        };
    }

    /** b. A plain socket bound to our own address {@code local} (on the camera's subnet), then connected to the camera. */
    public static Getter boundToLocal(final InetAddress local, final String ip, final int port) {
        return new Getter() {
            @Override
            public Result get(String path, int connectMs, int readMs, BenchWorker worker) {
                long t0 = System.nanoTime();
                Socket s = new Socket();
                try {
                    s.bind(new InetSocketAddress(local, 0));   // port 0 = any free port
                    return rawGet(s, ip, port, path, connectMs, readMs, t0, worker);
                } catch (Throwable e) {
                    closeQuietly(s, worker);
                    return failed(t0, e);
                }
            }

            @Override
            public String name() {
                return "b:local " + local.getHostAddress();
            }
        };
    }

    /** c1. {@code network.openConnection(url)}: this one connection goes over that Android network. */
    public static Getter onNetwork(final Network network, final String ip, final int port) {
        return new Getter() {
            @Override
            public Result get(String path, int connectMs, int readMs, BenchWorker worker) {
                long t0 = System.nanoTime();
                HttpURLConnection c = null;
                try {
                    c = (HttpURLConnection) network.openConnection(new URL("http://" + ip + ":" + port + path));
                    return readConnection(c, connectMs, readMs, t0, worker);
                } catch (Throwable e) {
                    return failed(t0, e);
                } finally {
                    disconnect(c, worker);
                }
            }

            @Override
            public String name() {
                return "c1:network " + network;
            }
        };
    }

    /** c2. A socket bound to that Android network ({@code network.bindSocket}), then connected to the camera. */
    public static Getter networkSocket(final Network network, final String ip, final int port) {
        return new Getter() {
            @Override
            public Result get(String path, int connectMs, int readMs, BenchWorker worker) {
                long t0 = System.nanoTime();
                Socket s = new Socket();
                try {
                    network.bindSocket(s);
                    return rawGet(s, ip, port, path, connectMs, readMs, t0, worker);
                } catch (Throwable e) {
                    closeQuietly(s, worker);
                    return failed(t0, e);
                }
            }

            @Override
            public String name() {
                return "c2:network socket " + network;
            }
        };
    }

    // ------------------------------------------------------------------------------------------------ helpers

    private static Result readConnection(final HttpURLConnection c, int connectMs, int readMs, long t0, BenchWorker worker) throws Exception {
        worker.track(new Closeable() {
            @Override
            public void close() {
                c.disconnect();
            }
        });
        c.setConnectTimeout(connectMs);
        c.setReadTimeout(readMs);
        c.setUseCaches(false);
        c.setRequestMethod("GET");
        int code = c.getResponseCode();
        InputStream in = code >= HttpURLConnection.HTTP_BAD_REQUEST ? c.getErrorStream() : c.getInputStream();
        String body = in == null ? "" : new String(readAll(in), StandardCharsets.UTF_8);
        return new Result(code, body, msSince(t0), "");
    }

    /**
     * Connects the (already bound) socket, sends one HTTP/1.0 GET and reads the reply: up to its Content-Length or last chunk (a
     * keep-alive camera may leave the socket open), else to the close. Closes the socket.
     */
    private static Result rawGet(Socket s, String ip, int port, String path, int connectMs, int readMs, long t0, BenchWorker worker)
            throws Exception {
        worker.track(s);
        try {
            s.setSoTimeout(readMs);
            s.connect(new InetSocketAddress(InetAddress.getByName(ip), port), connectMs);   // an IP literal: no DNS lookup
            OutputStream out = s.getOutputStream();
            out.write(HttpReply.request(ip, port, path));
            out.flush();
            ByteArrayOutputStream got = new ByteArrayOutputStream();
            try {
                readReply(s.getInputStream(), got);
            } catch (SocketTimeoutException e) {
                // Timed out after some bytes: keep the reply if it is whole (a server that ignores "Connection: close").
                byte[] part = got.toByteArray();
                if (HttpReply.completeLength(part, part.length) < 0) {
                    throw e;
                }
            }
            byte[] raw = got.toByteArray();
            HttpReply r = HttpReply.parse(raw, raw.length);
            return new Result(r.code, r.body, msSince(t0), r.error);
        } finally {
            closeQuietly(s, worker);
        }
    }

    /** Reads into {@code out} until the reply is complete (HttpReply.completeLength), the camera closes, or MAX_REPLY_BYTES. */
    private static void readReply(InputStream in, ByteArrayOutputStream out) throws Exception {
        int max = DiagnosticsSettings.Bench.MAX_REPLY_BYTES;
        byte[] buf = new byte[4096];
        int n;
        while (out.size() < max && (n = in.read(buf)) > 0) {
            out.write(buf, 0, Math.min(n, max - out.size()));
            byte[] sofar = out.toByteArray();
            if (HttpReply.completeLength(sofar, sofar.length) >= 0) {
                return;
            }
        }
    }

    private static byte[] readAll(InputStream in) throws Exception {
        int max = DiagnosticsSettings.Bench.MAX_REPLY_BYTES;
        ByteArrayOutputStream out = new ByteArrayOutputStream();
        byte[] buf = new byte[4096];
        int n;
        try {
            while ((n = in.read(buf)) > 0) {
                out.write(buf, 0, Math.min(n, max - out.size()));
                if (out.size() >= max) {
                    break;
                }
            }
        } finally {
            in.close();
        }
        return out.toByteArray();
    }

    private static Result failed(long t0, Throwable e) {
        return new Result(-1, "", msSince(t0), BenchNet.describe(e));
    }

    private static double msSince(long t0) {
        return (System.nanoTime() - t0) / NANOS_PER_MS;
    }

    private static void disconnect(HttpURLConnection c, BenchWorker worker) {
        worker.track(null);
        if (c != null) {
            c.disconnect();
        }
    }

    private static void closeQuietly(Socket s, BenchWorker worker) {
        worker.track(null);
        try {
            s.close();
        } catch (Throwable ignored) {
            // already closed
        }
    }
}

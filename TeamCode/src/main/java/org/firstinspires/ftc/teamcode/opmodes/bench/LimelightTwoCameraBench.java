package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.net.InetAddress;
import java.util.List;
import java.util.Locale;

import android.content.Context;
import android.net.ConnectivityManager;
import android.net.LinkProperties;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.NetworkRequest;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.SerialNumber;

import org.firstinspires.ftc.robotcore.internal.network.NetworkConnectionHandler;
import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.DsLinkStats;
import org.firstinspires.ftc.teamcode.logic.bench.LinkDiagnosis;
import org.firstinspires.ftc.teamcode.logic.bench.LoopTimes;
import org.firstinspires.ftc.teamcode.logic.bench.ResultsJson;
import org.firstinspires.ftc.teamcode.logic.bench.StreamStats;
import org.firstinspires.ftc.teamcode.logic.bench.StreamVerdict;

/**
 * FL-CP-1 shop bench test: can ONE Control Hub read TWO Limelight 3A cameras (through a powered USB hub) for RUN_MINUTES?
 * INIT: LL #1 is the configured "limelight". LL #2 is looked for in this order, each attempt logged with its time and error:
 * 0 = a second configured camera "limelight2" (fully stock), a = plain HTTP to LL2_IP, b = a socket bound to our own address on
 * LL2's subnet, c = the Android network that carries that subnet (one connection or one socket, never the whole app).
 * PLAY: both streams are counted; PASS = both connected the whole run, dropouts within MAX_DROPOUTS, and the Driver Station link
 * never lost. The DS link is watched from the RC side the whole run: OpMode loop period (median, p95, max), the SDK's "DS
 * connected" flag and the gaps between gamepad packets (see DsLinkStats). When LL #2 fails, the routing state (interfaces,
 * address, route to its subnet; see RouteProbe) names the reason: no interface, no address, no route, route but no reply, or
 * reply but bad data. No buttons, no motors or servos; nothing on the hub is changed (no root, no settings, no files besides the
 * log). Log: tag "LLBench" (see BenchLog).
 */
@TeleOp(name = "Bench: Two Limelights (FL-CP-1)", group = "Bench")
public class LimelightTwoCameraBench extends OpMode {
    /** Seconds in one minute. */
    private static final double SEC_PER_MIN = 60.0;
    /** Characters of a reply body copied into a log line. */
    private static final int LOG_BODY_CHARS = 160;
    /** Characters of the probe status on the Driver Station. */
    private static final int SCREEN_CHARS = 60;
    /** Milliseconds in one second. */
    private static final double MS_PER_SEC = 1000.0;

    private ConnectivityManager cm;
    private ConnectivityManager.NetworkCallback callback;
    // INIT probe thread (stopped at PLAY).
    private BenchWorker probe;
    private CameraStream ll1;
    private String ll1Problem = "";
    // Set by the probe thread once LL #2 is reached; read by the loop.
    private volatile CameraStream ll2;
    private volatile String probeStatus = "starting";
    private volatile int probeRounds;
    // Network listing signature of the last probe round (full listings are logged again only when it changes).
    private String lastListing = "";

    private boolean playing;
    private double playSec;
    private double runSec;
    private boolean done;
    private String verdict = "";
    private double nextLogSec;
    private double lastLogSec;
    private long ll1FramesAtLog;
    private long ll2FramesAtLog;

    // Driver Station link and loop period during the run (loop thread only). nch null = the DS flag could not be read.
    private NetworkConnectionHandler nch;
    private DsLinkStats ds;
    private final LoopTimes loopRun = LoopTimes.standard();
    private final LoopTimes loopInterval = LoopTimes.standard();
    private double lastLoopSec = Double.NaN;

    // Why LL #2 is not read: set by a failed probe round, or at FAIL (diag thread or stop()).
    private volatile String ll2Why = "";
    private volatile int probeReply = LinkDiagnosis.REPLY_NONE;
    private int roundReply;                 // best reply of the probe round in progress (probe thread)
    private String lastRouteSummary = "";   // routing state is logged again only when it changes (probe thread)
    private BenchWorker diag;               // FAIL check at the end of the run
    private volatile String failWhy = "";

    @Override
    public void init() {
        BenchLog.start("Bench: Two Limelights (FL-CP-1) INIT");
        BenchLog.log(String.format(Locale.ROOT, "settings: LL1_IP %s, LL2_IP %s, port %d, run %.1f min, poll %d Hz, sample %d Hz, dropout %.0f ms,"
                        + " max dropouts %d, min connected %.3f",
                DiagnosticsSettings.Bench.LL1_IP, DiagnosticsSettings.Bench.LL2_IP, DiagnosticsSettings.Bench.LL2_PORT,
                DiagnosticsSettings.Bench.RUN_MINUTES, DiagnosticsSettings.Bench.POLL_HZ, DiagnosticsSettings.Bench.SAMPLE_HZ,
                DiagnosticsSettings.Bench.DROPOUT_MS, DiagnosticsSettings.Bench.MAX_DROPOUTS, DiagnosticsSettings.Bench.MIN_CONNECTED_FRACTION));
        cm = (ConnectivityManager) hardwareMap.appContext.getSystemService(Context.CONNECTIVITY_SERVICE);
        logDsLink();

        // LL #1: the configured camera, as the match code uses it (its poller is non-blocking; no pipeline switch here).
        Limelight3A first = null;
        try {
            first = hardwareMap.get(Limelight3A.class, HardwareNames.LIMELIGHT);
            ll1 = CameraStream.ofDevice("LL1", "hw:" + HardwareNames.LIMELIGHT, first);
            ll1.startSampling();
            BenchLog.log("LL1: configured '" + HardwareNames.LIMELIGHT + "' found, " + first.getConnectionInfo() + "; polling");
        } catch (Throwable e) {
            ll1Problem = "no '" + HardwareNames.LIMELIGHT + "' in the configuration";
            BenchLog.log("LL1: " + ll1Problem + ": " + BenchNet.describe(e));
        }

        // Method 0: a second camera in the configuration (Configure Robot > Scan may list both). Fully stock.
        long t0 = System.nanoTime();
        Limelight3A second = null;
        try {
            second = hardwareMap.tryGet(Limelight3A.class, DiagnosticsSettings.Bench.LL2_DEVICE_NAME);
        } catch (Throwable e) {
            BenchLog.log("method 0: tryGet failed: " + BenchNet.describe(e));
        }
        double ms0 = (System.nanoTime() - t0) / 1e6;
        if (second != null) {
            BenchLog.log(String.format(Locale.ROOT, "method 0: configured '%s' found (%s) in %.1f ms: USING IT",
                    DiagnosticsSettings.Bench.LL2_DEVICE_NAME, second.getConnectionInfo(), ms0));
            if (first != null && second.getConnectionInfo().equals(first.getConnectionInfo())) {
                BenchLog.log("WARNING: LL1 and LL2 have the same connection info: the same camera configured twice?");
            }
            CameraStream s = CameraStream.ofDevice("LL2", "0:hw " + DiagnosticsSettings.Bench.LL2_DEVICE_NAME, second);
            s.startSampling();
            ll2 = s;
            probeStatus = "method 0 (configured)";
        } else {
            BenchLog.log(String.format(Locale.ROOT, "method 0: no '%s' in the configuration (%.1f ms); trying a, b, c",
                    DiagnosticsSettings.Bench.LL2_DEVICE_NAME, ms0));
        }

        listenToNetworks();
        probe = new BenchWorker("probe");
        probe.submit(new Runnable() {
            @Override
            public void run() {
                probeRound();
            }
        });
    }

    /** Logs Android network changes during the test (passive listening; it requests nothing). Released in stop(). */
    private void listenToNetworks() {
        if (cm == null) {
            BenchLog.log("no ConnectivityManager: network changes not logged");
            return;
        }
        try {
            NetworkRequest any = new NetworkRequest.Builder()
                    .removeCapability(NetworkCapabilities.NET_CAPABILITY_INTERNET)
                    .removeCapability(NetworkCapabilities.NET_CAPABILITY_NOT_RESTRICTED)
                    .removeCapability(NetworkCapabilities.NET_CAPABILITY_TRUSTED)
                    .build();
            callback = new ConnectivityManager.NetworkCallback() {
                @Override
                public void onAvailable(Network n) {
                    BenchLog.log("android network available: " + n);
                }

                @Override
                public void onLost(Network n) {
                    BenchLog.log("android network LOST: " + n);
                }

                @Override
                public void onLinkPropertiesChanged(Network n, LinkProperties lp) {
                    BenchLog.log("android network " + n + " link: iface " + lp.getInterfaceName() + " addrs " + lp.getLinkAddresses()
                            + " routes " + lp.getRoutes());
                }
            };
            cm.registerNetworkCallback(any, callback);
        } catch (Throwable e) {
            callback = null;
            BenchLog.log("network callback not registered: " + BenchNet.describe(e));
        }
    }

    /** One INIT probe round on the probe thread: listings, then methods a, b, c for LL #2; again later while not reached. */
    private void probeRound() {
        int round = ++probeRounds;
        String ip = DiagnosticsSettings.Bench.LL2_IP;
        int port = DiagnosticsSettings.Bench.LL2_PORT;
        int connectMs = DiagnosticsSettings.Bench.PROBE_CONNECT_TIMEOUT_MS;
        int readMs = DiagnosticsSettings.Bench.PROBE_READ_TIMEOUT_MS;
        BenchLog.log("probe round " + round);
        roundReply = LinkDiagnosis.REPLY_NONE;

        // Listings: everything in round 1, later only when the interfaces or networks changed (a camera booting).
        List<String> ifaces = NetProbe.interfaces();
        List<String> nets = NetProbe.networks(cm, false);
        ifaces.addAll(nets);
        String listing = BenchNet.signature(ifaces);
        if (!listing.equals(lastListing)) {
            BenchLog.log("network listing " + listing + (round == 1 ? "" : " (CHANGED)"));
            NetProbe.logEverything("r" + round, cm, probe);
            lastListing = listing;
        }
        NetProbe.LocalAddress l1 = NetProbe.localAddressFor(DiagnosticsSettings.Bench.LL1_IP);
        BenchLog.log("LL1 subnet " + BenchNet.slash24Text(DiagnosticsSettings.Bench.LL1_IP) + ": " + (l1 == null ? "no local address" : l1));
        if (round == 1) {
            // Control: method a on LL #1 shows whether plain HTTP reaches a camera at all.
            LlHttp.Result c = LlHttp.direct(DiagnosticsSettings.Bench.LL1_IP, port).get("/results", connectMs, readMs, probe);
            BenchLog.log("control: a GET LL1 http://" + DiagnosticsSettings.Bench.LL1_IP + ":" + port + "/results: " + c.describe());
        }
        // Routing state for LL #2 (read-only): always in round 1 (INIT), later when it changes.
        RouteProbe.Snapshot route = RouteProbe.take(cm, DiagnosticsSettings.Bench.LL1_IP, ip);
        if (round == 1 || !route.summary().equals(lastRouteSummary)) {
            BenchLog.lines("r" + round + " routing: ", route.lines);
            lastRouteSummary = route.summary();
        }
        if (ll2 != null || probe.stopped()) {
            return;   // method 0 found it (listings logged above for the record)
        }

        StringBuilder status = new StringBuilder("round " + round + ":");
        // a. plain HTTP with the phone's normal routing.
        LlHttp.Getter a = LlHttp.direct(ip, port);
        boolean aOk = attempt("a", a, ip, port, true);
        status.append(aOk ? " a OK" : " a fail");
        NetProbe.LocalAddress l2 = NetProbe.localAddressFor(ip);
        if (aOk) {
            use(a, "a", l2);
            return;
        }
        if (probe.stopped()) {
            return;
        }

        // b. our own address on LL2's /24, and a socket bound to it.
        BenchLog.log("b: local address on " + BenchNet.slash24Text(ip) + ": " + (l2 == null ? "NONE (no interface on that subnet)" : l2));
        if (l2 != null) {
            LlHttp.Getter b = LlHttp.boundToLocal(l2.address, ip, port);
            if (attempt("b", b, ip, port, false)) {
                use(b, "b", l2);
                return;
            }
            status.append(" b fail");
        } else {
            status.append(" b no ").append(BenchNet.slash24Text(ip)).append(" addr");
        }
        if (probe.stopped()) {
            return;
        }

        // c. the Android network that carries LL2's subnet: one connection, then one socket, bound to it.
        Network n = NetProbe.networkFor(cm, ip);
        BenchLog.log("c: android network for " + ip + ": " + (n == null ? "NONE" : n));
        if (n != null) {
            LlHttp.Getter c1 = LlHttp.onNetwork(n, ip, port);
            if (attempt("c1", c1, ip, port, false)) {
                use(c1, "c1", l2);
                return;
            }
            LlHttp.Getter c2 = LlHttp.networkSocket(n, ip, port);
            if (attempt("c2", c2, ip, port, false)) {
                use(c2, "c2", l2);
                return;
            }
            status.append(" c fail");
        } else {
            status.append(" c no network");
        }
        probeStatus = status.toString();
        probeReply = roundReply;
        ll2Why = route.reason(roundReply);
        BenchLog.log("probe " + probeStatus + "; FAIL reason: " + ll2Why + " (" + route.summary() + ", best reply "
                + LinkDiagnosis.replyText(roundReply) + "); again in " + DiagnosticsSettings.Bench.PROBE_RETRY_SEC + " s");
        probe.later(DiagnosticsSettings.Bench.PROBE_RETRY_SEC, new Runnable() {
            @Override
            public void run() {
                probeRound();
            }
        });
    }

    /** GET /results (and /status if asked) with one method; true if /results is a JSON reply. Every try is logged. */
    private boolean attempt(String label, LlHttp.Getter g, String ip, int port, boolean alsoStatus) {
        int connectMs = DiagnosticsSettings.Bench.PROBE_CONNECT_TIMEOUT_MS;
        int readMs = DiagnosticsSettings.Bench.PROBE_READ_TIMEOUT_MS;
        LlHttp.Result r = g.get("/results", connectMs, readMs, probe);
        boolean ok = r.ok() && ResultsJson.looksLikeObject(r.body);
        roundReply = Math.max(roundReply, LinkDiagnosis.reply(r.code, ResultsJson.looksLikeObject(r.body)));
        BenchLog.log(label + " [" + g.name() + "] GET http://" + ip + ":" + port + "/results: " + r.describe()
                + (r.ok() ? String.format(Locale.ROOT, " ts=%s pID=%s body: %s", ResultsJson.number(r.body, "ts"),
                ResultsJson.number(r.body, "pID"), BenchNet.clip(r.body, LOG_BODY_CHARS)) : ""));
        if (alsoStatus && !probe.stopped()) {
            LlHttp.Result s = g.get("/status", connectMs, readMs, probe);
            BenchLog.log(label + " [" + g.name() + "] GET http://" + ip + ":" + port + "/status: " + s.describe()
                    + (s.ok() ? " body: " + BenchNet.clip(s.body, LOG_BODY_CHARS) : ""));
        }
        return ok;
    }

    /**
     * LL #2 answered with {@code method}: read it for the run. After method a, a second SDK Limelight3A is built with its public
     * constructor (it polls with normal routing, as a works); after b or c, or if the constructor fails, we poll /results ourselves.
     */
    private void use(LlHttp.Getter g, String method, NetProbe.LocalAddress local) {
        CameraStream s = null;
        if (method.equals("a")) {
            try {
                // Limelight3A only keeps the serial number for getConnectionInfo(); "EthernetOverUsb:<iface>:<hub address>".
                String serial = "EthernetOverUsb:" + (local == null ? "unknown" : local.iface) + ":"
                        + (local == null ? "0.0.0.0" : local.address.getHostAddress());
                Limelight3A dev = new Limelight3A(SerialNumber.fromString(serial), "LL2 bench",
                        InetAddress.getByName(DiagnosticsSettings.Bench.LL2_IP));
                s = CameraStream.ofDevice("LL2", "a+ctor", dev);
                BenchLog.log("LL2: Limelight3A built with the public constructor (" + dev.getConnectionInfo() + ")");
            } catch (Throwable e) {
                BenchLog.log("LL2: Limelight3A constructor failed (" + BenchNet.describe(e) + "); polling /results ourselves");
            }
        }
        if (s == null) {
            s = CameraStream.ofGetter("LL2", g);
        }
        synchronized (this) {
            if (playing || probe.stopped()) {
                BenchLog.log("LL2 reached by " + method + " only after PLAY: not counted");
                s.stop();
                return;
            }
            s.startSampling();
            ll2 = s;
        }
        probeStatus = "method " + method;
        ll2Why = "";
        BenchLog.log("LL2: METHOD " + method + " WORKS (" + s.method + ")");
    }

    @Override
    public void init_loop() {
        telemetry.addLine("FL-CP-1 INIT: wait for both cameras, then PLAY");
        telemetry.addData("LL1", ll1 == null ? ll1Problem : ll1.status());
        CameraStream s = ll2;
        telemetry.addData("LL2", s == null ? "probing " + BenchNet.clip(probeStatus, SCREEN_CHARS) : s.method + "  " + s.status());
        if (s == null && !ll2Why.isEmpty()) {
            telemetry.addData("LL2 why", ll2Why);
        }
        telemetry.addLine("Changes nothing on the hub. No motors. Log tag LLBench.");
    }

    @Override
    public void start() {
        synchronized (this) {
            playing = true;
        }
        if (probe != null) {
            probe.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);   // no more probe rounds
        }
        diag = new BenchWorker("diag");
        playSec = CameraStream.nowSec();
        runSec = DiagnosticsSettings.Bench.RUN_MINUTES * SEC_PER_MIN;
        lastLogSec = playSec;
        nextLogSec = playSec + DiagnosticsSettings.Bench.LOG_EVERY_SEC;
        if (ll1 != null) {
            ll1.startCounting(playSec);
        }
        CameraStream s = ll2;
        if (s != null) {
            s.startCounting(playSec);
        }
        ds = new DsLinkStats(DiagnosticsSettings.Bench.GAMEPAD_IDLE_SEC);
        ds.start(playSec, dsUp(), gamepad1.timestamp, gamepad2.timestamp);
        loopRun.reset();
        loopInterval.reset();
        lastLoopSec = Double.NaN;
        BenchLog.start("Bench: Two Limelights (FL-CP-1) PLAY");
        BenchLog.log("PLAY: LL1 " + (ll1 == null ? ll1Problem : ll1.method) + ", LL2 " + (s == null ? "NOT REACHED (" + probeStatus + ")" : s.method)
                + String.format(Locale.ROOT, ", run %.1f min", DiagnosticsSettings.Bench.RUN_MINUTES));
    }

    @Override
    public void loop() {
        double now = CameraStream.nowSec();
        double elapsed = now - playSec;
        CameraStream s2 = ll2;
        if (!done) {
            // Loop period (time since the last loop() call: our code, telemetry, the SDK's 1 ms sleep) and the DS link.
            if (!Double.isNaN(lastLoopSec)) {
                double ms = (now - lastLoopSec) * MS_PER_SEC;
                loopRun.add(ms);
                loopInterval.add(ms);
            }
            lastLoopSec = now;
            ds.sample(now, dsUp(), gamepad1.timestamp, gamepad2.timestamp);
        }
        if (!done && elapsed >= runSec) {
            if (ll1 != null) {
                ll1.finish(now);
            }
            if (s2 != null) {
                s2.finish(now);
            }
            verdict = verdict(now);
            done = true;
            BenchLog.log("END " + summary(now));
            BenchLog.log("RESULT " + verdict);
            if (verdict.startsWith("FAIL")) {
                diag.submit(new Runnable() {
                    @Override
                    public void run() {
                        diagnoseFail("END");
                    }
                });
            }
        } else if (!done && now >= nextLogSec) {
            BenchLog.log(summary(now));
            nextLogSec += DiagnosticsSettings.Bench.LOG_EVERY_SEC;
        }

        telemetry.addLine(done ? verdict : String.format(Locale.ROOT, "RUNNING %s / %s", clock(elapsed), clock(runSec)));
        telemetry.addData("LL1", ll1 == null ? ll1Problem : line(ll1, now));
        telemetry.addData("LL2", s2 == null ? "not reached (" + BenchNet.clip(probeStatus, SCREEN_CHARS) + ")" : line(s2, now));
        telemetry.addData("DS link", String.format(Locale.ROOT, "%s  loop %s  pads %d", nch == null ? "?" : ds.up() ? "up" : "LOST",
                loopRun.shortText(), ds.padUpdates()));
        if (done && verdict.startsWith("FAIL")) {
            telemetry.addData("LL2 why", failWhy.isEmpty() ? "checking..." : failWhy);
        } else if (s2 == null && !ll2Why.isEmpty()) {
            telemetry.addData("LL2 why", ll2Why);
        }
        if (done) {
            telemetry.addLine("Log: tag LLBench in /sdcard/FIRST/matchlogs");
        }
    }

    /** "a:default  98.5 Hz  drop 0  gap 0.05 s  pipe 0" (one Driver Station line). */
    private static String line(final CameraStream s, final double now) {
        return s.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return String.format(Locale.ROOT, "%s  %.1f Hz  drop %d  gap %.2f s  pipe %d%s", s.method, st.rateHz(now), st.dropouts(now),
                        st.longestGapSec(now), s.pipeline(), s.connected() ? "" : "  NOT CONNECTED");
            }
        });
    }

    /** PASS / FAIL of the run so far. */
    private String verdict(final double now) {
        final double minConnected = DiagnosticsSettings.Bench.MIN_CONNECTED_FRACTION;
        final int maxDropouts = DiagnosticsSettings.Bench.MAX_DROPOUTS;
        CameraStream.StatsReader<String> judge = new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return StreamVerdict.problem(st, now, minConnected, maxDropouts);
            }
        };
        CameraStream s2 = ll2;
        String p1 = ll1 == null ? ll1Problem : ll1.withStats(judge);
        String p2 = s2 == null ? "not reached" : s2.withStats(judge);
        String p3 = ds == null ? "" : ds.problem(now);
        return StreamVerdict.verdict(new String[]{"LL1", "LL2", "DS link"}, new String[]{p1, p2, p3});
    }

    /** One log line: time, then per camera method, counts, pipeline, latencies and the frame rate since the last summary. */
    private String summary(double now) {
        double interval = Math.max(1e-6, now - lastLogSec);
        StringBuilder sb = new StringBuilder(String.format(Locale.ROOT, "t=%.1f s", now - playSec));
        CameraStream s2 = ll2;
        long f1 = 0;
        long f2 = 0;
        if (ll1 == null) {
            sb.append(" | LL1 ").append(ll1Problem);
        } else {
            f1 = frames(ll1);
            sb.append(" | LL1 ").append(describe(ll1, now)).append(String.format(Locale.ROOT, ", last %.0f s %.1f Hz",
                    interval, (f1 - ll1FramesAtLog) / interval));
        }
        if (s2 == null) {
            sb.append(" | LL2 not reached (").append(probeStatus).append(')');
        } else {
            f2 = frames(s2);
            sb.append(" | LL2 ").append(describe(s2, now)).append(String.format(Locale.ROOT, ", last %.0f s %.1f Hz",
                    interval, (f2 - ll2FramesAtLog) / interval));
        }
        if (ds != null) {
            sb.append(" | DS ").append(nch == null ? "flag not readable; " : "").append(ds.describe(now));
        }
        sb.append(String.format(Locale.ROOT, " | loop last %.0f s %s, run %s", interval, loopInterval.describe(), loopRun.describe()));
        loopInterval.reset();
        ll1FramesAtLog = f1;
        ll2FramesAtLog = f2;
        lastLogSec = now;
        return sb.toString();
    }

    private static long frames(CameraStream s) {
        return s.withStats(new CameraStream.StatsReader<Long>() {
            @Override
            public Long read(StreamStats st) {
                return st.frames();
            }
        });
    }

    private static String describe(final CameraStream s, final double now) {
        String counts = s.withStats(new CameraStream.StatsReader<String>() {
            @Override
            public String read(StreamStats st) {
                return st.describe(now);
            }
        });
        return "[" + s.method + "] " + counts + ", pipe " + s.pipeline() + ", " + s.latencies() + (s.connected() ? "" : ", NOT CONNECTED");
    }

    /** "m:ss". */
    private static String clock(double sec) {
        int s = (int) Math.max(0, sec);
        return String.format(Locale.ROOT, "%d:%02d", s / (int) SEC_PER_MIN, s % (int) SEC_PER_MIN);
    }

    /**
     * Logs what the SDK shows of the Driver Station link at INIT (read-only public calls of NetworkConnectionHandler). Its byte
     * counters are logged once to show what they hold: in SDK 12.0 they stay 0 (traffic counting is off in RecvLoopRunnable).
     */
    private void logDsLink() {
        try {
            nch = NetworkConnectionHandler.getInstance();
            InetAddress peer = nch.getCurrentPeerAddr();
            BenchLog.log(String.format(Locale.ROOT, "DS link (RC side): connected %b, DS address %s, SDK rx %d B tx %d B %d B/s",
                    nch.isPeerConnected(), peer == null ? "none" : peer.getHostAddress(), nch.getRxDataCount(), nch.getTxDataCount(),
                    nch.getBytesPerSecond()));
        } catch (Throwable e) {
            nch = null;
            BenchLog.log("DS link flag not readable (" + BenchNet.describe(e) + "): DS losses not counted, loop period still is");
        }
    }

    /** The SDK's "DS connected" flag: false after 2 s with no DS packet. True if it cannot be read (then no loss is counted). */
    private boolean dsUp() {
        try {
            return nch == null || nch.isPeerConnected();
        } catch (Throwable e) {
            return true;
        }
    }

    /**
     * At a FAIL: logs LL #2's routing state and names the reason (no interface, no address, no route, route but no reply, reply
     * but bad data) from it and LL #2's last reply. Local reads only, so it may run in stop().
     */
    private void diagnoseFail(String when) {
        CameraStream s2 = ll2;
        int reply = s2 == null ? probeReply : s2.reply();
        RouteProbe.Snapshot route = RouteProbe.take(cm, DiagnosticsSettings.Bench.LL1_IP, DiagnosticsSettings.Bench.LL2_IP);
        BenchLog.lines("FAIL " + when + " routing: ", route.lines);
        String why = route.reason(reply);
        failWhy = why.isEmpty() ? "LL2 link OK now" : why;
        BenchLog.log("FAIL " + when + " reason LL2: " + (why.isEmpty() ? "none, LL2 replies now (the FAIL is dropouts, LL1 or the DS link)"
                : why) + " (last reply " + LinkDiagnosis.replyText(reply) + (s2 == null ? ", never reached" : ", " + s2.method) + ")");
    }

    @Override
    public void stop() {
        double now = CameraStream.nowSec();
        boolean dsUpNow = dsUp();
        if (playing && !done) {
            ds.sample(now, dsUpNow, gamepad1.timestamp, gamepad2.timestamp);   // a DS loss is what stops a running OpMode
            BenchLog.log("STOPPED EARLY (INCOMPLETE) " + summary(now));
            String soFar = verdict(now);
            BenchLog.log("RESULT so far: " + soFar);
            if (soFar.startsWith("FAIL")) {
                diagnoseFail("STOP");   // local reads only (a file, interface list), no network traffic
            }
        }
        if (nch != null && !dsUpNow) {
            BenchLog.log("DS link LOST at STOP: the SDK stops a running OpMode after 2 s without a packet from the Driver Station");
        }
        if (probe != null) {
            probe.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        if (diag != null) {
            diag.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        if (ll1 != null) {
            ll1.stop();
        }
        CameraStream s2 = ll2;
        if (s2 != null) {
            s2.stop();
        }
        if (callback != null && cm != null) {
            try {
                cm.unregisterNetworkCallback(callback);
            } catch (Throwable e) {
                BenchLog.log("network callback release failed: " + BenchNet.describe(e));
            }
            callback = null;
        }
        BenchLog.log("STOP: threads ended, network callback released; nothing on the hub was changed");
    }
}

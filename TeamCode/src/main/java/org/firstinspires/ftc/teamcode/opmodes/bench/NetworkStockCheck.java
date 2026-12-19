package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.util.ArrayList;
import java.util.List;

import android.content.Context;
import android.net.ConnectivityManager;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.text.ScreenText;

/**
 * "Bench: Network Stock Check": ONLY lists the hub's network interfaces, Android networks and routes (read-only commands) to the
 * log (tag "LLBench"), and shows two signatures on screen: interfaces + Android networks, and the routing (policy rules and every
 * route table, where a kept routing change would show). Run it before a bench run and again after a reboot: the same signatures (and
 * the same log lines) = the hub is back to stock. It changes nothing, so it cannot itself make a difference. No buttons, no motors.
 */
@TeleOp(name = "Bench: Network Stock Check", group = "Bench")
public class NetworkStockCheck extends OpMode {
    /** UP interfaces shown on the Driver Station (the rest is in the log). */
    private static final int SCREEN_INTERFACES = 6;

    private BenchWorker worker;
    private volatile String signature = "listing...";
    private volatile String routing = "listing...";
    private volatile List<String> upIpv4 = new ArrayList<String>();
    private volatile int androidNetworks = -1;

    @Override
    public void init() {
        BenchLog.start("Bench: Network Stock Check INIT");
        final ConnectivityManager cm = (ConnectivityManager) hardwareMap.appContext.getSystemService(Context.CONNECTIVITY_SERVICE);
        worker = new BenchWorker("stock-check");
        worker.submit(new Runnable() {
            @Override
            public void run() {
                // The signature covers names, states, addresses and routes, not capabilities (Wi-Fi signal strength changes them)
                // and not Android's network numbers (given out again in boot order).
                List<String> lines = NetProbe.interfaces();
                List<String> nets = NetProbe.networks(cm, false);
                androidNetworks = nets.size();
                for (String n : nets) {
                    lines.add(n.replaceFirst("^net \\S+ ", ""));
                }
                upIpv4 = NetProbe.upIpv4();
                NetProbe.logEverything("stock", cm, worker);
                signature = BenchNet.signature(lines);
                BenchLog.log("stock check signature " + signature + " (" + lines.size() + " lines: interfaces + android networks)");
                // Routing: policy rules and all route tables (LinkProperties does not show them), without the IPv6 expires countdown.
                List<String> rules = new ArrayList<String>();
                for (String[] cmd : new String[][]{{"ip", "rule"}, {"ip", "route", "show", "table", "all"}}) {
                    if (worker.stopped()) {
                        return;
                    }
                    for (String line : NetProbe.listing(cmd, worker)) {
                        rules.add(BenchNet.stableRouteLine(line));
                    }
                }
                routing = BenchNet.signature(rules);
                BenchLog.lines("stock routing line: ", rules);
                BenchLog.log("stock check routing signature " + routing + " (" + rules.size() + " lines: ip rule + ip route show table all)");
            }
        });
    }

    @Override
    public void init_loop() {
        show();
    }

    @Override
    public void loop() {
        show();
    }

    private void show() {
        line("Lists only, changes nothing");
        line("Same after a reboot = stock");
        data("Signature", signature);
        data("Routing", routing);
        List<String> up = upIpv4;
        for (int i = 0; i < Math.min(up.size(), SCREEN_INTERFACES); i++) {
            line(up.get(i));
        }
        data("Android networks", androidNetworks < 0 ? "..." : String.valueOf(androidNetworks));
        line("Full listing in the log, tag LLBench");
    }

    @Override
    public void stop() {
        if (worker != null) {
            worker.stop(DiagnosticsSettings.Bench.STOP_WAIT_MS);
        }
        BenchLog.log("stock check STOP");
    }

    /** "caption: value" in lines of at most ScreenText.MAX characters. */
    private void data(String caption, Object value) {
        line(caption + ": " + value);
    }

    /** Text in lines of at most ScreenText.MAX characters (a long one goes on over the next line). */
    private void line(String text) {
        for (String l : ScreenText.wrap(text)) {
            telemetry.addLine(l);
        }
    }
}

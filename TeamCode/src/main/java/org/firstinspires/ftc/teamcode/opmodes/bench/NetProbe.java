package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.io.BufferedReader;
import java.io.Closeable;
import java.io.InputStreamReader;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;
import java.util.Locale;

import android.net.ConnectivityManager;
import android.net.LinkAddress;
import android.net.LinkProperties;
import android.net.Network;
import android.net.NetworkCapabilities;
import android.net.RouteInfo;

import org.firstinspires.ftc.teamcode.config.DiagnosticsSettings;
import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;

/**
 * READ-ONLY network listings of the Control Hub for the bench OpModes: Java network interfaces, Android networks (interface,
 * addresses, routes, capabilities) and the output of listing-only commands ({@code ip addr}, {@code ip route}, {@code ip rule},
 * {@code getprop}). Nothing here changes a setting, a route or a file. Blocking: call on a {@link BenchWorker}.
 */
public final class NetProbe {
    /** Listing-only commands (they print, they change nothing). */
    public static final String[][] LISTING_COMMANDS = {
            {"ip", "addr"},
            {"ip", "route", "show", "table", "all"},
            {"ip", "rule"},
            {"getprop"}};
    /** Only getprop lines with one of these words are logged (the rest is not about the network). */
    private static final List<String> GETPROP_WORDS = Arrays.asList("eth", "dhcp", "net.", "usb", "rndis", "tether", "ipv4");

    /** Our own IPv4 address on a camera's /24 and its interface. */
    public static final class LocalAddress {
        public final InetAddress address;
        public final String iface;

        LocalAddress(InetAddress address, String iface) {
            this.address = address;
            this.iface = iface;
        }

        @Override
        public String toString() {
            return iface + " " + address.getHostAddress();
        }
    }

    private NetProbe() {
    }

    /** One line per Java network interface: name, up, loopback, MTU, every address with its prefix. */
    public static List<String> interfaces() {
        List<String> out = new ArrayList<String>();
        try {
            Enumeration<NetworkInterface> all = NetworkInterface.getNetworkInterfaces();
            if (all == null) {
                out.add("(no interfaces listed)");
                return out;
            }
            for (NetworkInterface ni : Collections.list(all)) {
                StringBuilder sb = new StringBuilder(ni.getName());
                try {
                    sb.append(ni.isUp() ? " UP" : " down").append(ni.isLoopback() ? " loopback" : "").append(" mtu ").append(ni.getMTU());
                } catch (Throwable e) {
                    sb.append(" (state unreadable: ").append(BenchNet.describe(e)).append(')');
                }
                sb.append(" addrs [");
                boolean first = true;
                for (InterfaceAddress a : ni.getInterfaceAddresses()) {
                    sb.append(first ? "" : ", ").append(a.getAddress().getHostAddress()).append('/').append(a.getNetworkPrefixLength());
                    first = false;
                }
                out.add(sb.append(']').toString());
            }
        } catch (Throwable e) {
            out.add("interface listing failed: " + BenchNet.describe(e));
        }
        Collections.sort(out);
        return out;
    }

    /** Short "eth0 172.29.0.2" text of every UP non-loopback interface with an IPv4 address (Driver Station screen). */
    public static List<String> upIpv4() {
        List<String> out = new ArrayList<String>();
        try {
            Enumeration<NetworkInterface> all = NetworkInterface.getNetworkInterfaces();
            if (all == null) {
                return out;
            }
            for (NetworkInterface ni : Collections.list(all)) {
                if (!ni.isUp() || ni.isLoopback()) {
                    continue;
                }
                for (InterfaceAddress a : ni.getInterfaceAddresses()) {
                    if (a.getAddress() instanceof Inet4Address) {
                        out.add(ni.getName() + " " + a.getAddress().getHostAddress());
                    }
                }
            }
        } catch (Throwable e) {
            out.add("listing failed: " + BenchNet.describe(e));
        }
        Collections.sort(out);
        return out;
    }

    /** Our IPv4 address on the same /24 as {@code cameraIp}, or null if no interface has one. */
    public static LocalAddress localAddressFor(String cameraIp) {
        try {
            Enumeration<NetworkInterface> all = NetworkInterface.getNetworkInterfaces();
            if (all == null) {
                return null;
            }
            for (NetworkInterface ni : Collections.list(all)) {
                for (InterfaceAddress a : ni.getInterfaceAddresses()) {
                    InetAddress ip = a.getAddress();
                    if (ip instanceof Inet4Address && BenchNet.sameSlash24(ip.getHostAddress(), cameraIp)) {
                        return new LocalAddress(ip, ni.getName());
                    }
                }
            }
        } catch (Throwable e) {
            BenchLog.log("localAddressFor " + cameraIp + " failed: " + BenchNet.describe(e));
        }
        return null;
    }

    /** One line per Android network: id, interface, addresses, routes, then (if asked) its capabilities. */
    @SuppressWarnings("deprecation")   // getAllNetworks: deprecated only from Android 12; the Control Hub runs Android 7
    public static List<String> networks(ConnectivityManager cm, boolean withCapabilities) {
        List<String> out = new ArrayList<String>();
        if (cm == null) {
            out.add("(no ConnectivityManager)");
            return out;
        }
        try {
            Network[] all = cm.getAllNetworks();
            if (all.length == 0) {
                out.add("(no Android networks)");
            }
            for (Network n : all) {
                StringBuilder sb = new StringBuilder("net ").append(n);
                LinkProperties lp = cm.getLinkProperties(n);
                if (lp == null) {
                    sb.append(" (no link properties)");
                } else {
                    sb.append(" iface ").append(lp.getInterfaceName()).append(" addrs ").append(lp.getLinkAddresses())
                            .append(" routes ").append(routes(lp));
                }
                if (withCapabilities) {
                    NetworkCapabilities caps = cm.getNetworkCapabilities(n);
                    sb.append(" caps ").append(caps == null ? "none" : caps.toString());
                }
                out.add(sb.toString());
            }
        } catch (Throwable e) {
            out.add("network listing failed: " + BenchNet.describe(e));
        }
        Collections.sort(out);
        return out;
    }

    /** The Android network with an address on the camera's /24, else one with a non-default route to it; null if none. */
    @SuppressWarnings("deprecation")   // getAllNetworks: see networks()
    public static Network networkFor(ConnectivityManager cm, String cameraIp) {
        if (cm == null) {
            return null;
        }
        try {
            InetAddress camera = InetAddress.getByName(cameraIp);   // an IP literal: no DNS lookup
            Network byRoute = null;
            for (Network n : cm.getAllNetworks()) {
                LinkProperties lp = cm.getLinkProperties(n);
                if (lp == null) {
                    continue;
                }
                for (LinkAddress a : lp.getLinkAddresses()) {
                    if (a.getAddress() instanceof Inet4Address && BenchNet.sameSlash24(a.getAddress().getHostAddress(), cameraIp)) {
                        return n;
                    }
                }
                for (RouteInfo r : lp.getRoutes()) {
                    if (byRoute == null && !r.isDefaultRoute() && r.matches(camera)) {
                        byRoute = n;
                    }
                }
            }
            return byRoute;
        } catch (Throwable e) {
            BenchLog.log("networkFor " + cameraIp + " failed: " + BenchNet.describe(e));
            return null;
        }
    }

    private static String routes(LinkProperties lp) {
        List<String> out = new ArrayList<String>();
        for (RouteInfo r : lp.getRoutes()) {
            out.add(r.getDestination() + (r.hasGateway() ? " via " + r.getGateway().getHostAddress() : "") + " dev " + r.getInterface());
        }
        return out.toString();
    }

    /**
     * Runs one listing-only command (see {@link #LISTING_COMMANDS}) and returns its output lines (at most EXEC_MAX_LINES), or the
     * error. The process is stopped after EXEC_TIMEOUT_MS. SELinux may refuse it: that is a result, not a failure.
     */
    public static List<String> listing(String[] command, BenchWorker worker) {
        List<String> out = new ArrayList<String>();
        String text = words(command);
        boolean getprop = command[0].equals("getprop");
        Process p = null;
        Thread dog = null;
        try {
            p = new ProcessBuilder(command).redirectErrorStream(true).start();
            final Process proc = p;
            worker.track(new Closeable() {
                @Override
                public void close() {
                    proc.destroy();
                }
            });
            // Watchdog: Process.waitFor(timeout) needs Android 8, the Control Hub runs 7.
            dog = new Thread(new Runnable() {
                @Override
                public void run() {
                    try {
                        Thread.sleep(DiagnosticsSettings.Bench.EXEC_TIMEOUT_MS);
                        proc.destroy();
                    } catch (InterruptedException ignored) {
                        // finished in time
                    }
                }
            }, "LLBench-exec-timeout");
            dog.setDaemon(true);
            dog.start();
            BufferedReader r = new BufferedReader(new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8));
            String line;
            int kept = 0;
            int skipped = 0;
            while ((line = r.readLine()) != null) {
                if (getprop && !mentionsNetwork(line)) {
                    continue;
                }
                if (kept < DiagnosticsSettings.Bench.EXEC_MAX_LINES) {
                    out.add(line);
                    kept++;
                } else {
                    skipped++;
                }
            }
            r.close();
            int code = p.waitFor();
            out.add(String.format(Locale.ROOT, "(%s: exit %d%s)", text, code, skipped > 0 ? ", " + skipped + " more lines not kept" : ""));
        } catch (Throwable e) {
            out.add("(" + text + " could not run: " + BenchNet.describe(e) + ")");
        } finally {
            worker.track(null);
            if (dog != null) {
                dog.interrupt();
            }
            if (p != null) {
                p.destroy();
            }
        }
        return out;
    }

    /** The words joined by spaces (String.join needs Android 8). */
    private static String words(String[] parts) {
        StringBuilder sb = new StringBuilder();
        for (String p : parts) {
            sb.append(sb.length() == 0 ? "" : " ").append(p);
        }
        return sb.toString();
    }

    private static boolean mentionsNetwork(String line) {
        String lower = line.toLowerCase(Locale.ROOT);
        for (String w : GETPROP_WORDS) {
            if (lower.contains(w)) {
                return true;
            }
        }
        return false;
    }

    /** Logs every listing (interfaces, networks with capabilities, each listing command) with the prefix "label". */
    public static void logEverything(String label, ConnectivityManager cm, BenchWorker worker) {
        BenchLog.lines(label + " iface: ", interfaces());
        BenchLog.lines(label + " android: ", networks(cm, true));
        for (String[] cmd : LISTING_COMMANDS) {
            if (worker.stopped()) {
                return;
            }
            BenchLog.lines(label + " $ " + words(cmd) + ": ", listing(cmd, worker));
        }
    }
}

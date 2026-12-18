package org.firstinspires.ftc.teamcode.opmodes.bench;

import java.io.BufferedReader;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.net.Inet4Address;
import java.net.InterfaceAddress;
import java.net.NetworkInterface;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Enumeration;
import java.util.List;

import android.net.ConnectivityManager;
import android.net.LinkProperties;
import android.net.Network;
import android.net.RouteInfo;

import org.firstinspires.ftc.teamcode.logic.bench.BenchNet;
import org.firstinspires.ftc.teamcode.logic.bench.LinkDiagnosis;
import org.firstinspires.ftc.teamcode.logic.bench.RouteTable;

/**
 * READ-ONLY routing state for LL #2, readable without root: is there a camera-like interface besides LL #1's, do we have an
 * address on LL #2's subnet, and does a route cover LL #2? Routes come from /proc/net/route if it can be read (the kernel's main
 * table), and also from Android's LinkProperties when that file cannot be read or shows no route (Android keeps a table per
 * network). The source is logged. Local reads only (a file, the interface list, ConnectivityManager): no network traffic.
 */
public final class RouteProbe {
    /** The kernel's IPv4 route table (main table), world-readable on Android 7. */
    private static final String PROC_NET_ROUTE = "/proc/net/route";
    /** Most lines read from /proc/net/route. */
    private static final int MAX_ROUTE_LINES = 200;

    /** What was found, and the lines for the log. */
    public static final class Snapshot {
        /** A camera-like interface other than LL #1's is up (or we have an address on LL #2's subnet). */
        public boolean iface;
        /** Our address on LL #2's /24 ("eth1 172.29.1.2"), or "" if none. */
        public String address = "";
        /** The route that covers LL #2 ("172.29.1.0/24 dev eth1 (proc)"), or "" if none. */
        public String route = "";
        /** Where the routes were read: "proc", "android" or "proc+android". */
        public String routeSource = "";
        public final List<String> lines = new ArrayList<String>();

        /** The reason for {@code reply} (a LinkDiagnosis.REPLY_ value), or "" if the reply was good. */
        public String reason(int reply) {
            return LinkDiagnosis.classify(iface, !address.isEmpty(), !route.isEmpty(), reply);
        }

        /** "iface yes, address eth1 172.29.1.2, route 172.29.1.0/24 dev eth1 (proc)" for one log line. */
        public String summary() {
            return "iface " + (iface ? "yes" : "NO") + ", address " + (address.isEmpty() ? "NONE" : address) + ", route "
                    + (route.isEmpty() ? "NONE" : route) + " [routes from " + routeSource + "]";
        }
    }

    private RouteProbe() {
    }

    /** Reads the routing state for {@code ll2Ip}; interfaces with an address on {@code ll1Ip}'s /24 are LL #1's. Never throws. */
    public static Snapshot take(ConnectivityManager cm, String ll1Ip, String ll2Ip) {
        Snapshot s = new Snapshot();
        interfaces(s, ll1Ip, ll2Ip);

        List<String> raw = new ArrayList<String>();
        String procError = readProc(raw);
        RouteTable.Route best = null;
        if (procError == null) {
            List<RouteTable.Route> routes = RouteTable.parseProcNetRoute(raw);
            s.lines.add(PROC_NET_ROUTE + " (main table, " + routes.size() + " up routes): " + routes);
            best = RouteTable.bestRouteTo(routes, ll2Ip, false);
            s.routeSource = "proc";
        } else {
            s.lines.add(PROC_NET_ROUTE + " not readable: " + procError);
        }
        if (best == null) {
            List<RouteTable.Route> routes = androidRoutes(cm, s.lines);
            s.lines.add("android LinkProperties routes (" + routes.size() + "): " + routes);
            best = RouteTable.bestRouteTo(routes, ll2Ip, false);
            s.routeSource = s.routeSource.isEmpty() ? "android" : "proc+android";
        }
        s.route = best == null ? "" : best + " (" + best.source + ")";
        s.lines.add("LL2 " + ll2Ip + ": " + s.summary());
        return s;
    }

    /** Fills iface and address, and logs every non-loopback interface with its IPv4 addresses. */
    private static void interfaces(Snapshot s, String ll1Ip, String ll2Ip) {
        List<String> seen = new ArrayList<String>();
        List<String> candidates = new ArrayList<String>();
        try {
            Enumeration<NetworkInterface> all = NetworkInterface.getNetworkInterfaces();
            for (NetworkInterface ni : all == null ? Collections.<NetworkInterface>emptyList() : Collections.list(all)) {
                if (ni.isLoopback()) {
                    continue;
                }
                boolean up = ni.isUp();
                boolean ll1 = false;
                List<String> v4 = new ArrayList<String>();
                for (InterfaceAddress a : ni.getInterfaceAddresses()) {
                    if (!(a.getAddress() instanceof Inet4Address)) {
                        continue;
                    }
                    String ip = a.getAddress().getHostAddress();
                    v4.add(ip + "/" + a.getNetworkPrefixLength());
                    ll1 |= BenchNet.sameSlash24(ip, ll1Ip);
                    if (s.address.isEmpty() && BenchNet.sameSlash24(ip, ll2Ip)) {
                        s.address = ni.getName() + " " + ip;
                    }
                }
                seen.add(ni.getName() + (up ? " UP " : " down ") + v4 + (ll1 ? " (LL1)" : ""));
                if (up && !ll1 && LinkDiagnosis.cameraLike(ni.getName())) {
                    candidates.add(ni.getName());
                }
            }
        } catch (Throwable e) {
            seen.add("interface listing failed: " + BenchNet.describe(e));
        }
        Collections.sort(seen);
        s.iface = !s.address.isEmpty() || !candidates.isEmpty();
        s.lines.add("interfaces (IPv4): " + seen);
        s.lines.add("camera-like UP interfaces besides LL1's (eth/usb/rndis/enx): " + candidates);
    }

    /** Reads /proc/net/route into {@code out}; returns null, or the error text if it cannot be read (SELinux, missing). */
    private static String readProc(List<String> out) {
        BufferedReader r = null;
        try {
            r = new BufferedReader(new InputStreamReader(new FileInputStream(PROC_NET_ROUTE), StandardCharsets.US_ASCII));
            String line;
            while ((line = r.readLine()) != null && out.size() < MAX_ROUTE_LINES) {
                out.add(line);
            }
            return null;
        } catch (Throwable e) {
            return BenchNet.describe(e);
        } finally {
            if (r != null) {
                try {
                    r.close();
                } catch (Throwable ignored) {
                    // read-only file
                }
            }
        }
    }

    /** IPv4 routes of every Android network (source "android"). */
    @SuppressWarnings("deprecation")   // getAllNetworks: deprecated only from Android 12; the Control Hub runs Android 7
    private static List<RouteTable.Route> androidRoutes(ConnectivityManager cm, List<String> log) {
        List<RouteTable.Route> out = new ArrayList<RouteTable.Route>();
        if (cm == null) {
            log.add("no ConnectivityManager: no android routes");
            return out;
        }
        try {
            for (Network n : cm.getAllNetworks()) {
                LinkProperties lp = cm.getLinkProperties(n);
                if (lp == null) {
                    continue;
                }
                for (RouteInfo ri : lp.getRoutes()) {
                    if (!(ri.getDestination().getAddress() instanceof Inet4Address)) {
                        continue;
                    }
                    String gw = ri.getGateway() == null ? null : ri.getGateway().getHostAddress();
                    String iface = ri.getInterface() == null ? lp.getInterfaceName() : ri.getInterface();
                    out.add(RouteTable.of(iface, ri.getDestination().getAddress().getHostAddress(), ri.getDestination().getPrefixLength(),
                            gw, "android"));
                }
            }
        } catch (Throwable e) {
            log.add("android route listing failed: " + BenchNet.describe(e));
        }
        return out;
    }
}

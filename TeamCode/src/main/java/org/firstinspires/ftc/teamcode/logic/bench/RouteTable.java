package org.firstinspires.ftc.teamcode.logic.bench;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * IPv4 routes for the bench: read-only parse of the Linux file /proc/net/route (columns Iface, Destination, Gateway, Flags, ...,
 * Mask; addresses as little-endian hex, "0001A8C0" = 192.168.1.0), routes built from Android's LinkProperties, and "which route
 * would carry this address". Note: /proc/net/route lists only the kernel's MAIN table; Android also keeps routes in a table per
 * network, so a missing route there is not the whole story. Plain Java.
 */
public final class RouteTable {
    /** Route flag: the route is up. */
    public static final int RTF_UP = 0x1;
    /** Route flag: the route goes through a gateway. */
    public static final int RTF_GATEWAY = 0x2;

    /** Columns of /proc/net/route used here: Iface, Destination, Gateway, Flags (hex), Mask. */
    private static final int COL_IFACE = 0;
    private static final int COL_DEST = 1;
    private static final int COL_GATEWAY = 2;
    private static final int COL_FLAGS = 3;
    private static final int COL_MASK = 7;
    /** Number base of the hex columns of /proc/net/route. */
    private static final int HEX = 16;
    /** Hex digits of one IPv4 address in /proc/net/route. */
    private static final int HEX_DIGITS = 8;
    /** Bits in an IPv4 address. */
    private static final int IPV4_BITS = 32;
    /** All 32 bits of an IPv4 address set. */
    private static final long ALL_BITS = 0xFFFFFFFFL;
    /** Bits in one octet, and one octet's value mask. */
    private static final int OCTET_BITS = 8;
    private static final int OCTET_MASK = 0xFF;
    /** Octets in an IPv4 address. */
    private static final int OCTETS = 4;

    private RouteTable() {
    }

    /** One IPv4 route. Addresses are 32-bit values, first octet highest ("172.29.1.0" = 0xAC1D0100). */
    public static final class Route {
        public final String iface;
        public final long destination;
        public final long mask;
        public final long gateway;
        public final int flags;
        /** Where it was read: "proc" or "android". */
        public final String source;

        public Route(String iface, long destination, long mask, long gateway, int flags, String source) {
            this.iface = iface;
            this.destination = destination & ALL_BITS;
            this.mask = mask & ALL_BITS;
            this.gateway = gateway & ALL_BITS;
            this.flags = flags;
            this.source = source;
        }

        /** Bits set in the mask (24 for 255.255.255.0). */
        public int prefixLength() {
            return Long.bitCount(mask);
        }

        /** True for 0.0.0.0/0 (the route for everything without a better one). */
        public boolean isDefault() {
            return mask == 0;
        }

        /** True if this route covers {@code ip} (a dotted IPv4 address); false if it is not one. */
        public boolean covers(String ip) {
            long v = ipValue(ip);
            return v >= 0 && (v & mask) == (destination & mask);
        }

        /** "172.29.1.0/24 dev eth1" (with "via 1.2.3.4" for a gateway route). */
        @Override
        public String toString() {
            return dotted(destination) + "/" + prefixLength() + (gateway != 0 ? " via " + dotted(gateway) : "") + " dev " + iface;
        }
    }

    /** A route from Android's LinkProperties: destination "172.29.1.0", prefix 24, gateway ("0.0.0.0" or null = none). */
    public static Route of(String iface, String destination, int prefixLength, String gateway, String source) {
        long dest = Math.max(0, ipValue(destination));
        int bits = Math.max(0, Math.min(IPV4_BITS, prefixLength));
        long mask = bits == 0 ? 0 : (ALL_BITS << (IPV4_BITS - bits)) & ALL_BITS;
        long gw = Math.max(0, ipValue(gateway));
        return new Route(iface, dest, mask, gw, RTF_UP | (gw != 0 ? RTF_GATEWAY : 0), source);
    }

    /**
     * The UP routes in the lines of /proc/net/route (the header line and broken lines are skipped). Each has source "proc".
     */
    public static List<Route> parseProcNetRoute(List<String> lines) {
        List<Route> out = new ArrayList<Route>();
        if (lines == null) {
            return out;
        }
        for (String line : lines) {
            if (line == null) {
                continue;
            }
            String[] col = line.trim().split("\\s+");
            if (col.length <= COL_MASK || col[COL_IFACE].equals("Iface")) {
                continue;
            }
            long dest = hexLe(col[COL_DEST]);
            long gw = hexLe(col[COL_GATEWAY]);
            long mask = hexLe(col[COL_MASK]);
            int flags;
            try {
                flags = Integer.parseInt(col[COL_FLAGS], HEX);
            } catch (NumberFormatException e) {
                continue;
            }
            if (dest < 0 || gw < 0 || mask < 0 || (flags & RTF_UP) == 0) {
                continue;
            }
            out.add(new Route(col[COL_IFACE], dest, mask, gw, flags, "proc"));
        }
        return out;
    }

    /** The route that would carry {@code ip}: the longest prefix that covers it; null if none (default routes only if allowed). */
    public static Route bestRouteTo(List<Route> routes, String ip, boolean allowDefault) {
        Route best = null;
        if (routes == null) {
            return null;
        }
        for (Route r : routes) {
            if ((allowDefault || !r.isDefault()) && r.covers(ip) && (best == null || r.prefixLength() > best.prefixLength())) {
                best = r;
            }
        }
        return best;
    }

    /** An address of /proc/net/route ("0001A8C0", little-endian hex) as a 32-bit value (192.168.1.0); -1 if it is not one. */
    public static long hexLe(String hex) {
        if (hex == null || hex.length() != HEX_DIGITS) {
            return -1;
        }
        long v;
        try {
            v = Long.parseLong(hex, HEX);
        } catch (NumberFormatException e) {
            return -1;
        }
        long out = 0;
        for (int i = 0; i < OCTETS; i++) {
            out = (out << OCTET_BITS) | ((v >> (i * OCTET_BITS)) & OCTET_MASK);
        }
        return out;
    }

    /** A dotted IPv4 address as a 32-bit value (first octet highest); -1 if it is not one. */
    public static long ipValue(String ip) {
        int[] o = BenchNet.octets(ip);
        if (o == null) {
            return -1;
        }
        long v = 0;
        for (int x : o) {
            v = (v << OCTET_BITS) | x;
        }
        return v;
    }

    /** A 32-bit value as a dotted IPv4 address. */
    public static String dotted(long v) {
        return String.format(Locale.ROOT, "%d.%d.%d.%d", (v >> (3 * OCTET_BITS)) & OCTET_MASK, (v >> (2 * OCTET_BITS)) & OCTET_MASK,
                (v >> OCTET_BITS) & OCTET_MASK, v & OCTET_MASK);
    }
}

package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgWriter.n;
import static org.firstinspires.ftc.teamcode.logic.render.RouteSvgRenderer.*;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.CellSpec;
import org.firstinspires.ftc.teamcode.logic.field.Side;
import org.firstinspires.ftc.teamcode.logic.field.TileGrid;
import org.firstinspires.ftc.teamcode.logic.geometry.ConvexPolygon;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Rect;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTeamRoutes;

/** Print: the light floor, the field pieces and the partner's assumed spot (also drawn again, bigger, in the inset). */
final class PrintField {
    private static final String FLOOR = "#eef0f3";
    private static final String SEAM = "#ffffff";
    private static final String HIVE = "#9aa0a6";
    private static final String FLOWER_RING = "#ef6c00";
    // field words: the picture prints at least 4.65 in wide in the booklet (0.437 pt per px), so 21 px is about 9.2 pt
    private static final double TILE_LABEL_PX = 21.0;
    private static final double WALL_LABEL_PX = 21.0;
    private static final double AREA_LABEL_PX = 21.0;
    /** Letter spacing of the wall and area labels (em): more breaks "WALL" into "WAL L". */
    private static final double LABEL_TRACKING_EM = 0.04;

    private final PrintDrawing d;

    PrintField(PrintDrawing d) {
        this.d = d;
    }
    /** Alliance areas, tiles, tile letters and the border. */
    void floor() {
        d.w.open("g", "id", "field");
        double shown = PrintDrawing.AREA_SHOWN_IN;
        double yMin = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MIN_IN;
        double yMax = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MAX_IN;
        double size = d.f.model().size();
        String red = AutoPlanning.Diagram.RENDER_INK_RED;
        String blue = AutoPlanning.Diagram.RENDER_INK_BLUE;
        // the alliance areas: a faint band along each side wall, named in small letters
        d.w.empty("rect", "class", "alliance-area", "data-alliance", "RED", "x", n(d.sx(-shown)), "y", n(d.sy(yMax)), "width", n(d.len(shown)),
                "height", n(d.len(yMax - yMin)), "fill", red, "fill-opacity", "0.07");
        d.w.empty("rect", "class", "alliance-area", "data-alliance", "BLUE", "x", n(d.sx(size)), "y", n(d.sy(yMax)), "width", n(d.len(shown)),
                "height", n(d.len(yMax - yMin)), "fill", blue, "fill-opacity", "0.07");
        double cy = d.sy((yMin + yMax) / 2.0);
        d.labels.fixed("area-label", null, "RED ALLIANCE AREA", d.sx(-shown) - 11.0, cy, AREA_LABEL_PX, false, "middle", red,
                LABEL_TRACKING_EM * AREA_LABEL_PX, true);
        d.labels.fixed("area-label", null, "BLUE ALLIANCE AREA", d.sx(size + shown) + 11.0, cy, AREA_LABEL_PX, false, "middle", blue,
                LABEL_TRACKING_EM * AREA_LABEL_PX, true);
        tiles();
        for (int col = 0; col < TileGrid.count(); col++) {
            d.labels.fixed("tile-label", null, String.valueOf((char) ('A' + col)), d.sx(TileGrid.centerX(col)), d.yBottom + 22.0, TILE_LABEL_PX,
                    false, "middle", P_MUTED, 0.0, false);
        }
        for (int row = 0; row < TileGrid.count(); row++) {
            d.labels.fixed("tile-label", null, String.valueOf(row + 1), d.x0 - 9.0, d.sy(TileGrid.centerY(row)) + 5.5, TILE_LABEL_PX, false,
                    "end", P_MUTED, 0.0, false);
        }
        d.w.empty("rect", "id", "field-border", "x", n(d.x0), "y", n(d.yTop), "width", n(d.fieldPx), "height", n(d.fieldPx), "fill",
                "none", "stroke", P_BORDER, "stroke-width", "2", "rx", "3");
        d.w.close("g");
    }

    /** One floor color with thin tile seams. */
    void tiles() {
        for (int col = 0; col < TileGrid.count(); col++) {
            for (int row = 0; row < TileGrid.count(); row++) {
                Rect tile = TileGrid.tile(col, row);
                d.w.empty("rect", "class", "tile", "data-tile", TileGrid.name(col, row), "x", n(d.sx(tile.minX)),
                        "y", n(d.sy(tile.maxY)), "width", n(d.len(tile.maxX - tile.minX)), "height", n(d.len(tile.maxY - tile.minY)), "fill",
                        FLOOR, "stroke", SEAM, "stroke-width", "1.5");
            }
        }
    }

    /** The field pieces and the wall labels. */
    void structures() {
        d.w.open("g", "id", "structures");
        shapes();
        double ax = d.x0 + d.fieldPx / 2.0;
        String audience = "AUDIENCE";
        double tracking = LABEL_TRACKING_EM * WALL_LABEL_PX;
        d.labels.fixed("wall-label", "audience-label", audience, ax, d.yBottom + 45.0, WALL_LABEL_PX, false, "middle",
                P_MUTED, tracking, false);
        double half = TextMetrics.width(audience, WALL_LABEL_PX, false, tracking) / 2.0 + 16.0;
        for (int side = -1; side <= 1; side += 2) {
            double cx = ax + side * half;
            d.w.empty("polygon", "class", "compass-arrow", "points", n(cx - 5) + "," + n(d.yBottom + 36) + " " + n(cx + 5) + "," + n(d.yBottom + 36)
                    + " " + n(cx) + "," + n(d.yBottom + 45), "fill", P_MUTED);
        }
        d.labels.fixed("wall-label", "rear-label", "REAR WALL", ax, d.yTop - 10.0, WALL_LABEL_PX, false, "middle", P_MUTED, tracking, false);
        d.w.close("g");
    }

    /** HIVE, FLOWERs, GARDENs and LOADING ZONEs, without words. */
    void shapes() {
        Rect frame = d.f.hiveFrame();
        d.w.empty("rect", "id", "hive-frame", "x", n(d.sx(frame.minX)), "y", n(d.sy(frame.maxY)), "width", n(d.len(frame.maxX - frame.minX)),
                "height", n(d.len(frame.maxY - frame.minY)), "fill", HIVE, "fill-opacity", "0.16", "stroke", HIVE,
                "stroke-width", "1.2", "rx", "2");
        d.w.open("g", "id", "hive-solid");
        for (ConvexPolygon piece : d.f.model().hiveSolid().pieces()) {
            StringBuilder pts = new StringBuilder();
            for (int i = 0; i < piece.size(); i++) {
                pts.append(i == 0 ? "" : " ").append(d.pt(piece.corner(i).x, piece.corner(i).y));
            }
            d.w.empty("polygon", "class", "hive-foot", "points", pts.toString(), "fill", HIVE, "fill-opacity", "0.5", "stroke",
                    "none");
        }
        d.w.close("g");
        for (Alliance h : Alliance.values()) {
            hive(h);
        }
        for (int i = 0; i < d.f.flowerPlates().size(); i++) {
            flower(i);
        }
        for (Alliance g : Alliance.values()) {
            garden(g);
            loadingZone(g);
        }
    }

    /** One HIVE: its DOWN cell (dashed) and UP cell (soft filled, opening drawn thicker) at match start; the other alliance's fainter. */
    private void hive(Alliance h) {
        Side up = d.f.model().initialUpSide(h);
        String color = RouteSvgRenderer.inkFor(h);
        String strong = h == d.alliance ? "1" : "0.5";
        d.w.open("g", "class", "hive", "data-alliance", h.name());
        for (int pass = 0; pass < 2; pass++) {
            boolean isUp = pass == 1;
            Side side = isUp ? up : up.opposite();
            Rect plan = d.f.cellPlan(h, side, isUp);
            CellSpec cell = d.f.model().cell(h, side);
            d.w.open("g", "class", isUp ? "cell cell-up" : "cell cell-down", "data-alliance", h.name(), "data-side", side.name());
            String x = n(d.sx(plan.minX));
            String y = n(d.sy(plan.maxY));
            String width = n(d.len(plan.maxX - plan.minX));
            String height = n(d.len(plan.maxY - plan.minY));
            if (isUp) {
                d.w.empty("rect", "x", x, "y", y, "width", width, "height", height, "fill", color, "fill-opacity",
                        h == d.alliance ? "0.22" : "0.10", "stroke", color, "stroke-width", "1.5", "stroke-opacity", strong, "rx", "2");
                double lipY = side == Side.AUDIENCE ? plan.minY : plan.maxY;
                d.w.empty("line", "class", "cell-opening", "x1", n(d.sx(plan.minX)), "y1", n(d.sy(lipY)), "x2", n(d.sx(plan.maxX)), "y2",
                        n(d.sy(lipY)), "stroke", color, "stroke-width", "3", "stroke-opacity", strong);
                d.w.empty("circle", "class", "aim-point", "cx", n(d.sx(cell.originX)), "cy", n(d.sy(cell.originY)), "r", "3", "fill",
                        "#ffffff", "stroke", color, "stroke-width", "1.5");
            } else {
                d.w.empty("rect", "x", x, "y", y, "width", width, "height", height, "fill", "#ffffff", "fill-opacity", "0.5", "stroke",
                        color, "stroke-width", "1.2", "stroke-dasharray", "4 3", "stroke-opacity", strong, "rx", "2");
            }
            // only a cell that comes up for the route is named (the fill says UP or DOWN); the inset has no words
            if (!d.inInset && !isUp && d.comesUpForTheRoute(h, side)) {
                d.labels.upAfterTip("cell" + h + side, d.sx((plan.minX + plan.maxX) / 2.0), d.sy(plan.maxY), d.sy(plan.minY),
                        side == Side.AUDIENCE, color);
            }
            d.w.close("g");
        }
        d.w.close("g");
    }

    /** The radius (px) of a FLOWER's ring. */
    private double flowerRadiusPx(Rect plate) {
        return d.len(Math.max(plate.maxX - plate.minX, plate.maxY - plate.minY) / 2.0);
    }

    /** An orange ring with its POLLEN in the middle; {@code fill} is the ring's inside. */
    private void flowerRing(int i, String fill) {
        Point2 c = d.f.flowerCenter(i);
        d.w.empty("circle", "class", "none".equals(fill) ? null : "flower-ring", "cx", n(d.sx(c.x)), "cy", n(d.sy(c.y)), "r",
                n(flowerRadiusPx(d.f.flowerPlates().get(i))), "fill", fill, "stroke", FLOWER_RING, "stroke-width", "2");
        d.w.empty("circle", "cx", n(d.sx(c.x)), "cy", n(d.sy(c.y)), "r", n(d.len(1.4)), "fill", POLLEN_FILL, "stroke", POLLEN_STROKE,
                "stroke-width", "1");
    }

    private void flower(int i) {
        d.w.open("g", "class", "flower", "data-flower", Integer.toString(i + 1));
        flowerRing(i, "#ffffff");
        d.w.close("g");
    }

    private void garden(Alliance g) {
        Rect z = d.f.garden(g);
        String color = RouteSvgRenderer.inkFor(g);
        d.w.open("g", "class", "garden", "data-alliance", g.name());
        d.w.empty("rect", "x", n(d.sx(z.minX)), "y", n(d.sy(z.maxY)), "width", n(d.len(z.maxX - z.minX)), "height", n(d.len(z.maxY - z.minY)),
                "fill", color, "fill-opacity", "0.06", "stroke", "none", "stroke-width", "1");
        for (Point2 p : d.f.gardenPollen(g)) {
            pollen("pollen", insideBorder(p), null);
        }
        d.w.close("g");
    }

    private void pollen(String cls, Point2 p, String opacity) {
        d.w.empty("circle", "class", cls, "cx", n(d.sx(p.x)), "cy", n(d.sy(p.y)), "r", n(d.len(FieldGeometry.POLLEN_DIAMETER_IN / 2.0)),
                "fill", POLLEN_FILL, "fill-opacity", opacity, "stroke", POLLEN_STROKE, "stroke-width", "1");
    }

    private void loadingZone(Alliance g) {
        Rect z = d.f.loadingZone(g);
        String color = RouteSvgRenderer.inkFor(g);
        d.w.open("g", "class", "loading-zone", "data-alliance", g.name());
        d.w.empty("rect", "x", n(d.sx(z.minX)), "y", n(d.sy(z.maxY)), "width", n(d.len(z.maxX - z.minX)), "height", n(d.len(z.maxY - z.minY)),
                "fill", color, "fill-opacity", "0.08", "stroke", color, "stroke-width", "1.5", "rx", "2");
        d.w.close("g");
    }

    /** The FLOWERs and the GARDEN POLLEN again, over the robots, so a robot beside them never hides them. */
    void piecesOnTop() {
        d.w.open("g", "class", "pieces-on-top");
        for (int i = 0; i < d.f.flowerPlates().size(); i++) {
            flowerRing(i, "none");
        }
        for (Alliance g : Alliance.values()) {
            for (Point2 p : d.f.gardenPollen(g)) {
                pollen(null, insideBorder(p), "0.8");
            }
        }
        d.w.close("g");
    }

    /** A GARDEN POLLEN that touches a wall, moved in so the border line does not cut it. */
    private Point2 insideBorder(Point2 p) {
        double r = FieldGeometry.POLLEN_DIAMETER_IN / 2.0;
        double in = 0.4;     // in, about the half width of the drawn border
        double size = d.f.model().size();
        double x = Math.max(r + in, Math.min(size - r - in, p.x));
        double y = Math.max(r + in, Math.min(size - r - in, p.y));
        return new Point2(x, y);
    }

    /** The gray dashed box where a PARTNER TEAMS route assumes the partner is (named in {@link RouteStepList#partnerNote}). */
    void partnerSpot() {
        Rect r = partnerRect();
        if (r == null) {
            return;
        }
        double[] b = d.pxBox(r);
        d.w.empty("rect", "class", "partner-spot", "x", n(b[0]), "y", n(b[1]), "width", n(b[2] - b[0]), "height", n(b[3] - b[1]), "fill", P_MUTED,
                "fill-opacity", "0.08", "stroke", P_MUTED, "stroke-width", "2", "stroke-dasharray", "1 4", "stroke-linecap", "round", "rx", "2");
    }

    /** The partner's assumed place in this alliance's frame, or null for the other routes. */
    Rect partnerRect() {
        Rect red;
        if (d.route.id().equals(PartnerTeamRoutes.M2)) {
            red = PartnerTeamRoutes.TEAM_M_SPOT;
        } else if (d.route.id().equals(PartnerTeamRoutes.WATER_BEARS)) {
            red = PartnerTeamRoutes.COASTSIDE_PARKED;
        } else if (d.route.id().equals(PartnerTeamRoutes.M_AND_MS) || d.route.id().equals(PartnerTeamRoutes.M_AND_MS_FIRST)) {
            red = PartnerTeamRoutes.T18233_PARKED;
        } else {
            return null;
        }
        return PartnerTeamRoutes.inFrame(d.a, red);
    }
}

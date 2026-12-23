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
import org.firstinspires.ftc.teamcode.logic.routes.StartPoseSearch;

/** The programmer picture's field: tiles, the opponent half, the field pieces and the legal start stretches. */
final class DebugField {
    private static final String BORDER_COLOR = "#333333";
    private static final String FRAME_FILL = "#9a9a9a";
    private static final String FRAME_STROKE = "#555555";
    private static final String FLOWER_FILL = "#f3b562";

    private final DebugDrawing d;

    DebugField(DebugDrawing d) {
        this.d = d;
    }
    /** Alliance areas, tiles, the opponent half (G402), tile letters and the border. */
    void floor() {
        d.w.open("g", "id", "field");
        double shown = AutoPlanning.Diagram.RENDER_ALLIANCE_AREA_SHOWN_IN;
        double yMin = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MIN_IN;
        double yMax = FieldGeometry.RENDER_ALLIANCE_AREA_Y_MAX_IN;
        double size = d.f.model().size();
        d.w.empty("rect", "class", "alliance-area", "data-alliance", "RED", "x", n(d.sx(-shown)), "y", n(d.sy(yMax)), "width",
                n(d.len(shown)), "height", n(d.len(yMax - yMin)), "fill", "url(#area-red)");
        d.w.empty("rect", "class", "alliance-area", "data-alliance", "BLUE", "x", n(d.sx(size)), "y", n(d.sy(yMax)), "width",
                n(d.len(shown)), "height", n(d.len(yMax - yMin)), "fill", "url(#area-blue)");
        areaLabel("RED ALLIANCE AREA", d.sx(-shown / 2.0), d.sy((yMin + yMax) / 2.0), AutoPlanning.Diagram.RENDER_INK_RED);
        areaLabel("BLUE ALLIANCE AREA", d.sx(size + shown / 2.0), d.sy((yMin + yMax) / 2.0), AutoPlanning.Diagram.RENDER_INK_BLUE);

        // tile pitch is 23.5 in and the outer tiles run to the walls (see TileGrid): draw each tile between its own seams
        for (int col = 0; col < TileGrid.count(); col++) {
            for (int row = 0; row < TileGrid.count(); row++) {
                boolean light = (col + row) % 2 == 0;
                Rect tile = TileGrid.tile(col, row);
                d.w.empty("rect", "class", "tile", "data-tile", TileGrid.name(col, row), "x", n(d.sx(tile.minX)),
                        "y", n(d.sy(tile.maxY)), "width", n(d.len(tile.maxX - tile.minX)), "height", n(d.len(tile.maxY - tile.minY)), "fill",
                        light ? AutoPlanning.Diagram.RENDER_TILE_LIGHT : AutoPlanning.Diagram.RENDER_TILE_DARK);
            }
        }
        // the opponent half of the field: the whole robot stays off it in AUTO (G402, SIDE_LINE_MARGIN_IN)
        Rect own = d.f.ownHalf();
        double ox = own.minX < 1.0 ? d.f.model().center() : 0.0;
        d.w.empty("rect", "id", "opponent-side", "x", n(d.sx(ox)), "y", n(d.sy(size)), "width", n(d.len(size / 2.0)), "height",
                n(d.len(size)), "fill", "url(#opponent-hatch)");
        d.w.empty("line", "id", "side-line", "x1", n(d.sx(d.f.model().center())), "y1", n(d.sy(0)), "x2", n(d.sx(d.f.model().center())),
                "y2", n(d.sy(size)), "stroke", MUTED_TEXT, "stroke-width", "1", "stroke-dasharray", "6 4");
        // label beside the center line on the opponent side, in the empty strip between the HIVE keep-out and the rear wall
        double labelX = d.sx(d.f.model().center()) + (d.alliance == Alliance.RED ? 12.0 : -3.0);
        double labelY = d.sy((d.f.hiveKeepOut().maxY + size) / 2.0);
        String opponent = "opponent side in AUTO (G402)";
        d.w.element("text", opponent, "id", "opponent-label", "x", n(labelX), "y", n(labelY), "font-size", "9",
                "fill", MUTED_TEXT, "text-anchor", "middle", "transform", "rotate(-90 " + n(labelX) + " " + n(labelY) + ")");
        double half = DebugLabels.textWidth(opponent, 9.0) / 2.0;
        d.labels.boxes.add(new double[] {labelX - 10.0, labelY - half, labelX + 3.0, labelY + half});   // route labels keep clear of it
        for (int col = 0; col < TileGrid.count(); col++) {
            d.w.element("text", String.valueOf((char) ('A' + col)), "class", "tile-label", "x", n(d.sx(TileGrid.centerX(col))), "y",
                    n(d.yBottom + 16), "font-size", "13", "font-weight", "bold", "text-anchor", "middle", "fill", MUTED_TEXT);
        }
        for (int row = 0; row < TileGrid.count(); row++) {
            d.w.element("text", String.valueOf(row + 1), "class", "tile-label", "x", n(d.x0 - 7), "y", n(d.sy(TileGrid.centerY(row)) + 4.5),
                    "font-size", "13", "font-weight", "bold", "text-anchor", "end", "fill", MUTED_TEXT);
        }
        d.w.empty("rect", "id", "field-border", "x", n(d.x0), "y", n(d.yTop), "width", n(d.fieldPx), "height", n(d.fieldPx), "fill",
                "none", "stroke", BORDER_COLOR, "stroke-width", "3");
        d.w.close("g");
    }

    void areaLabel(String text, double cx, double cy, String color) {
        d.w.element("text", text, "x", n(cx), "y", n(cy), "font-size", "9", "fill", color, "text-anchor", "middle",
                "transform", "rotate(-90 " + n(cx) + " " + n(cy) + ")");
    }

    /** The HIVE (frame, keep-out, solid part), FLOWERs, GARDENs, LOADING ZONEs and wall labels. */
    void structures() {
        d.w.open("g", "id", "structures");
        Rect frame = d.f.hiveFrame();
        d.w.empty("rect", "id", "hive-frame", "x", n(d.sx(frame.minX)), "y", n(d.sy(frame.maxY)), "width", n(d.len(frame.maxX - frame.minX)),
                "height", n(d.len(frame.maxY - frame.minY)), "fill", FRAME_FILL, "fill-opacity", "0.30", "stroke", FRAME_STROKE,
                "stroke-width", "2");
        Rect keep = d.f.hiveKeepOut();
        d.w.empty("rect", "id", "hive-keepout", "x", n(d.sx(keep.minX)), "y", n(d.sy(keep.maxY)), "width", n(d.len(keep.maxX - keep.minX)),
                "height", n(d.len(keep.maxY - keep.minY)), "fill", "none", "stroke", FRAME_STROKE, "stroke-width", "1",
                "stroke-dasharray", "2 3");
        // The solid part under the HIVE: two foot bars and four leg stubs; the open lane is where allowUnderHive may drive.
        d.w.open("g", "id", "hive-solid");
        for (ConvexPolygon piece : d.f.model().hiveSolid().pieces()) {
            StringBuilder pts = new StringBuilder();
            for (int i = 0; i < piece.size(); i++) {
                pts.append(i == 0 ? "" : " ").append(d.pt(piece.corner(i).x, piece.corner(i).y));
            }
            d.w.empty("polygon", "class", "hive-foot", "points", pts.toString(), "fill", FRAME_STROKE, "fill-opacity", "0.55", "stroke",
                    FRAME_STROKE, "stroke-width", "1");
        }
        d.w.close("g");
        d.w.element("text", "HIVE frame", "x", n(d.sx(d.f.model().center())), "y", n(d.sy(d.f.model().center()) + 4), "font-size", "10",
                "fill", MUTED_TEXT, "text-anchor", "middle");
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
        d.w.element("text", "AUDIENCE", "id", "audience-label", "x", n(AutoPlanning.Diagram.RENDER_CANVAS_PX / 2.0), "y", n(d.yBottom + 38), "font-size", "15",
                "font-weight", "bold", "letter-spacing", "4", "text-anchor", "middle", "fill",
                AutoPlanning.Diagram.RENDER_TEXT_COLOR);
        double ax = AutoPlanning.Diagram.RENDER_CANVAS_PX / 2.0;
        for (int side = -1; side <= 1; side += 2) {
            double cx = ax + side * 82;
            d.w.empty("polygon", "class", "compass-arrow", "points", n(cx - 6) + "," + n(d.yBottom + 28) + " " + n(cx + 6) + "," + n(d.yBottom + 28)
                    + " " + n(cx) + "," + n(d.yBottom + 40), "fill", AutoPlanning.Diagram.RENDER_TEXT_COLOR);
        }
        d.w.element("text", "REAR WALL", "x", n(AutoPlanning.Diagram.RENDER_CANVAS_PX - 24), "y", n(d.yTop - 6), "font-size", "9", "fill", MUTED_TEXT, "text-anchor", "end");
        d.w.close("g");
    }

    /** One HIVE: its DOWN cell (dashed) and UP cell (filled) at match start, with tag ID ranges. */
    private void hive(Alliance h) {
        Side up = d.f.model().initialUpSide(h);
        String color = RouteSvgRenderer.inkFor(h);
        d.w.open("g", "class", "hive", "data-alliance", h.name());
        for (int pass = 0; pass < 2; pass++) {
            boolean isUp = pass == 1;
            Side side = isUp ? up : up.opposite();
            Rect plan = d.f.cellPlan(h, side, isUp);
            CellSpec cell = d.f.model().cell(h, side);
            String tags = cell.baseTagId + "-" + (cell.baseTagId + cell.tagCount() - 1);
            d.w.open("g", "class", isUp ? "cell cell-up" : "cell cell-down", "data-alliance", h.name(), "data-side", side.name());
            String x = n(d.sx(plan.minX));
            String y = n(d.sy(plan.maxY));
            String width = n(d.len(plan.maxX - plan.minX));
            String height = n(d.len(plan.maxY - plan.minY));
            if (isUp) {
                d.w.empty("rect", "x", x, "y", y, "width", width, "height", height, "fill", color, "fill-opacity", "0.28", "stroke", color,
                        "stroke-width", "2");
                double lipY = side == Side.AUDIENCE ? plan.minY : plan.maxY;
                d.w.empty("line", "class", "cell-opening", "x1", n(d.sx(plan.minX)), "y1", n(d.sy(lipY)), "x2", n(d.sx(plan.maxX)), "y2",
                        n(d.sy(lipY)), "stroke", color, "stroke-width", "5");
                d.w.empty("circle", "class", "aim-point", "cx", n(d.sx(cell.originX)), "cy", n(d.sy(cell.originY)), "r", "3.5", "fill",
                        "#ffffff", "stroke", color, "stroke-width", "1.5");
            } else {
                d.w.empty("rect", "x", x, "y", y, "width", width, "height", height, "fill", "#ffffff", "fill-opacity", "0.35", "stroke", color,
                        "stroke-width", "1.5", "stroke-dasharray", "5 3");
            }
            double labelY = isUp ? (side == Side.AUDIENCE ? plan.minY + 7.0 : plan.maxY - 7.0) : (plan.minY + plan.maxY) / 2.0;
            d.w.element("text", (isUp ? "UP " : "DOWN ") + tags, "x", n(d.sx((plan.minX + plan.maxX) / 2.0)), "y", n(d.sy(labelY) + 3.5),
                    "font-size", "9.5", "font-weight", "bold", "fill", color, "text-anchor", "middle");
            if (!isUp && d.comesUpForTheRoute(h, side)) {
                // DOWN at match start but comes up with the tip (else the route looks like a G417 violation)
                d.w.element("text", "UP after the tip", "class", "cell-cue", "x", n(d.sx((plan.minX + plan.maxX) / 2.0)), "y", n(d.sy(labelY) + 17.0),
                        "font-size", n(AutoPlanning.Diagram.RENDER_FONT_PX), "font-weight", "bold", "fill", color, "text-anchor", "middle");
            }
            d.w.close("g");
        }
        d.w.close("g");
    }

    private void flower(int i) {
        Rect plate = d.f.flowerPlates().get(i);
        Point2 c = d.f.flowerCenter(i);
        d.w.open("g", "class", "flower", "data-flower", Integer.toString(i + 1));
        d.w.empty("rect", "x", n(d.sx(plate.minX)), "y", n(d.sy(plate.maxY)), "width", n(d.len(plate.maxX - plate.minX)), "height",
                n(d.len(plate.maxY - plate.minY)), "fill", FLOWER_FILL, "stroke", FLOWER_STROKE, "stroke-width", "1.5");
        d.w.empty("circle", "cx", n(d.sx(c.x)), "cy", n(d.sy(c.y)), "r", n(d.len(1.4)), "fill", POLLEN_FILL, "stroke", POLLEN_STROKE,
                "stroke-width", "1");
        double size = d.f.model().size();
        double lx = c.x;
        double ly = c.y;
        String anchor = "middle";
        double dy = 0;
        if (c.x < 10) {
            lx = plate.maxX + 1.5;
            anchor = "start";
            dy = 3;
        } else if (c.x > size - 10) {
            lx = plate.minX - 1.5;
            anchor = "end";
            dy = 3;
        } else if (c.y < 10) {
            ly = plate.maxY + 3.0;
            dy = 8;
        } else {
            ly = plate.minY - 3.0;
            dy = -2;
        }
        d.w.element("text", "FLOWER " + (i + 1), "x", n(d.sx(lx)), "y", n(d.sy(ly) + dy), "font-size", "9", "fill", FLOWER_STROKE,
                "font-weight", "bold", "text-anchor", anchor);
        d.w.close("g");
    }

    private void garden(Alliance g) {
        Rect z = d.f.garden(g);
        String color = RouteSvgRenderer.inkFor(g);
        d.w.open("g", "class", "garden", "data-alliance", g.name());
        d.w.empty("rect", "x", n(d.sx(z.minX)), "y", n(d.sy(z.maxY)), "width", n(d.len(z.maxX - z.minX)), "height", n(d.len(z.maxY - z.minY)),
                "fill", color, "fill-opacity", "0.10", "stroke", color, "stroke-width", "1", "stroke-dasharray", "3 2");
        for (Point2 p : d.f.gardenPollen(g)) {
            d.w.empty("circle", "class", "pollen", "cx", n(d.sx(p.x)), "cy", n(d.sy(p.y)), "r", n(d.len(FieldGeometry.POLLEN_DIAMETER_IN / 2.0)),
                    "fill", POLLEN_FILL, "stroke", POLLEN_STROKE, "stroke-width", "1");
        }
        d.w.element("text", "GARDEN", "x", n(d.sx((z.minX + z.maxX) / 2.0)), "y", g == Alliance.RED ? n(d.sy(z.maxY) - 5) : n(d.sy(z.minY) + 13),
                "font-size", "9", "fill", color, "text-anchor", "middle", "font-weight", "bold");
        d.w.close("g");
    }

    private void loadingZone(Alliance g) {
        Rect z = d.f.loadingZone(g);
        String color = RouteSvgRenderer.inkFor(g);
        d.w.open("g", "class", "loading-zone", "data-alliance", g.name());
        d.w.empty("rect", "x", n(d.sx(z.minX)), "y", n(d.sy(z.maxY)), "width", n(d.len(z.maxX - z.minX)), "height", n(d.len(z.maxY - z.minY)),
                "fill", color, "fill-opacity", "0.16", "stroke", color, "stroke-width", "2");
        double cx = d.sx((z.minX + z.maxX) / 2.0);
        double cy = d.sy((z.minY + z.maxY) / 2.0);
        d.w.element("text", "LOADING ZONE", "x", n(cx), "y", n(cy + 3.5), "font-size", "9.5", "font-weight", "bold", "fill", color,
                "text-anchor", "middle", "transform", "rotate(-90 " + n(cx) + " " + n(cy) + ")");
        d.w.close("g");
    }

    /** Legal start stretches (G304): one {@code rect.start-band} per own wall (inches in {@code data-from}, {@code data-to}). */
    void startBands() {
        double heading = d.route.startPose().headingDegrees();
        double thickness = AutoPlanning.Diagram.RENDER_START_BAND_THICKNESS_IN;
        double size = d.f.model().size();
        d.w.open("g", "id", "start-bands", "data-heading", n(heading));
        d.w.element("title", "Where a robot facing " + n(heading) + " degrees may be set up (rule G304): the tinted stretches of the own walls."
                + " The gaps are the FLOWERS, the LOADING ZONE, the corners and the center line.");
        for (StartPoseSearch.Interval in : StartPoseSearch.legalIntervals(d.alliance, heading)) {
            Rect box;
            switch (in.wall) {
                case RED:
                    box = new Rect(0.0, thickness, in.fromIn, in.toIn);
                    break;
                case BLUE:
                    box = new Rect(size - thickness, size, in.fromIn, in.toIn);
                    break;
                case AUDIENCE:
                    box = new Rect(in.fromIn, in.toIn, 0.0, thickness);
                    break;
                default:
                    box = new Rect(in.fromIn, in.toIn, size - thickness, size);
                    break;
            }
            d.w.empty("rect", "class", "start-band", "data-wall", in.wall.name(), "data-from", n(in.fromIn), "data-to", n(in.toIn),
                    "x", n(d.sx(box.minX)), "y", n(d.sy(box.maxY)), "width", n(d.len(box.maxX - box.minX)), "height", n(d.len(box.maxY - box.minY)),
                    "fill", d.ink, "fill-opacity", n(AutoPlanning.Diagram.RENDER_START_BAND_OPACITY));
        }
        d.w.element("text", "tinted: where this start may stand (G304)", "class", "start-band-label", "x", n(d.x0), "y", n(d.yTop - 6),
                "font-size", "9", "fill", MUTED_TEXT);
        d.w.close("g");
    }
}

package org.firstinspires.ftc.teamcode.logic.render;

import static org.firstinspires.ftc.teamcode.logic.render.SvgDom.parse;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.List;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.PartnerTipRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.junit.Test;
import org.w3c.dom.Element;
import org.w3c.dom.NodeList;

/** A student can read the diagrams: the tipped cell is cued and the pictures are large. */
public class DiagramReadabilityTest {
    /** Every {@code text.cell-cue} with the cell (alliance, side) it sits in. */
    private static List<String> cues(String svg) throws Exception {
        List<String> out = new ArrayList<String>();
        NodeList groups = parse(svg).getElementsByTagName("g");
        for (int i = 0; i < groups.getLength(); i++) {
            Element g = (Element) groups.item(i);
            if (!"cell cell-down".equals(g.getAttribute("class"))) {
                continue;
            }
            NodeList texts = g.getElementsByTagName("text");
            for (int k = 0; k < texts.getLength(); k++) {
                Element t = (Element) texts.item(k);
                if ("cell-cue".equals(t.getAttribute("class"))) {
                    out.add(g.getAttribute("data-alliance") + " " + g.getAttribute("data-side") + ": " + t.getTextContent());
                }
            }
        }
        return out;
    }

    /** Only the cell that comes up with the partner's tip says "UP after the tip". */
    @Test
    public void theCellThatComesUpWithThePartnersTipSaysSo() throws Exception {
        AutoRoute partner = RemovedRoutes.byId(PartnerTipRoutes.B6_RED_FLOWER_TIP_PARK);
        assertEquals("[RED REAR: UP after the tip]", cues(RouteSvgRenderer.renderDebug(partner, Alliance.RED)).toString());
        assertEquals("[BLUE AUDIENCE: UP after the tip]", cues(RouteSvgRenderer.renderDebug(partner, Alliance.BLUE)).toString());
    }

    /** Situation: a route that shoots only at the cell that is UP from the start. Expected: no cue (nothing to explain). */
    @Test
    public void aRouteThatShootsAtTheCellThatIsUpFromTheStartHasNoCue() throws Exception {
        for (Alliance a : Alliance.values()) {
            assertTrue(cues(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("wall_shoot_park"), a)).isEmpty());
            assertTrue(cues(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("self_garden3_no_park"), a)).isEmpty());
        }
    }

    /** A route's two diagrams sit one under the other; the full-size link stays. */
    @Test
    public void thePageShowsOneDiagramPerRow() {
        String html = RouteGallery.debugIndexHtml(RouteCatalog.all());
        assertTrue(html.contains(".pair { display: grid; grid-template-columns: minmax(0, 1fr);"));
        assertFalse(html.contains("repeat(2, minmax(0, 1fr))"));
        assertTrue(html.contains("<a href=\"" + RouteGallery.svgFileName(RouteCatalog.menuNumber("red_leave_park"), RouteCatalog.byId("red_leave_park"), Alliance.RED) + "\"><img class=\"diagram\""));
    }
}

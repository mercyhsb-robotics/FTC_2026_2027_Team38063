package org.firstinspires.ftc.teamcode.logic.render;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.io.ByteArrayInputStream;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import javax.xml.parsers.DocumentBuilderFactory;

import org.junit.Test;
import org.w3c.dom.Document;
import org.w3c.dom.Element;
import org.w3c.dom.Node;
import org.w3c.dom.NodeList;

import org.firstinspires.ftc.teamcode.config.AutoPlanning;
import org.firstinspires.ftc.teamcode.config.BioBuzzConstants;
import org.firstinspires.ftc.teamcode.config.FieldGeometry;
import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.field.FieldModel;
import org.firstinspires.ftc.teamcode.logic.geometry.Footprint;
import org.firstinspires.ftc.teamcode.logic.geometry.IntakeWheel;
import org.firstinspires.ftc.teamcode.logic.geometry.Point2;
import org.firstinspires.ftc.teamcode.logic.geometry.Pose2;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.FlowerPress;
import org.firstinspires.ftc.teamcode.logic.routes.Issue;
import org.firstinspires.ftc.teamcode.logic.routes.RouteAnalysis;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.routes.RemovedRoutes;
import org.firstinspires.ftc.teamcode.logic.routes.RouteValidator;
import org.firstinspires.ftc.teamcode.logic.routes.Step;
import org.firstinspires.ftc.teamcode.logic.routes.StepKind;
import org.firstinspires.ftc.teamcode.logic.routes.TimingModel;
import org.firstinspires.ftc.teamcode.logic.routes.WiggleTestRobot;

/**
 * Tests the robot drawn in route diagrams: two tones (body and flat intake wheels) at the start and at every INTAKE, SHOOT and PARK pose,
 * the FLOWER wiggle (second outline, curved arrow, label), and an amber outline for a robot that breaks a rule (an ERROR at its step).
 */
public class RouteSvgFootprintTest {
    private static final double S = AutoPlanning.Diagram.RENDER_FIELD_SCALE_PX_PER_IN;
    private static final double CANVAS = AutoPlanning.Diagram.RENDER_CANVAS_PX;
    private static final double FIELD_PX = FieldGeometry.SIZE_IN * S;
    private static final double X0 = (CANVAS - FIELD_PX) / 2.0;
    private static final double Y_BOTTOM = AutoPlanning.Diagram.RENDER_FIELD_TOP_PX + FIELD_PX;
    private static final String AMBER = "#f9a825";

    // ---- DOM helpers (same style as RouteSvgRendererTest) --------------------------------------------

    private static Document parse(String svg) throws Exception {
        DocumentBuilderFactory f = DocumentBuilderFactory.newInstance();
        f.setNamespaceAware(true);
        return f.newDocumentBuilder().parse(new ByteArrayInputStream(svg.getBytes(StandardCharsets.UTF_8)));
    }

    private static List<Element> all(Node root, String tag) {
        List<Element> out = new ArrayList<Element>();
        NodeList nl = root instanceof Document ? ((Document) root).getElementsByTagName(tag) : ((Element) root).getElementsByTagName(tag);
        for (int i = 0; i < nl.getLength(); i++) {
            out.add((Element) nl.item(i));
        }
        return out;
    }

    private static boolean hasClass(Element e, String cls) {
        for (String c : e.getAttribute("class").split("\\s+")) {
            if (c.equals(cls)) {
                return true;
            }
        }
        return false;
    }

    private static List<Element> withClass(Node root, String tag, String cls) {
        List<Element> out = new ArrayList<Element>();
        for (Element e : all(root, tag)) {
            if (hasClass(e, cls)) {
                out.add(e);
            }
        }
        return out;
    }

    private static Element byId(Document d, String id) {
        for (Element e : all(d, "*")) {
            if (id.equals(e.getAttribute("id"))) {
                return e;
            }
        }
        return null;
    }

    private static double[] polygonBounds(Element polygon) {
        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;
        for (String p : polygon.getAttribute("points").trim().split("\\s+")) {
            String[] xy = p.split(",");
            minX = Math.min(minX, Double.parseDouble(xy[0]));
            maxX = Math.max(maxX, Double.parseDouble(xy[0]));
            minY = Math.min(minY, Double.parseDouble(xy[1]));
            maxY = Math.max(maxY, Double.parseDouble(xy[1]));
        }
        return new double[] {minX, maxX, minY, maxY};
    }

    private static double num(Element e, String attr) {
        return Double.parseDouble(e.getAttribute(attr));
    }

    private static double px(double fieldX) {
        return X0 + fieldX * S;
    }

    private static double py(double fieldY) {
        return Y_BOTTOM - fieldY * S;
    }

    /** A robot whose flat wheels reach far enough for the wiggle (the shipped robot cannot reach the ball: pick-up draws an ERROR). */
    private static final TimingModel LONG_WHEELS = WiggleTestRobot.timing();

    /** A route with a FLOWER wiggle (the INTAKE is step 3, index 2) that a robot with {@link #LONG_WHEELS} may run. */
    private static AutoRoute flowerRoute(IntakeWheel wheel) {
        return AutoRoute.builder("flower").title("FLOWER wiggle").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(4)
                .intakeFlower(2.634, 47.281, wheel, 3).build();
    }

    private static String render(AutoRoute r, Alliance a) {
        return RouteSvgRenderer.renderDebug(r, a, LONG_WHEELS);
    }

    private static FlowerPress pickUp(AutoRoute authoredForRed, Alliance alliance) {
        return RouteAnalysis.of(authoredForRed.forAlliance(alliance), new FieldModel(), LONG_WHEELS).step(2).press;
    }

    // ---- the two tones -----------------------------------------------------------------------------

    @Test
    public void everyFootprintHasABodyAndTwoWheelDiscs() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                Document d = parse(RouteSvgRenderer.renderDebug(r, a));
                Element route = byId(d, "route");
                int footprints = 0;
                for (int i = 0; i < r.size(); i++) {
                    StepKind k = r.step(i).kind();
                    footprints += k == StepKind.START || k == StepKind.SHOOT || k == StepKind.INTAKE || k == StepKind.PARK ? 1 : 0;
                }
                if (r.step(r.size() - 1).kind() == StepKind.DRIVE) {
                    footprints++;       // the end outline
                }
                assertEquals(r.id(), footprints, withClass(route, "polygon", "chassis").size());
                assertEquals(r.id(), 2 * footprints, withClass(route, "circle", "wheel").size());
            }
        }
    }

    @Test
    public void theBodyAndTheWheelsAreToScaleAndInTwoDifferentTones() throws Exception {
        AutoRoute r = RemovedRoutes.byId("red_c1");                       // starts at (58, 9.2) facing -90: the front is toward the bottom
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.RED));
        Element start = byId(d, "start-footprint");
        Element chassis = withClass(start, "polygon", "chassis").get(0);
        double[] b = polygonBounds(chassis);
        double length = BioBuzzConstants.Robot.LENGTH_IN - BioBuzzConstants.Robot.INTAKE_REACH_IN;
        assertEquals("the body is as wide as the robot", BioBuzzConstants.Robot.WIDTH_IN * S, b[1] - b[0], 0.05);
        assertEquals("and shorter than it by the wheel reach", length * S, b[3] - b[2], 0.05);
        // facing -y the front is the picture's bottom: the body's lower edge is the wheel reach above the outline's
        double[] outline = polygonBounds(withClass(start, "polygon", "outline").get(0));
        assertEquals(BioBuzzConstants.Robot.INTAKE_REACH_IN * S, outline[3] - b[3], 0.05);
        assertEquals("the back edge is shared", outline[2], b[2], 0.05);

        List<Element> wheels = withClass(start, "circle", "wheel");
        assertEquals(2, wheels.size());
        Pose2 pose = r.startPose();
        for (Element wheel : wheels) {
            IntakeWheel which = IntakeWheel.valueOf(wheel.getAttribute("data-wheel"));
            Point2 c = Footprint.wheelCenter(pose, which);
            assertEquals(px(c.x), num(wheel, "cx"), 0.05);
            assertEquals(py(c.y), num(wheel, "cy"), 0.05);
            assertEquals("the wheel is drawn as a disc of its diameter", BioBuzzConstants.Robot.INTAKE_WHEEL_DIAMETER_IN / 2.0 * S, num(wheel, "r"), 0.05);
            assertFalse("no wheel presses at the start", hasClass(wheel, "pressing"));
        }
        // the two wheels are 12.2 in apart, side to side
        assertEquals(2.0 * BioBuzzConstants.Robot.INTAKE_WHEEL_OFFSET_IN * S, Math.abs(num(wheels.get(0), "cx") - num(wheels.get(1), "cx")), 0.05);
        assertEquals(AutoPlanning.Diagram.RENDER_INK_RED, chassis.getAttribute("fill"));
        assertFalse(AutoPlanning.Diagram.RENDER_INK_RED.equals(wheels.get(0).getAttribute("fill")));
        assertEquals(wheels.get(0).getAttribute("fill"), wheels.get(1).getAttribute("fill"));
    }

    @Test
    public void theBlueDrawingIsTheSameRobotTurnedHalfAWay() throws Exception {
        AutoRoute r = RemovedRoutes.byId("red_b1");
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.BLUE));
        Pose2 blue = Alliance.BLUE.fromRed(r.startPose(), FieldGeometry.SIZE_IN);
        for (Element wheel : withClass(byId(d, "start-footprint"), "circle", "wheel")) {
            Point2 c = Footprint.wheelCenter(blue, IntakeWheel.valueOf(wheel.getAttribute("data-wheel")));
            assertEquals(px(c.x), num(wheel, "cx"), 0.05);
            assertEquals(py(c.y), num(wheel, "cy"), 0.05);
        }
    }

    @Test
    public void theHeadingArrowStillEndsAtTheFrontOfTheRobot() throws Exception {
        Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId("red_b1"), Alliance.RED));     // faces -90: down the picture
        Element arrow = withClass(byId(d, "start-footprint"), "line", "heading-arrow").get(0);
        double[] outline = polygonBounds(withClass(byId(d, "start-footprint"), "polygon", "outline").get(0));
        double tip = num(arrow, "y2");
        assertTrue("the arrow ends inside the outline, short of the front edge", tip < outline[3] && tip > (outline[2] + outline[3]) / 2.0);
    }

    // ---- a robot that breaks a rule is drawn in the warning colour --------------------------------------------

    @Test
    public void aFootprintAtAStepWithAnErrorIsOutlinedInAmberAndOthersAreNot() throws Exception {
        // the second volley fires 4 POLLEN the robot does not hold (ERROR at step 3); the first is fine
        AutoRoute r = AutoRoute.builder("bad").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(4).shootUp(4).build();
        List<Issue> issues = RouteValidator.check(r);
        boolean errorAtStep3 = false;
        for (Issue i : issues) {
            errorAtStep3 |= i.isError() && i.stepIndex == 2;
        }
        assertTrue("the test route must have an ERROR at step 3: " + issues, errorAtStep3);
        Document d = parse(RouteSvgRenderer.renderDebug(r, Alliance.RED));
        List<Element> shoots = withClass(byId(d, "route"), "g", "shoot-pose");
        assertEquals(2, shoots.size());
        Element first = withClass(shoots.get(0), "polygon", "outline").get(0);
        Element second = withClass(shoots.get(1), "polygon", "outline").get(0);
        assertFalse(hasClass(first, "error"));
        assertEquals(AutoPlanning.Diagram.RENDER_INK_RED, first.getAttribute("stroke"));
        assertTrue(hasClass(second, "error"));
        assertEquals(AMBER, second.getAttribute("stroke"));
        assertEquals(AMBER, second.getAttribute("fill"));
    }

    @Test
    public void aWarningAloneDoesNotChangeTheOutline() throws Exception {
        // a FLOWER pick-up with a retreat of only 2 in is just a WARN at step 3 (for a robot whose wheels reach)
        AutoRoute r = AutoRoute.builder("warn").startTile("B1").start(35, BioBuzzConstants.Robot.FRONT_EXTENT_IN, -90).shootUp(4).waitSeconds(5)
                .intakeFlower(2.634, 47.281, IntakeWheel.LEFT, 3).retreat(2.0).build();
        boolean warnAtIntake = false;
        for (Issue i : WiggleTestRobot.check(r)) {
            if (i.stepIndex == 3) {
                assertFalse("only a WARN at the INTAKE: " + i, i.isError());
                warnAtIntake = true;
            }
        }
        assertTrue(warnAtIntake);
        Document d = parse(render(r, Alliance.RED));
        Element intake = withClass(byId(d, "route"), "g", "intake").get(0);
        assertFalse(hasClass(withClass(intake, "polygon", "outline").get(0), "error"));
    }

    @Test
    public void everyAmberOutlineInTheCatalogMatchesAnErrorAtThatStep() throws Exception {
        for (AutoRoute r : RouteCatalog.all()) {
            for (Alliance a : Alliance.values()) {
                AutoRoute own = r.forAlliance(a);
                List<Issue> issues = RouteValidator.check(own);
                int expected = 0;
                for (int i = 0; i < own.size(); i++) {
                    StepKind k = own.step(i).kind();
                    boolean hasRobot = k == StepKind.START || k == StepKind.SHOOT || k == StepKind.INTAKE || k == StepKind.PARK
                            || (k == StepKind.DRIVE && i == own.size() - 1);
                    boolean error = false;
                    for (Issue is : issues) {
                        error |= is.isError() && is.stepIndex == i;
                    }
                    expected += hasRobot && error ? 1 : 0;
                }
                Document d = parse(RouteSvgRenderer.renderDebug(r, a));
                assertEquals(r.id() + " " + a, expected, withClass(byId(d, "route"), "polygon", "error").size());
            }
        }
    }

    @Test
    public void theTwoDemonstrationRoutesAreDrawnWithoutAnyAmberRobot() throws Exception {
        for (String id : new String[] {"wall_shoot_park", "self_garden3_no_park"}) {
            for (Alliance a : Alliance.values()) {
                Document d = parse(RouteSvgRenderer.renderDebug(RemovedRoutes.byId(id), a));
                assertEquals(id + " " + a, 0, withClass(byId(d, "route"), "polygon", "error").size());
            }
        }
    }
}

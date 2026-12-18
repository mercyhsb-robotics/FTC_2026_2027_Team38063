package org.firstinspires.ftc.teamcode.dashboard;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import java.util.List;

import com.kinetic.Kinetic;
import com.kinetic.core.KineticCore;
import com.kinetic.core.Topic;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.logic.field.Alliance;
import org.firstinspires.ftc.teamcode.logic.routes.AutoRoute;
import org.firstinspires.ftc.teamcode.logic.routes.RouteCatalog;
import org.firstinspires.ftc.teamcode.logic.run.MenuMemory;
import org.firstinspires.ftc.teamcode.logic.run.RoutePicker;

/**
 * Tests {@link RouteMenuSync}'s order of precedence when an INIT opens (Kinetic brief item 1): a laptop pick made since the robot last
 * wrote the "Auto/Route" and "Auto/Alliance" dropdowns wins over MenuMemory; without one, MenuMemory's choice stays; the gamepad during
 * INIT always wins and is pushed back to the laptop. Kinetic is one shared object, so each test reads the dropdowns it wrote itself.
 */
public class RouteMenuSyncTest {
    private static final String ROUTE = "Auto/Route";
    private static final String ALLIANCE = "Auto/Alliance";

    private final List<AutoRoute> routes = RouteCatalog.all();

    @Before
    public void fresh() {
        RouteMenuSync.resetSent();
        MenuMemory.clear();
    }

    @After
    public void restore() {
        Kinetic.competitionMode(false);
        RouteMenuSync.resetSent();
        MenuMemory.clear();
    }

    private static String dropdown(String name) {
        Topic t = KineticCore.get().topics().get(name);
        assertNotNull(name + " was published", t);
        return String.valueOf(t.value());
    }

    private RoutePicker newPicker() {
        return new RoutePicker(routes, Alliance.RED);
    }

    /** One earlier INIT that ended on route {@code index} and {@code alliance}: the robot wrote the dropdowns, MenuMemory kept it. */
    private void earlierInit(int index, Alliance alliance) {
        RoutePicker p = newPicker();
        RouteMenuSync sync = new RouteMenuSync(routes);
        sync.adoptLaptopPick(p);
        p.select(index);
        p.setAlliance(alliance);
        sync.sync(p);
        MenuMemory.remember(p);
        assertEquals(routes.get(index).id(), dropdown(ROUTE));
        assertEquals(alliance.name(), dropdown(ALLIANCE));
    }

    /** A route index whose id is not {@code id}. */
    private int otherThan(String id) {
        for (int i = 0; i < routes.size(); i++) {
            if (!routes.get(i).id().equals(id)) {
                return i;
            }
        }
        throw new AssertionError("only one route");
    }

    /**
     * Situation: the last INIT ended on route 1, BLUE (kept in MenuMemory); then route 2 and RED were picked on the laptop.
     * Expected: the next INIT opens on the laptop's route 2, RED, and its first sync keeps them on the laptop.
     */
    @Test
    public void aLaptopPickSinceTheLastInitWinsOverMenuMemory() {
        earlierInit(1, Alliance.BLUE);
        Kinetic.put(ROUTE, routes.get(2).id());
        Kinetic.put(ALLIANCE, Alliance.RED.name());

        RoutePicker p = newPicker();
        assertTrue(MenuMemory.restoreInto(p));
        assertEquals(1, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
        String taken = new RouteMenuSync(routes).adoptLaptopPick(p);
        assertEquals(2, p.routeIndex());
        assertEquals(Alliance.RED, p.alliance());
        assertTrue(taken, taken.contains(routes.get(2).id()) && taken.contains("RED"));
        new RouteMenuSync(routes).sync(p);
        assertEquals(routes.get(2).id(), dropdown(ROUTE));
        assertEquals("RED", dropdown(ALLIANCE));
    }

    /** Situation: the last INIT ended on route 1, BLUE; nothing was picked on the laptop since. Expected: the next INIT keeps route 1, BLUE. */
    @Test
    public void withoutALaptopPickTheLastInitsMenuStays() {
        earlierInit(1, Alliance.BLUE);

        RoutePicker p = newPicker();
        assertTrue(MenuMemory.restoreInto(p));
        assertEquals("", new RouteMenuSync(routes).adoptLaptopPick(p));
        assertEquals(1, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
    }

    /**
     * Situation: only the alliance was changed on the laptop since the last INIT (route 1, RED).
     * Expected: the alliance comes from the laptop, the route from MenuMemory.
     */
    @Test
    public void eachDropdownIsJudgedOnItsOwn() {
        earlierInit(1, Alliance.RED);
        Kinetic.put(ALLIANCE, Alliance.BLUE.name());

        RoutePicker p = newPicker();
        assertTrue(MenuMemory.restoreInto(p));
        assertEquals("BLUE", new RouteMenuSync(routes).adoptLaptopPick(p));
        assertEquals(1, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
    }

    /**
     * Situation: app start (dropdowns created by DashboardSetup), a route and BLUE picked on the laptop in the queue, then the first
     * INIT (MenuMemory empty). Expected: the picker opens on the laptop's pick.
     */
    @Test
    public void aPickBeforeTheFirstInitAfterStartupIsTaken() {
        RouteMenuSync.registerChoosers(routes);
        int wanted = otherThan(dropdown(ROUTE));
        Kinetic.put(ROUTE, routes.get(wanted).id());
        Kinetic.put(ALLIANCE, "RED".equals(dropdown(ALLIANCE)) ? "BLUE" : "RED");
        String alliance = dropdown(ALLIANCE);

        RoutePicker p = newPicker();
        assertFalse(MenuMemory.restoreInto(p));
        new RouteMenuSync(routes).adoptLaptopPick(p);
        assertEquals(wanted, p.routeIndex());
        assertEquals(alliance, p.alliance().name());
    }

    /**
     * Situation: a laptop pick taken at INIT, then the driver presses next route and BLUE on the gamepad in the INIT loops.
     * Expected: the gamepad's choice stays and goes to the laptop dropdowns; a later laptop pick is still taken (last change wins).
     */
    @Test
    public void theGamepadDuringInitWinsAndIsPushedToTheLaptop() {
        earlierInit(1, Alliance.RED);
        Kinetic.put(ROUTE, routes.get(2).id());

        RoutePicker p = newPicker();
        MenuMemory.restoreInto(p);
        RouteMenuSync sync = new RouteMenuSync(routes);
        sync.adoptLaptopPick(p);
        assertEquals(2, p.routeIndex());
        // First INIT loop: the gamepad changes route and alliance before sync.
        p.buttons(false, false, false, true, false, true);
        int byGamepad = p.routeIndex();
        sync.sync(p);
        assertEquals(byGamepad, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
        assertEquals(routes.get(byGamepad).id(), dropdown(ROUTE));
        assertEquals("BLUE", dropdown(ALLIANCE));
        // A later INIT loop: the gamepad again.
        p.setAlliance(Alliance.RED);
        sync.sync(p);
        assertEquals(Alliance.RED, p.alliance());
        assertEquals("RED", dropdown(ALLIANCE));
        // Then the laptop: taken by the next sync.
        int byLaptop = otherThan(routes.get(byGamepad).id());
        Kinetic.put(ROUTE, routes.get(byLaptop).id());
        sync.sync(p);
        assertEquals(byLaptop, p.routeIndex());
    }

    /** Situation: a laptop pick, then competition mode on before INIT. Expected: nothing is taken, the picker keeps MenuMemory's choice. */
    @Test
    public void competitionModeTakesNothing() {
        earlierInit(1, Alliance.BLUE);
        Kinetic.put(ROUTE, routes.get(2).id());
        Kinetic.competitionMode(true);

        RoutePicker p = newPicker();
        MenuMemory.restoreInto(p);
        assertEquals("", new RouteMenuSync(routes).adoptLaptopPick(p));
        assertEquals(1, p.routeIndex());
        assertEquals(Alliance.BLUE, p.alliance());
    }

    /** Situation: the rule on its own. Expected: a laptop pick only when the robot wrote a different value before. */
    @Test
    public void pickedOnLaptopNeedsAValueTheRobotWrote() {
        assertTrue(RouteMenuSync.pickedOnLaptop("b", "a"));
        assertFalse(RouteMenuSync.pickedOnLaptop("a", "a"));
        assertFalse(RouteMenuSync.pickedOnLaptop("a", null));
        assertFalse(RouteMenuSync.pickedOnLaptop(null, "a"));
    }
}

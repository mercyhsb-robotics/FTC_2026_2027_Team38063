package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

/** Tests {@link RouteSet}: the 4 picker sets, taken from the menu groups. */
public class RouteSetTest {

    /** Situation: the catalog. Expected: the sets in menu order, each one block of routes: 1-12, 13-30, 31-34, 35-36. */
    @Test
    public void theSetsAreBlocksOfTheMenuInOrder() {
        List<AutoRoute> all = RouteCatalog.all();
        int[][] expected = {{1, 12}, {13, 30}, {31, 34}, {35, 36}};
        for (RouteSet s : RouteSet.values()) {
            List<Integer> numbers = new ArrayList<Integer>();
            for (int i = 0; i < all.size(); i++) {
                if (RouteSet.of(all.get(i)) == s) {
                    numbers.add(i + 1);
                }
            }
            int first = expected[s.ordinal()][0];
            int last = expected[s.ordinal()][1];
            assertEquals(s + ": " + numbers, last - first + 1, numbers.size());
            assertEquals(s + " is one block", first, (int) numbers.get(0));
            assertEquals(s + " is one block", last, (int) numbers.get(numbers.size() - 1));
        }
    }

    /** Situation: every route. Expected: its set matches its menu group (the first word of its menu name). */
    @Test
    public void everyRouteIsInTheSetOfItsMenuGroup() {
        for (AutoRoute r : RouteCatalog.all()) {
            RouteSet s = RouteSet.of(r);
            String name = RouteMenuNames.of(r);
            if (s == RouteSet.TEAM_ROUTES) {
                assertTrue(r.id(), Arrays.asList(PartnerTeamRoutes.M2, PartnerTeamRoutes.WATER_BEARS).contains(r.id()));
            } else {
                assertTrue(r.id() + ": " + name, name.startsWith(s.group + ":"));
            }
            assertEquals(s.group, RouteSet.groupOf(r));
        }
    }

    /** Situation: the set titles. Expected: the user's words, in this order. */
    @Test
    public void theTitlesAreThePlainWords() {
        assertEquals("SELF TIP", RouteSet.SELF_TIP.title);
        assertEquals("PARTNER TIP", RouteSet.PARTNER_TIP.title);
        assertEquals("NO TIP", RouteSet.NO_TIP.title);
        assertEquals("TEAM ROUTES", RouteSet.TEAM_ROUTES.title);
        assertEquals(4, RouteSet.values().length);
    }

    /** Situation: a new route with a TIP 2 title and no menu name yet. Expected: it lands in PARTNER TIP by itself. */
    @Test
    public void aNewRouteLandsInItsSetByItself() {
        AutoRoute r = AutoRoute.builder("new_partner_route").title("TIP 2: a new route").partnerTipsFirst()
                .start(35, 20, -90).waitForTip(20.0).shootUp(4).build();
        assertEquals(RouteSet.PARTNER_TIP, RouteSet.of(r));
    }
}

package org.firstinspires.ftc.teamcode.logic.routes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

import org.junit.Test;

/** Tests {@link RouteSet}: the 4 picker sets, taken from the menu groups. */
public class RouteSetTest {

    /**
     * Situation: the catalog. Expected: the sets in menu order with exactly these routes. Until 2026-12-16 each set was one block (1-2,
     * 3-5, 6, 7-9); on 2026-12-18 routes 10 to 12 were added at the end of the menu so routes 1 to 9 keep their numbers, so three sets
     * now end with a route from the end of the menu.
     */
    @Test
    public void theSetsAreBlocksOfTheMenuInOrder() {
        List<AutoRoute> all = RouteCatalog.all();
        int[][] expected = {{1, 2, 10}, {3, 4, 5, 11}, {6}, {7, 8, 9, 12}};
        for (RouteSet s : RouteSet.values()) {
            List<Integer> numbers = new ArrayList<Integer>();
            for (int i = 0; i < all.size(); i++) {
                if (RouteSet.of(all.get(i)) == s) {
                    numbers.add(i + 1);
                }
            }
            List<Integer> want = new ArrayList<Integer>();
            for (int n : expected[s.ordinal()]) {
                want.add(n);
            }
            assertEquals(s.toString(), want, numbers);
        }
    }

    /** Situation: every route. Expected: its set follows what it does (team route, shoots or not, who tips first), and groupOf gives the set title. */
    @Test
    public void everyRouteIsInTheSetOfWhatItDoes() {
        for (AutoRoute r : RouteCatalog.all()) {
            RouteSet s = RouteSet.of(r);
            if (s == RouteSet.TEAM_ROUTES) {
                assertTrue(r.id(), Arrays.asList(PartnerTeamRoutes.M2, PartnerTeamRoutes.WATER_BEARS, PartnerTeamRoutes.M_AND_MS,
                        PartnerTeamRoutes.M_AND_MS_FIRST).contains(r.id()));
            } else if (s == RouteSet.NO_TIP) {
                assertTrue(r.id() + " never shoots", !r.shoots());
            } else {
                assertEquals(r.id(), s == RouteSet.PARTNER_TIP ? FirstTip.PARTNER : FirstTip.SELF, r.firstTip());
            }
            assertEquals(s.title, RouteSet.groupOf(r));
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

    /** Situation: a new partner-tips-first route with no menu name yet. Expected: it lands in PARTNER TIP by itself. */
    @Test
    public void aNewRouteLandsInItsSetByItself() {
        AutoRoute r = AutoRoute.builder("new_partner_route").title("TIP 2: a new route").partnerTipsFirst()
                .start(35, 20, -90).waitForTip(20.0).shootUp(4).build();
        assertEquals(RouteSet.PARTNER_TIP, RouteSet.of(r));
    }
}

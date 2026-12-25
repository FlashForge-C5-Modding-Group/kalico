"""The AFC_ACE2K unit: load, unload, eject and the other moves, through AFC's
own commands."""

from __future__ import annotations

import logging
import unittest

import test_AFC_ACE2K as base  # first: it finds and prepares Kalico
from extras.ace2k_link import UnitOffline
from extras.AFC import State
from extras.AFC_ACE2K_settings import TIP_BACK_MM, TIP_FORM, TIP_PULL
from extras.AFC_lane import AFCLaneState
from fake_ace2k import DRIVE_MM, NO_ANSWER, End
from test_AFC_ACE2K import PARK_MM, patch, refusal

LEFT = [*TIP_FORM, TIP_PULL]  # what the head does in an unload
CATCH, TO_NOZZLE = (130.0, 25.0), (72.0, 6.0)  # and in a load
SEARCH_MM, FAST_MM, CATCH_MM = 1062.0, 600.0, 130.0  # the ACE's feeds in it


class MovesTest(base.Ace2kTest):
    def feeds(self, mm: float):
        """Whether the ACE runs a move of this length now."""
        return lambda: self.fake.run and self.fake.run.length == mm

    def ends(self, kind: str):
        return lambda: self.end(kind)

    def block(self, at_mm: float, times: int = 99) -> None:
        self.fake.block_at_mm, self.fake.blocks = at_mm, times

    def set_heat(self, temp: float) -> None:
        self.m.extruders[0].heater.set(temp)
        self.run_for(60.0)

    def assertHeat(self, temp: float) -> None:
        self.assertEqual(self.m.extruders[0].heater.target_temp, temp)

    def assertNothingMoved(self) -> None:
        self.assertEqual((self.fed(), self.m.turned), ([], []))

    def assertUnknownPlace(self) -> None:
        self.assertNotIn("lane1", self.unit.moves.gaps)

    def broken_extruder(self, command, moving=("feed", "rollback")) -> None:
        """Kalico refuses a move of the extruder while the ACE moves too. When
        the user is told, the ACE must have stopped."""
        m, modes = self.m, []
        wait, report = m._wait_moves, m.afc.error.AFC_error

        def wait_moves() -> None:
            if m.moves and self.mode() in moving:
                m.moves.clear()
                raise m.command_error("too far")
            wait()

        def error(*args, **kwargs) -> None:
            modes.append(self.mode())
            report(*args, **kwargs)

        m.objects["toolhead"].wait_moves = wait_moves
        m.afc.error.AFC_error = error
        command()
        self.assertSaid("lane1: too far.")
        self.assertEqual(modes, [None])


class LoadTest(MovesTest):
    def parked(self, *args, gap: float | None = None, **kwargs):
        """``gap``: the driver knows that the tip is so far from the switch.
        In no load the head pulls against the ACE."""
        m = super().parked(*args, **kwargs)
        if gap:
            self.unit.moves.gaps["lane1"] = gap
        fake = self.fake
        self.addCleanup(lambda: self.assertLess(fake.max_strain_mm, 1.0))
        return m

    def load_and_see(self, mm: float) -> float:
        """Load. Returns where the tip was when the feed of ``mm`` began."""
        tips = []
        self.load(
            when=self.feeds(mm), then=lambda: tips.append(self.fake.tip_mm)
        )
        return tips[0]

    def test_from_the_park(self):
        """After a restart it isn't known that the tip is there."""
        for gap in (None, 599.0):
            with self.subTest(gap=gap):
                m = self.parked(gap=gap)
                tip_mm = self.load_and_see(FAST_MM)
                self.assertAlmostEqual(tip_mm, self.fake.switch_mm, delta=15.0)
                self.assertLoaded()
                self.assertEqual(m.turned, [CATCH, TO_NOZZLE])
                free = {free for mode, free in m.ace.feed.free_tips[:3]}
                self.assertEqual(free, {True})
                self.assertHeat(210.0)
                self.assertCounts(pauses=0)

    def test_the_filament_runs_on_after_a_stop(self):
        """60 mm must do no harm, both ways."""
        self.parked()
        self.fake.ignore_stop_s = 1.0
        for _ in range(2):
            tip_mm = self.load_and_see(CATCH_MM)
            self.assertLess(tip_mm, self.fake.gears_mm - 30.0)
            self.assertLoaded()
            self.unload()
            self.assertParked(within=60.0)
        self.assertEqual(self.m.turned.count(CATCH), 2)

    def test_a_stop_that_does_nothing(self):
        """The feed's own length ends it long before the head's gears. If it
        ends at once, it looks stopped, and the next feed is blocked there."""
        for gap, text, most_mm in (
            (None, "did not say how its move ended", 1376.0),
            (599.0, "something in the tube blocks", 1617.0),
        ):
            with self.subTest(gap=gap):
                m = self.parked(gap=gap)
                self.fake.ignore_stop_s = 1000.0
                self.load()
                self.assertFailed(text, False)
                self.assertLessEqual(self.fake.tip_mm, most_mm)
                self.assertEqual(m.turned, [])

    def test_a_switch_that_fails_after_the_way_back(self):
        """The tip is just before it then, so the way on must be short."""
        self.parked(1500.0)
        switch_mm = self.fake.switch_mm
        self.load(
            when=lambda: self.fake.tip_mm < switch_mm,
            then=lambda: setattr(self.fake, "switch_mm", 9000.0),
        )
        self.assertFailed("did not get to the head's switch", False)
        self.assertLess(self.fake.tip_mm, self.fake.gears_mm - 350.0)

    def test_from_past_the_switch(self):
        """After a restart, or a load that broke off: it is wound back until
        the switch clears, also out of the head's gears."""
        for tip_mm in (930.0, 1500.0, 1620.0, 1689.0):
            with self.subTest(tip_mm):
                self.parked(tip_mm)
                self.load()
                self.assertLoaded()
                self.assertEqual(self.m.turned[0], (-132.0, 10.0))

    def test_to_the_gears_only(self):
        m = self.parked()
        load = m.afc.TOOL_LOAD
        self.background(
            lambda: load(self.lane(), load_to_gears=True, gcmd="callback")
        )
        self.run_for(100.0)
        self.assertEqual(m.turned, [])
        self.assertTrue(self.lane().tool_loaded)
        self.assertAlmostEqual(self.fake.tip_mm, 1520.0, delta=15.0)

    def test_blocked_once(self):
        """On the way to the switch, slow and fast, and in the head."""
        for at_mm, gap in ((500.0, None), (500.0, 599.0), (1200.0, None)):
            with self.subTest(at_mm=at_mm, gap=gap):
                self.parked(gap=gap)
                self.block(at_mm, times=1)
                self.load()
                self.assertLoaded()
                if at_mm == 1200.0:  # only the rest is sent again
                    self.assertAlmostEqual(self.fed()[-2][1], 313.0, delta=15.0)

    def test_blocked_too_early_for_the_gears(self):
        """60 mm before the end of the way: that is the tube."""
        self.parked()
        self.block(self.fake.switch_mm + 545.0, times=1)
        end_mm = self.fake.switch_mm + 600.0
        tip_mm = self.load_and_see(CATCH_MM)
        self.assertAlmostEqual(tip_mm, end_mm, delta=15.0)
        self.assertLoaded()

    def test_blocked_for_good(self):
        for at_mm in (500.0, 1200.0):
            with self.subTest(at_mm):
                self.parked()
                self.block(at_mm)
                self.load()
                self.assertFailed("something in the tube blocks", False)
                self.assertHeat(0.0)
                self.assertEqual(self.fake.blocks, 99 - 4)
                self.assertEqual(self.lane().status, AFCLaneState.LOADED)
                self.assertUnknownPlace()
                # Free again: the next load finds the tip
                self.fake.blocks = 0
                self.load()
                self.assertLoaded()

    def test_gears_that_are_nearer_or_further_away(self):
        for gears_mm in (580.0, 760.0):
            with self.subTest(gears_mm):
                self.parked()
                self.fake.gears_mm = self.fake.switch_mm + gears_mm
                self.fake.nozzle_mm = self.fake.gears_mm + 72.0
                self.load()
                self.assertTrue(self.lane().tool_loaded)
                self.assertGreater(self.fake.tip_mm, self.fake.gears_mm + 30.0)
                self.assertEqual(self.fed().count(("feed", 600.0, 80.0)), 1)

    def test_the_switch_never_sees_it(self):
        """With a known way it gives up sooner."""
        for unit, gap, most_mm in (
            ("", None, 912.0 + 150.0),
            ("tube_length: 860", None, 860.0 + 150.0),
            ("", 599.0, 599.0 + 150.0),
        ):
            with self.subTest(unit, gap=gap):
                self.parked(gap=gap, unit=unit)
                self.fake.switch_mm, self.fake.gears_mm = 5000.0, 6000.0
                self.load()
                self.assertFailed("did not get to the head's switch", False)
                fed_mm = self.fake.tip_mm - PARK_MM
                self.assertAlmostEqual(fed_mm, most_mm, delta=1.0)
                self.assertEqual(self.m.turned, [])

    def test_the_gears_miss_it_twice(self):
        self.parked()
        self.fake.misses = 2
        self.load()
        self.assertFailed("did not take the filament, two times", False)
        self.assertAlmostEqual(self.fake.tip_mm, 912.0, delta=31.0)
        self.assertFalse(self.m.head(0).tool_start_state)
        self.assertEqual(self.lane().status, AFCLaneState.LOADED)
        self.load()
        self.assertLoaded()

    def test_an_old_error_of_the_lane(self):
        self.parked()
        self.fake.mode, self.fake.error = "error", "stuck"
        self.load()
        self.assertLoaded()
        self.assertCounts(clears=1, pauses=0)

    def test_refused_before_anything_moves(self):
        def offline(m) -> None:
            m.ace.link_down()

        def foreign(m) -> None:
            self.fake.leftover = True
            self.lane().loaded_to_hub = False
            m.ace.show_switch(0)

        def not_mounted(m) -> None:
            m.afc.function.get_current_extruder_obj = lambda: None

        def empty(m) -> None:
            """AFC itself refuses that, but it can be a moment behind."""
            self.unit._check_slot = lambda lane: None
            self.fake.spool_out()

        for prepare, text in (
            (offline, "is not connected. Connect it, then load again"),
            (foreign, "isn't from this spool"),
            (not_mounted, "its head isn't picked up"),
            (empty, "its slot is empty"),
        ):
            with self.subTest(text):
                prepare(self.parked())
                self.load()
                self.assertFailed(text, False)
                self.assertNothingMoved()

    def test_a_piece_that_stays_at_the_switch(self):
        self.parked(1689.0)
        self.fake.leftover = True
        self.load()
        self.assertFailed("still sees some", False)
        self.assertEqual({mode for mode, *_ in self.fed()}, {"rollback"})
        self.assertGreater(self.fake.tip_mm, 700.0)
        self.assertCounts(pauses=0)

    def test_the_heat_of_a_load(self):
        """A print keeps its own, unless it is too cold for a load. AFC heats
        nothing then: the file does."""
        for material, load_temp, target, printing, after in (
            ("PLA", None, 0.0, True, 210.0),
            ("PLA", None, 150.0, True, 150.0),
            ("PLA", None, 206.0, True, 206.0),
            ("PLA", None, 230.0, True, 230.0),
            ("PLA", None, 150.0, False, 210.0),  # for the purge that follows
            # The spool says 190, too cold to push it in. A print gets its
            # own temperature back
            ("PLA", 190.0, 0.0, False, 210.0),
            ("PLA", 190.0, 195.0, True, 195.0),
            ("PLA", 240.0, 0.0, False, 240.0),
            ("PETG", 250.0, 230.0, True, 230.0),
            (None, None, 0.0, False, 235.0),  # AFC's default
        ):
            with self.subTest(material, load_temp=load_temp, target=target):
                m = self.parked(1689.0)
                lane = self.lane()
                lane.material, lane.extruder_temp = material, load_temp
                self.set_heat(target)
                m.print_state = "printing" if printing else "standby"
                wait = m.afc._wait_for_temp_within_tolerance
                with patch(m.afc, wait.__name__, wraps=wait) as wait:
                    self.load()
                self.assertLoaded()
                self.assertHeat(after)
                least = 250.0 if material == "PETG" else 210.0
                self.assertGreaterEqual(min(m.temps), least - 5.0)
                self.assertLess(max(m.temps), max(after, least) + 1.0)
                self.assertEqual(wait.called, target < least - 5.0)
                self.assertCounts(pauses=0)

    def test_a_hot_head_that_would_cool(self):
        """AFC has set the 190 C of the spool, and the head is still hot when
        the filament gets there. It must not cool to them on the way in."""
        m = self.parked()
        self.lane().extruder_temp = 190.0
        heater = m.extruders[0].heater

        def still_hot() -> None:
            self.assertHeat(190.0)
            heater.temp, heater.since = 230.0, m.reactor.now

        self.load(when=lambda: self.fake.tip_mm > 1500.0, then=still_hot)
        self.assertLoaded()
        self.assertGreaterEqual(min(m.temps), 205.0)
        self.assertHeat(210.0)

    def test_the_print_gets_its_heat_back(self):
        """The hotter one of spool and material wins, but only for the load.
        A paused print is one too."""
        for state, load_temp, target, hot in (
            ("printing", 240.0, 200.0, 240.0),
            ("paused", 190.0, 193.0, 210.0),
        ):
            with self.subTest(state):
                m = self.parked()
                self.lane().extruder_temp = load_temp
                self.set_heat(target)
                m.print_state = state
                self.load()
                self.assertLoaded()
                self.assertGreaterEqual(min(m.temps), hot - 5.0)
                self.assertHeat(target)

    def test_a_print_that_still_heats(self):
        """Its own temperature is waited for, not the spool's."""
        m = self.parked()
        m.print_state = "printing"
        m.extruders[0].heater.set(230.0)
        self.load()
        self.assertLoaded()
        self.assertHeat(230.0)

    def test_the_head_gets_cold_on_the_way(self):
        """It is heated again before the gears, and before the nozzle."""
        for name, when in (
            ("fast", lambda: self.fake.tip_mm > 1500.0),
            ("catch", lambda: self.fake.tip_mm > self.fake.gears_mm + 5.0),
        ):
            with self.subTest(name):
                m = self.parked()

                def cool(heater=m.extruders[0].heater) -> None:
                    heater.set(0.0)
                    heater.temp = 100.0

                self.load(when=when, then=cool)
                self.assertLoaded()
                self.assertGreaterEqual(min(m.temps), 205.0)

    def test_the_extruder_fails(self):
        """The follow that ran for it ends too: the lane isn't loaded."""
        for moving in (("feed",), ("assist_both",)):
            with self.subTest(moving):
                self.parked()
                self.broken_extruder(self.load, moving)
                self.assertFalse(self.lane().tool_loaded)

    def test_blocked_just_before_the_gears(self):
        """The wheel would count what the ACE pushes through the free tube."""
        for past in (605.0, 630.0, 660.0):
            with self.subTest(past=past):
                self.parked()
                self.block(self.fake.switch_mm + past, times=1)
                self.load()
                self.assertLoaded()

    def test_what_the_tube_hides(self):
        """Gripped with much slack, or stuck in a tube that gives a lot."""
        for misses in (0, 2):
            with self.subTest(misses=misses):
                self.parked()
                self.fake.misses = misses
                self.fake.slack_mm = self.fake.squeeze_mm = 30.0
                self.load()
                self.assertEqual(self.lane().tool_loaded, not misses)
                self.assertEqual(self.fake.squeezed, 0.0)  # backed out

    def test_the_ace_pushes_all_the_way(self):
        """The driver never takes the push away, and needs it."""
        m = self.parked()
        with patch(m.ace.feed, "set_lane_extruder") as change:
            self.load()
            self.fake.holds = 1
            self.unload()  # with a push back in
            self.assertParked()
        change.assert_not_called()
        m.ace.feed.set_lane_extruder(0, None)
        self.load()
        self.assertFailed("did not take the filament, two times", False)

    def test_a_failed_load_in_a_print(self):
        """The head cools, and RESUME heats it before it purges: also if the
        file had not heated it, and if the print was paused before."""
        for target, paused, after in (
            (0.0, False, 210.0),
            (100.0, False, 210.0),  # only kept warm
            (200.0, False, 200.0),  # the load itself needs more
            (230.0, False, 230.0),
            (230.0, True, 230.0),
        ):
            with self.subTest(target=target, paused=paused):
                m = self.parked()
                m.print_state = "printing"
                self.set_heat(target)
                if paused:
                    self.do("PAUSE", 60.0)
                self.block(500.0)
                self.load()
                self.assertCounts(pauses=1)
                self.assertHeat(0.0)
                self.do("RESUME")
                self.assertEqual(m.turned, [(20.0, 5.0)])
                self.assertHeat(after)

    def test_a_pause_that_fails(self):
        """What AFC knows of the lane is right and saved all the same."""
        m = self.start(setup=lambda ace: ace.fake_lanes[0].spool_in())
        m.print_state = "printing"
        m.pause_error = "no park"
        self.block(1200.0)
        self.load(error="no park")
        self.assertEqual(self.lane().status, AFCLaneState.LOADED)
        self.assertHeat(0.0)
        self.assertTrue(m.saved()["lane1"]["loaded_to_hub"])

    def test_power_lost_in_a_load(self):
        """The next start must know whose filament the switch sees."""
        m = self.parked()
        saved = []

        def look() -> None:
            saved.append(m.saved()["lane1"]["loaded_to_hub"])

        self.lane().loaded_to_hub = False
        with patch(self.unit, "_check_slot"):
            self.load(when=lambda: self.fake.tip_mm > 1000.0, then=look)
        self.assertEqual(saved, [True])

    def test_a_start_that_did_not_happen(self):
        for refused, text in (
            (refusal("busy"), "busy with another"),
            (refusal("no_link"), "reports no_link"),
            (NO_ANSWER, "no answer"),
        ):
            with self.subTest(text):
                m = self.parked()
                self.fake.next_start = refused
                self.load()
                self.assertFailed(text, False)
                self.assertEqual(m.turned, [])
                self.load()
                self.assertLoaded()

    def test_every_end_that_is_no_good(self):
        """In every part of the way: search, fast part, catch."""
        for kind, text in (
            ("stopped", "the ACE was stopped"),
            ("runout", "the spool ran out"),
            ("tangled", "the spool is tangled"),
            ("timeout", "did not get as far as it should"),
            ("stopped_sensors", "slot sensors have stopped"),
        ):
            for mm in (SEARCH_MM, FAST_MM, CATCH_MM):
                if (kind, mm) == ("stopped", CATCH_MM):
                    continue  # that is how the driver itself ends it
                with self.subTest(kind=kind, mm=mm):
                    self.parked()
                    self.load(when=self.feeds(mm), then=self.ends(kind))
                    self.assertFailed(text, False)
                    self.load()
                    self.assertLoaded()

    def test_the_end_of_a_move_comes_late_twice_or_never(self):
        """ace2k asks for a lost one. If the unit doesn't answer, the load
        ends."""
        for how in ({"late_s": 3.0}, {"twice": True}, {"found": True}):
            with self.subTest(how):
                self.parked()
                self.fake.next_end = End("done", SEARCH_MM, **how)
                self.load()
                self.assertLoaded()
        self.parked()
        self.fake.next_end = End("done", SEARCH_MM, lost=True)
        self.load()
        self.assertFailed("did not say how its move ended", False)

    def test_an_end_that_takes_too_long(self):
        """The driver stops the move, and says so."""
        self.parked()
        self.fake.next_end = End("done", after_mm=5000.0)
        self.fake.switch_mm = self.fake.gears_mm = 9000.0
        self.load()
        self.assertFailed("the ACE was stopped", False)

    def test_no_end_and_no_link(self):
        """The link drops just as the driver wants to stop the move."""
        m = self.parked()
        self.fake.next_end = End("done", after_mm=30.0, late_s=200.0)
        with patch(m.ace.feed, "stop", side_effect=UnitOffline()):
            self.load()
        self.assertFailed("did not say how its move ended", False)

    def test_reported_done_but_nothing_moved(self):
        """The limit counts what was asked for, so it can't go on for ever."""
        m = self.parked()
        with patch(m.ace.feed, "_travel", return_value=None):
            self.load()
        self.assertFailed("did not get to the head's switch", False)
        self.assertEqual(len(self.fed()), 1)

    def test_the_follow_does_not_start(self):
        m = self.parked()
        with patch(m.ace.feed, "in_follow", return_value=False):
            self.load()
        self.assertFailed("did not start to feed", False)

    def test_link_lost_in_every_part(self):
        for part, when in (
            ("search", self.feeds(SEARCH_MM)),
            ("fast", self.feeds(FAST_MM)),
            ("catch", self.feeds(CATCH_MM)),
            (
                "nozzle",
                lambda: (
                    self.mode() == "assist_both"
                    and self.fake.tip_mm > self.fake.gears_mm + 40.0
                ),
            ),
        ):
            with self.subTest(part):
                m = self.parked()
                self.load(when=when, then=m.ace.link_down)
                self.assertFailed("the ACE is not connected", False)
                self.assertUnknownPlace()
                self.assertTrue(self.lane().loaded_to_hub)
                m.ace.link_up()
                calls = len(m.ace.feed.calls)
                self.run_for(30.0)  # nothing goes on by itself
                self.assertEqual(len(m.ace.feed.calls), calls)
                self.fake.max_strain_mm = 0.0  # the head finished its move
                self.load()
                self.assertLoaded()

    def test_something_else_moves(self):
        """A move of another lane comes first, then the load."""
        m = self.parked()

        def other() -> None:
            with self.unit.moves.hold(self.lane(2)):
                m.reactor.pause(m.reactor.now + 60.0)
                self.assertEqual(self.fed(), [])

        self.background(other)
        self.load()
        self.assertLoaded()

    def test_the_spool_is_taken_out(self):
        m = self.parked()

        def out() -> None:
            self.fake.spool_out()
            self.end("runout")

        self.load(when=lambda: self.fake.tip_mm > 600.0, then=out)
        self.assertFailed("the spool ran out", False)
        self.assertFalse(self.lane().prep_state or self.lane().loaded_to_hub)
        self.assertFalse(m.saved()["lane1"]["loaded_to_hub"])


class WheelTest(MovesTest):
    """The filament wheel of a head tells whether a load worked. Its clog alarm
    is off while the driver moves filament."""

    def parked(self, *args, **kwargs):
        m = super().parked(*args, **kwargs)
        self.alarm = m.wheel(0).runout_helper
        # As at a print's start: the sensor looks four times a second
        m.send_event("idle_timeout:printing", 0.0)
        return m

    def backed_out(self) -> bool:
        """The first try is over."""
        return any(mm < 0.0 for mm, _ in self.m.turned)

    def purge(self, mm: float) -> None:
        """What the print does, without the driver."""
        self.m.moves.append((mm, 5.0))
        self.background(self.m._wait_moves)
        self.run_for(mm / 5.0 + 5.0)

    def assertWarned(self, times: int) -> None:
        warning = "(extruder0) doesn't turn, so this load isn't checked"
        self.assertSaid(warning, times)

    def test_no_wheel(self):
        """It loads without the check. The wheel of another head is not its."""
        for misses in (0, 1):
            with self.subTest(misses=misses):
                m = self.parked()
                del m.objects["filament_motion_sensor fm_ex0"]
                self.fake.misses = misses
                self.load()
                self.assertTrue(self.lane().tool_loaded)
                self.assertEqual(m.turned, [CATCH, TO_NOZZLE])

    def test_a_wheel_that_works(self):
        """It decides, and nobody is warned."""
        for misses in (0, 1, 2):
            with self.subTest(misses=misses):
                m = self.parked()
                self.fake.misses = misses
                self.load()
                self.assertEqual(self.lane().tool_loaded, misses < 2)
                self.assertWarned(0)
                tries = min(misses + 1, 2)
                self.assertEqual(m.turned.count(TO_NOZZLE), tries)
                self.assertEqual(m.clogs, [])

    def test_a_wheel_that_does_not_turn(self):
        """It can't judge the load, and its alarm doesn't come later."""
        m = self.parked()
        self.fake.wheel_turns = False
        m.wheel(0).pulse_count = 100  # from earlier loads
        self.load()
        self.assertLoaded()
        self.assertEqual(m.turned.count(TO_NOZZLE), 2)
        self.assertWarned(1)
        self.assertTrue(self.alarm.sensor_enabled)
        self.purge(40.0)
        self.assertEqual(m.clogs, [])  # it counts from the load's end
        self.purge(20.0)
        self.assertEqual(m.clogs, [0])  # what comes after is covered

    def test_a_dead_wheel_and_a_tip_before_the_gears(self):
        m = self.parked()
        self.fake.wheel_turns = False
        self.block(self.fake.switch_mm + 605.0, times=1)
        self.load()
        self.assertLoaded()
        self.assertEqual(m.turned.count(CATCH), 2)
        self.assertWarned(1)

    def test_a_wheel_that_the_way_back_frees(self):
        """The second try is checked again, and nobody is warned."""
        for misses, blocks in ((0, 0), (2, 1)):
            with self.subTest(misses=misses):
                m = self.parked()
                self.fake.wheel_turns = False
                self.block(self.fake.switch_mm + 605.0, blocks)
                self.fake.misses = misses
                self.load(
                    when=self.backed_out,
                    then=lambda: setattr(self.fake, "wheel_turns", True),
                )
                self.assertEqual(self.lane().tool_loaded, not misses)
                self.assertWarned(0)
                self.assertEqual(m.clogs, [])

    def test_a_wheel_that_turned_a_little(self):
        """Under 20 counts it is stuck. With more, the check still decides."""
        for pulses, stuck in ((15, True), (25, False)):
            with self.subTest(pulses=pulses):
                m = self.parked()
                self.fake.wheel_turns = False

                def turn(pulses=pulses) -> None:
                    m.wheel(0).pulse_count += pulses

                self.load(
                    when=lambda: (
                        self.backed_out()
                        and self.feeds(FAST_MM)()
                        and self.fake.tip_mm > self.fake.switch_mm + 100.0
                    ),
                    then=turn,
                )
                self.assertEqual(self.lane().tool_loaded, stuck)
                self.assertWarned(int(stuck))

    def test_the_alarm_is_put_back_after_an_error(self):
        for on in (True, False):
            with self.subTest(on=on):
                m = self.parked()
                self.alarm.sensor_enabled = on
                self.broken_extruder(self.load)
                self.assertIs(self.alarm.sensor_enabled, on)
                self.run_for(5.0)
                self.assertEqual(m.clogs, [])

    def test_an_alarm_that_was_off_stays_off(self):
        """The other heads' alarms stay as they are."""
        m = self.parked()
        self.alarm.sensor_enabled = False
        states = []

        def look() -> None:
            alarms = [m.wheel(slot).runout_helper for slot in range(4)]
            states.extend(alarm.sensor_enabled for alarm in alarms)

        self.load(when=lambda: m.turned, then=look)
        self.assertLoaded()
        self.assertEqual(states, [False, True, True, True])
        self.assertFalse(self.alarm.sensor_enabled)

    def test_the_alarm_in_an_unload(self):
        """Off in both tries of a tip that is held, and on again after them."""
        m = self.in_head()
        self.fake.holds = 1
        states = []
        self.unload(
            when=lambda: len(m.turned) > len(LEFT),
            then=lambda: states.append(self.alarm.sensor_enabled),
        )
        self.assertParked()
        self.assertEqual(states, [False])
        self.assertTrue(self.alarm.sensor_enabled)


class UnloadTest(MovesTest):
    def test_unload(self):
        m = self.in_head()
        macro, temps = [], []
        m.objects["gcode"].register_command(
            "AFTER", lambda gcmd: macro.append(self.lane().tool_loaded)
        )
        m.afc.post_unload_macro = "AFTER"
        heater = m.extruders[0].heater
        self.unload(
            when=lambda: m.turned, then=lambda: temps.append(heater.now())
        )
        self.assertParked(within=15.0)
        self.assertHeadLeft()
        self.assertAlmostEqual(temps[0], 210.0, delta=2.1)
        self.assertEqual(m.turned, LEFT)
        self.assertEqual(TIP_BACK_MM, 95.0)
        self.assertEqual(m.fan_speeds, [1.0, 0.3])
        self.assertEqual(m.fan_targets, [0.0, 0.0])
        self.assertEqual(self.unit.moves.gaps, {"lane1": 599.0})
        self.assertEqual(self.fake.max_strain_mm, 0.0)
        self.assertEqual(m.most_hot, 1)
        self.assertEqual(macro, [False])

    def test_power_lost_in_the_rewind(self):
        m = self.in_head()
        saved = []
        self.unload(
            when=lambda: self.mode() == "rollback",
            then=lambda: saved.append(m.saved()["lane1"]["tool_loaded"]),
        )
        self.assertEqual(saved, [False])

    def test_every_material(self):
        for material, temp in (
            ("PLA", 210.0),
            ("pla-cf", 210.0),
            ("PETG", 230.0),
            ("ABS", 240.0),
            ("ASA", 245.0),
            ("PCTG", 235.0),  # 20 below its load temperature
        ):
            with self.subTest(material):
                m = self.in_head(material)
                wait = m.afc._wait_for_temp_within_tolerance
                with patch(m.afc, wait.__name__, wraps=wait) as wait:
                    self.unload()
                self.assertEqual(wait.call_args.args[1:], (temp, 4.0))
                self.assertAlmostEqual(m.temps[0], temp, delta=2.1)
                self.assertFalse(self.lane().tool_loaded)

    def test_settings(self):
        self.start()
        for soft in ("TPU 95A", "TPE", "peba"):
            self.assertFalse(self.unit.settings.unloads(soft))
        self.start(
            unit="tip_temps: PETG:220, PETG-HF:215\nno_auto_unload: PLA, TPU"
        )
        s = self.unit.settings
        self.assertEqual(s.tip_temp("PETG-HF", 250.0), 215.0)
        self.assertEqual(s.tip_temp("ABS", 260.0), 240.0)
        self.assertEqual(s.tip_temp(None, 240.0), 220.0)
        self.assertFalse(s.unloads("PLA+") or s.unloads("tpu 95A"))
        self.assertTrue(s.unloads(None) and s.unloads("PETG"))

    def test_refused_before_anything_moves(self):
        for material, online, text in (
            ("TPU 95A", True, "too soft for an automatic unload"),
            ("PLA", False, "is not connected. Connect it, then unload again"),
        ):
            with self.subTest(text):
                m = self.in_head(material)
                if not online:
                    m.ace.link_down()
                self.unload()
                self.assertFailed(text, True)
                self.assertNothingMoved()
                self.assertEqual(self.lane().status, AFCLaneState.TOOLED)
                self.assertHeat(0.0)

    def test_held_once(self):
        """It is pushed back in, and tried once more, 10 C hotter."""
        m = self.in_head()
        self.fake.holds = 1
        self.unload()
        self.assertParked()
        self.assertHeadLeft()
        self.assertEqual(m.turned, [*LEFT, (125.0, 6.0), *LEFT])
        self.assertAlmostEqual(m.temps[len(LEFT)], 220.0, delta=2.1)
        self.assertEqual(self.fake.max_strain_mm, 0.0)
        self.assertEqual(m.fan_speeds, [1.0, 0.3] * 2)

    def test_held_twice(self):
        m = self.in_head()
        self.fake.holds = 2
        self.unload()
        self.assertFailed("the head holds the tip", True)
        self.assertLoaded()
        self.assertHeadLeft()
        self.assertEqual(m.turned, [*LEFT, (125.0, 6.0), *LEFT, (95.0, 6.0)])
        self.assertEqual(self.fed(), [])  # nothing was rewound
        self.unload()  # it lets go now
        self.assertParked()

    def test_held_and_then_loose(self):
        """The push back in must get the filament into the gears, or the lane
        would count as loaded with its tip above them."""
        for holds, back_mm in ((1, 125.0), (2, 95.0)):
            with self.subTest(holds=holds):
                m = self.in_head()
                self.fake.holds = holds
                turns = m.ace.feed.head_turns

                def slips(slot, mm, whole, turns=turns, back=back_mm) -> None:
                    if whole != back:
                        turns(slot, mm, whole)

                m.ace.feed.head_turns = slips
                self.unload()
                self.assertFailed("does not take it back in", True)
                self.assertHeadLeft()
                # The way out: pulled out by hand
                self.fake.tip_mm = 1000.0
                self.do("UNSET_LANE_LOADED", 10.0)
                self.load()
                self.assertLoaded()

    def test_the_margin(self):
        """Up to 12 of the 95 mm may be missing."""
        for missing, free in ((11.0, True), (13.0, False)):
            with self.subTest(missing):
                m = self.in_head()
                turns = m.ace.feed.head_turns
                share = 1.0 - missing / 60.0

                def slips(slot, mm, whole, turns=turns, share=share) -> None:
                    pulls = whole == TIP_PULL[0]
                    turns(slot, mm * (share if pulls else 1.0), whole)

                m.ace.feed.head_turns = slips
                self.unload()
                self.assertEqual(self.lane().tool_loaded, not free)

    def test_link_lost_in_every_part(self):
        """In the head the lane stays, after that it is unloaded. Nothing
        goes on by itself."""
        for part, when, stays in (
            ("heating", lambda: self.unit.moves.busy(self.lane()), True),
            ("forming", lambda: (-30.0, 30.0) in self.m.turned, True),
            ("cooling", lambda: self.m.fan_speed == 1.0, True),
            ("pulling", lambda: self.fake.tip_mm < 1640.0, True),
            ("rewind", lambda: self.fake.tip_mm < 1300.0, False),
            ("to the park", lambda: self.fake.tip_mm < 700.0, False),
        ):
            with self.subTest(part):
                m = self.in_head()
                self.unload(when=when, then=m.ace.link_down)
                self.assertFailed("lane1: the ACE", stays)
                if part in ("forming", "cooling", "pulling"):
                    self.assertSaid("run UNSET_LANE_LOADED")
                self.assertHeadLeft()
                self.assertUnknownPlace()
                self.assertTrue(self.lane().loaded_to_hub)
                if part != "pulling":
                    # It is not pulled against an ACE that stands still
                    self.assertLess(self.fake.max_strain_mm, 50.0)
                feeds = len(self.fed())
                m.ace.link_up()
                self.run_for(30.0)
                self.assertEqual(len(self.fed()), feeds)
                # The way out that the message names
                if stays:
                    self.do("UNSET_LANE_LOADED", 10.0)
                self.load()
                self.assertLoaded()

    def test_the_ace_stops_while_the_tip_is_formed(self):
        for kind in ("tangled", "stuck", "stopped_sensors"):
            with self.subTest(kind):
                m = self.in_head()
                self.unload(
                    when=lambda: (-10.0, 1.0) in self.m.turned,
                    then=self.ends(kind),
                )
                self.assertFailed("stopped while the head let go", True)
                self.assertHeadLeft()
                self.assertNotIn(TIP_PULL, m.turned)

    def test_the_rewind_fails(self):
        """The head is free by then, so the lane is unloaded."""
        for kind in ("stuck", "stopped", "timeout"):
            with self.subTest(kind):
                self.in_head()
                self.unload(
                    when=lambda: self.mode() == "rollback", then=self.ends(kind)
                )
                self.assertFailed("lane1: the", False)
                self.assertEqual(self.lane().status, AFCLaneState.LOADED)
                self.assertUnknownPlace()
                self.load()
                self.assertLoaded()

    def test_a_start_that_did_not_happen(self):
        """The follow, then the rewind."""
        m = self.in_head()
        self.end("stopped")
        self.fake.next_start = NO_ANSWER
        with patch(self.unit.follow_check, "check"):
            self.unload()
        self.assertFailed("no answer", True)
        self.assertEqual(m.turned, [])
        self.assertHeadLeft()
        self.unload(
            when=lambda: TIP_PULL in m.turned,
            then=lambda: setattr(self.fake, "next_start", NO_ANSWER),
        )
        self.assertFalse(self.lane().tool_loaded)
        self.assertSaid("no answer", 2)

    def test_a_stop_that_is_ignored(self):
        """Nothing moves after it."""
        self.in_head()
        self.fake.ignore_stop_s = 60.0
        self.unload()
        self.assertFailed("did not stop feeding", True)
        self.assertEqual(self.fed(), [])

    def test_the_extruder_fails(self):
        self.in_head()
        toolhead = self.m.objects["toolhead"]
        error = self.m.command_error("too far")
        with patch(toolhead, "wait_moves", side_effect=error):
            self.unload(error="too far")
        self.assertTrue(self.lane().tool_loaded)
        self.assertHeadLeft()

    def test_a_lane_that_does_not_follow_yet(self):
        self.in_head()
        self.end("tangled")
        self.run_for(5.0)
        self.unload()
        self.assertParked()
        self.assertCounts(clears=1)

    def test_the_wipe(self):
        """While the tip sets, so the nozzle is still hot. Not in a print. The
        fan stays at full speed for the pull, also after the wipe."""
        for state, wipe_s, wipes in (
            ("standby", 7.0, 1),
            ("complete", 0.0, 1),  # its switch is off
            ("printing", 7.0, 0),
            ("paused", 7.0, 0),
        ):
            with self.subTest(state):
                m = self.in_head()
                m.print_state, m.wipe_s = state, wipe_s
                pulled = []
                self.unload(
                    when=lambda: len(m.turned) == len(LEFT),
                    then=lambda: pulled.extend((m.reactor.now, m.fan_speed)),
                )
                self.assertParked()
                self.assertHeadLeft()
                self.assertEqual(pulled[1], 1.0)
                self.assertEqual(len(m.wipes), wipes)
                for at, target, moves in m.wipes:
                    self.assertEqual((target, moves), (0.0, len(TIP_FORM)))
                    # The pull comes right after it, but not before 5 s
                    self.assertAlmostEqual(
                        pulled[0] - at, max(wipe_s, 5.0), delta=0.3
                    )

    def test_unload_of_the_users_own_macro(self):
        """AFC takes the lane out of the head, and nobody stops the follow."""
        m = self.in_head()
        self.lane().custom_unload_cmd = "M104 S0"
        self.unload()
        self.assertFalse(self.lane().tool_loaded)
        self.assertFalse(m.ace.feed.is_following(0))

    def test_a_print_pauses(self):
        m = self.in_head(printing=True)
        self.set_heat(220.0)
        self.fake.holds = 2
        macro = []
        m.objects["gcode"].register_command("AFTER", macro.append)
        m.afc.post_unload_macro = "AFTER"
        self.unload()
        self.assertCounts(pauses=1)
        self.assertEqual(macro, [])
        self.assertEqual(self.lane().status, AFCLaneState.TOOLED)
        # The tip moves have changed the heater, and RESUME heats to the print's
        self.assertHeat(0.0)
        self.do("RESUME")
        self.assertEqual(m.turned[-1], (20.0, 5.0))
        self.assertHeat(220.0)


class OldEndTest(MovesTest):
    """The spool has run out, and its end is still on the way to the head."""

    def ran_out(self, end_mm: float, follow: bool):
        m = self.in_head("PC")  # AFC heats to more than its tip needs
        self.fake.spool_out()
        self.fake.end_mm = end_mm
        self.run_for(2.0)
        if not follow:
            self.end("stopped")
            self.run_for(2.0)
        return m

    def fill_slot(self) -> None:
        """With another spool. It stays there while the old end moves."""
        shift = self.fake.shift

        def shift_old_end(mm: float) -> None:
            shift(mm)
            self.fake.filled = True

        self.fake.shift = shift_old_end
        self.fake.filled = True

    def new_spool_behind(self, end_mm: float, tail_out: bool):
        """The slot is full again, while the old end is still there."""
        m = self.ran_out(end_mm, True)
        self.fill_slot()
        self.run_for(1.5)
        if tail_out:
            self.end("tail_out")
        self.run_for(3.0)
        self.assertEqual(self.lane().material, "PC")  # what the head holds
        self.assertTold("behind the rest of the old filament")
        return m

    def assertTold(self, text: str) -> None:
        """Said once, and then forgotten, so a test sees when it comes again."""
        self.assertSaid(text)
        self.m.console.clear()

    def assertANewSpoolLoads(self) -> None:
        self.fake.spool_in()
        self.fake.max_strain_mm = 0.0
        self.m.ace.show_switch(0)
        self.run_for(30.0)
        self.load()
        self.assertLoaded()

    def test_the_ace_holds_the_end(self):
        """The pause message sends the user here."""
        for follow in (False, True):
            with self.subTest(follow=follow):
                m = self.ran_out(20.0, follow)
                self.unload()
                lane = self.lane()
                self.assertSaid("lane1: the head", 0)
                self.assertFalse(lane.tool_loaded or lane.prep_state)
                self.assertFalse(lane.loaded_to_hub or self.fake.filled)
                self.assertEqual(lane.status, AFCLaneState.NONE)
                self.assertEqual(lane.material, "")
                self.assertLessEqual(self.fake.tip_mm, 0.0)  # all of it
                self.assertHeadLeft()
                self.assertEqual(m.turned, LEFT)
                self.assertAlmostEqual(m.temps[0], 250.0, delta=2.1)
                self.assertEqual(self.fed()[0], ("rollback", 60.0, 10.0))
                self.assertEqual(self.fed()[-1][0], "unload")
                # The buffer and the slack of the tube take the forming
                self.assertLessEqual(self.fake.max_strain_mm, 40.0)
                self.assertANewSpoolLoads()

    def test_the_ace_waits_for_the_wipe(self):
        """Its rollback would pull at a tip that the head still holds."""
        m = self.ran_out(20.0, False)
        ends = []
        self.unload(
            when=lambda: self.mode() == "rollback",
            then=lambda: ends.append(m.reactor.now),
        )
        self.assertGreaterEqual(ends[0] - m.wipes[0][0], m.wipe_s)

    def test_the_unload_of_a_held_end_fails(self):
        """The ACE can't push it back in, so there is no second try."""
        for how, text in (
            ("held", "the head holds the tip"),
            ("link", "the ACE is not connected"),
        ):
            with self.subTest(how):
                m = self.ran_out(20.0, False)
                if how == "held":
                    self.fake.holds = 1
                    self.unload()
                else:
                    self.unload(
                        when=lambda: self.mode() == "rollback",
                        then=m.ace.link_down,
                    )
                self.assertFailed(text, True)
                self.assertHeadLeft()

    def test_the_extruder_fails_while_it_is_pulled(self):
        self.ran_out(20.0, False)
        self.broken_extruder(self.unload)
        self.assertTrue(self.lane().tool_loaded)

    def test_the_end_was_fed_out(self):
        """With or without the ACE, or a new spool: they are not in the way."""
        for online, filled in ((True, False), (False, False), (True, True)):
            with self.subTest(online=online, filled=filled):
                m = self.ran_out(20.0, True)
                self.end("tail_out")
                self.fake.end_mm = 200.0
                self.run_for(3.0)
                if filled:
                    self.fill_slot()
                    self.run_for(3.0)
                if not online:
                    m.ace.link_down()
                self.unload()
                self.assertSaid("pull it out by hand")
                self.assertFalse(self.lane().tool_loaded)
                status = AFCLaneState.LOADED if filled else AFCLaneState.NONE
                self.assertEqual(self.lane().status, status)
                self.assertEqual((self.fed(), m.turned), ([], LEFT))
                self.assertAlmostEqual(m.temps[0], 250.0, delta=2.1)
                self.assertHeadLeft()

    def test_not_known_and_nothing_there(self):
        """After a restart: the ACE's gear turns on nothing."""
        m = self.ran_out(DRIVE_MM + 100.0, False)
        self.unload()
        self.assertSaid("pull it out by hand")
        self.assertFalse(self.lane().tool_loaded or self.lane().loaded_to_hub)
        self.assertEqual(self.fed(), [("rollback", 60.0, 10.0)])
        self.assertCounts(pauses=0)
        # The rest stays in the tube: another spool must not push into it
        self.fake.leftover = True
        self.fake.spool_in()
        self.run_for(3.0)
        m.ace.show_switch(0)
        self.load()
        self.assertFailed("isn't from this spool", False)

    def test_a_new_spool_behind_the_old_end(self):
        """Nothing moves until it is out. Then the unload works."""
        for end_mm, tail_out in ((20.0, False), (135.0, True)):
            with self.subTest(end_mm):
                self.new_spool_behind(end_mm, tail_out)
                for times in (1, 2):
                    self.unload()
                    self.assertSaid("Take the new spool out, then", times)
                self.assertTrue(self.lane().tool_loaded)
                self.assertNothingMoved()
                self.assertHeat(0.0)
                del self.fake.shift
                self.fake.filled = False
                self.run_for(3.0)
                self.unload()
                self.assertFalse(self.lane().tool_loaded)
                self.assertEqual(self.lane().status, AFCLaneState.NONE)
                self.assertSaid("pull it out by hand", int(tail_out))
                self.assertANewSpoolLoads()

    def test_a_new_spool_while_the_unload_waits(self):
        """For the move of another lane, after AFC has heated the head."""
        m = self.ran_out(20.0, True)

        def other() -> None:
            with self.unit.moves.hold(self.lane(2)):
                m.reactor.pause(m.reactor.now + 90.0)
                self.fill_slot()
                m.reactor.pause(m.reactor.now + 3.0)
                self.assertTold("behind the rest of the old filament")

        self.background(other)
        self.unload()
        self.assertFailed("Take the new spool out, then unload", True)
        self.assertNothingMoved()

    def test_a_new_spool_that_does_not_come_out(self):
        """The message names another way, by hand at the head."""
        m = self.new_spool_behind(60.0, True)
        self.unload()
        self.assertSaid("pull the filament out by hand")
        del self.fake.shift
        self.fake.spool_in()  # the old filament is gone, the new one is not
        m.ace.show_switch(0)
        self.do("UNSET_LANE_LOADED", 10.0)
        self.load()
        self.assertLoaded()

    def test_a_false_empty_reading(self):
        """The spool is good, but it looks like a new one. The way out by hand
        keeps it."""
        self.in_head()
        self.fake.filled = False
        self.run_for(1.5)
        self.fake.filled = True
        self.end("stopped")
        self.run_for(3.0)
        self.assertTold("behind the rest of the old filament")
        self.unload()
        self.assertFailed("If it doesn't come out, heat the head", True)
        self.assertNothingMoved()
        self.fake.tip_mm = 1500.0  # pulled out of the head by hand
        self.do("UNSET_LANE_LOADED", 10.0)
        self.load()
        self.assertLoaded()
        self.unload()
        self.assertParked()  # with its material

    def test_a_new_spool_behind_the_old_end_in_a_print(self):
        """The pause says it."""
        m = self.new_spool_behind(60.0, False)
        m.print_state = "printing"
        self.run_for(60.0)
        self.assertCounts(pauses=0)
        self.end("tail_out")
        self.run_for(3.0)
        self.assertCounts(pauses=1)
        self.assertSaid("Take the new spool out, then unload")


class OtherMovesTest(MovesTest):
    def eject(self, **kwargs) -> None:
        self.do("LANE_UNLOAD LANE=lane1", **kwargs)

    def test_eject(self):
        feed = self.parked().ace.feed
        with patch(feed, "move_wait_s", wraps=feed.move_wait_s) as wait_s:
            self.eject()
        wait_s.assert_called_with(0, 2000.0, 80.0, reverse=True)
        self.assertFalse(self.fake.filled)
        self.assertEqual(self.fed(), [("unload", 2000.0, 80.0)])
        lane = self.lane()
        self.assertEqual(lane.status, AFCLaneState.NONE)
        self.assertFalse(lane.prep_state or lane.loaded_to_hub)
        self.assertEqual(lane.material, "")
        self.eject()  # nothing to do
        self.assertEqual(len(self.fed()), 1)

    def test_eject_with_filament_at_the_switch(self):
        """This lane's, after a load that was blocked, or another piece."""
        for tip_mm, on_its_way in (
            (1200.0, True),
            (PARK_MM, True),
            (PARK_MM, False),
        ):
            with self.subTest(tip_mm=tip_mm, on_its_way=on_its_way):
                m = self.parked(tip_mm)
                self.fake.leftover = True
                m.ace.show_switch(0)
                self.lane().loaded_to_hub = on_its_way
                self.eject()
                self.assertFalse(self.fake.filled)

    def test_eject_that_ends_oddly(self):
        """Only the slot counts."""

        def out() -> None:
            self.fake.spool_out()
            self.end("stuck")

        # An error has to be cleared, so one start is refused
        for name, then, starts in (
            ("empty", out, 1),
            ("stuck", self.ends("stuck"), 3),
            ("stopped", self.ends("stopped"), 2),
        ):
            with self.subTest(name):
                self.parked()
                self.eject(when=lambda: self.mode() == "unload", then=then)
                self.assertFalse(self.fake.filled)
                self.assertEqual(len(self.fed()), starts)

    def test_eject_fails(self):
        """AFC must not take the lane for empty."""
        for how, error in (
            ("link", "lane1: "),
            ("stuck", "lane1: "),
            ("done", "lane1: "),
            ("unload_incomplete", "by hand, and cut off its tip"),
        ):
            with self.subTest(how):
                m = self.parked()
                start = m.ace.feed.start_move

                def start_move(*args, how=how, start=start) -> object:
                    self.fake.next_end = End(how, after_mm=100.0)
                    return start(*args)

                if how == "link":
                    self.eject(
                        when=lambda: self.mode() == "unload",
                        then=m.ace.link_down,
                        error=error,
                    )
                else:
                    m.ace.feed.start_move = start_move
                    self.eject(error=error)
                lane = self.lane()
                self.assertEqual(lane.status, AFCLaneState.LOADED)
                self.assertEqual(lane.material, "PLA")
                self.assertTrue(lane.prep_state and lane.loaded_to_hub)
                self.assertEqual(m.afc.current_state, State.IDLE)
                self.assertTrue(m.saved()["lane1"]["loaded_to_hub"])

    def test_lane_move(self):
        self.parked()
        self.unit.moves.gaps["lane1"] = 599.0
        self.do("LANE_MOVE LANE=lane1 DISTANCE=50")
        self.do("LANE_MOVE LANE=lane1 DISTANCE=-20")
        moves = [("feed", 50.0, 40.0), ("rollback", 20.0, 40.0)]
        self.assertEqual(self.fed(), moves)
        self.assertUnknownPlace()
        self.assertEqual(self.m.afc.current_state, State.IDLE)

    def test_lane_move_fails(self):
        move = "LANE_MOVE LANE=lane1 DISTANCE=50"
        self.parked()
        self.block(320.0)
        self.do(move, error="something in the tube blocks")
        self.assertEqual(self.m.afc.current_state, State.IDLE)
        self.start()
        self.do(move, error="no filament in the slot")
        self.assertEqual(self.lane().status, AFCLaneState.NONE)
        self.in_head()
        self.do(move, error="loaded in its head")
        self.assertEqual(self.fed(), [])
        self.assertFollows(1)
        self.assertEqual(self.lane().status, AFCLaneState.TOOLED)

    def test_hub_load_ends(self):
        """AFC would ask for it until a hub sees filament, for ever."""
        self.parked()
        self.lane().loaded_to_hub = False
        self.do("HUB_LOAD LANE=lane1", error="HUB_LOAD isn't needed")
        self.assertEqual(self.lane().status, AFCLaneState.LOADED)
        self.assertEqual(self.m.afc.current_state, State.IDLE)

    def test_lane_reset(self):
        self.parked()
        self.assertIsNone(self.unit.get_lane_reset_command(self.lane(), 50.0))

    def test_a_new_spool_is_somewhere_else(self):
        self.parked()
        self.unit.moves.gaps["lane1"] = 599.0
        self.run_out(fed_out=False)
        self.assertEqual(self.unit.moves.gaps, {})


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main(warnings="ignore")

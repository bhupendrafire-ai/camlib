"""Named FANUC 0i-MB post parity: bytes, independent decoding, replay and release gate."""

from dataclasses import asdict, replace
import json
import math
import unittest

from camlib import EndPosition, ToolChangePosition
from camlib._buffers import native
from camlib.jobs import canned_pecks_at_output
from camlib.motion import Stop, WorkFrame
from camlib.post import LoweringOptions, ToolSetting, post_job, post_job_input
from test_rust_post import ROOT, example, plain, python_release

OEM = dict(tool_change="M6", spindle_cw="M3", spindle_ccw="M4", spindle_off="M5", coolant_off="M9", flood="M8")


def machine_for(job, *, units="mm", **settings):
    fanuc = example("fanuc_0imb_post")
    header = job.compile().setup("top").program_header()
    decimals = 3 if units == "mm" else 4
    start = header.initial_position_mm
    # Keep tool poses and gauge lengths representable at output precision (mm or inch).
    tools = []
    for index, tool in enumerate(header.tools, 1):
        kw = dict(number=index, length_register=index)
        if settings.get("tool_change_position_mode", "table") == "table":
            kw["position_after_mm"] = start
        tools.append(ToolSetting.for_tool(tool, **kw))
    if settings.pop("with_wear_d", False):
        tools = [replace(t, diameter_register=50 + i) for i, t in enumerate(tools, 1)]
    return fanuc.define_machine(
        "FANUC 0i-MB",
        tuple(tools),
        startup_units=units,
        startup_standard_modes=True,
        g92_shift_mm=(0, 0, 0),
        m_codes=settings.pop("m_codes", OEM),
        traverse_feed_mm_min=3000,
        work_to_machine=settings.pop("work_to_machine", WorkFrame()),
        output_units=units,
        decimals=decimals,
        max_feed_mm_min=10000,
        max_spindle_rpm=30000,
        max_sweep_rad=6.283185307179586,
        tool_changes=True,
        flood=True,
        tool_change_position_mode=settings.pop("tool_change_position_mode", "table"),
        rapid_mm_min=6000,
        **settings,
    )


class RustFanuc0iMBPostTest(unittest.TestCase):
    def assert_job(self, job, machine, accept=("unchecked_machine",), lowering=None):
        fanuc = example("fanuc_0imb_post")
        python = python_release(
            job,
            machine,
            set(accept),
            post=fanuc.Fanuc0iMBPost,
            decoder=fanuc.Fanuc0iMBDecoder,
            lowering=lowering,
        )
        planned, _ = canned_pecks_at_output(job, "top", machine)
        source = post_job_input(planned, "top", machine=machine, accept=accept, lowering=lowering)
        rust = post_job(source)
        self.assertEqual(rust["posting"]["definition"]["machine"], plain(machine.to_dict()))
        self.assertEqual(rust["posting"]["definition"]["post_version"], fanuc.Fanuc0iMBPost.version)
        self.assertEqual(rust["posting"]["definition"]["decoder_version"], fanuc.Fanuc0iMBDecoder.version)
        self.assertEqual(rust["released"], python["released"])
        self.assertEqual(rust["findings"], plain(python["findings"]))
        if python["released"]:
            self.assertEqual(rust["program"], python["text"])
            for key in ("lines", "motions", "accepted", "unchecked", "machine"):
                self.assertEqual(rust[key], plain(python[key]), key)
        else:
            self.assertIsNone(rust["program"])
            self.assertEqual(rust["refused"]["statuses"], python["statuses"])
        return rust

    def test_jobs_cycles_tapping_compensation_and_gate(self):
        from test_cutter_compensation import job as contour_job
        from test_drill_cycles import boring_job, job
        from test_fine_boring import job as fine_boring_job
        from test_tapping import job as tap_job, tapping

        cases = [
            (job(), {}, "G81 "),
            (job(dwell_s=0.5), dict(dwell_max_s=1e5), "G82 "),
            (job(peck_mm=1.5), dict(peck_return_mm=0.254), "G83 "),
            (job(peck_mm=1.5, peck_mode="chip_break"), dict(chip_break_return_mm=0.254), "G73 "),
            (boring_job(), {}, "G85 "),
            (boring_job(dwell_s=0.4), dict(dwell_max_s=1e5), "G89 "),
            (boring_job(spindle_stop=True), {}, "G86 "),
            (fine_boring_job(), dict(fine_bore_edge_deg=0.0, dwell_max_s=1e5), "G76 "),
            (tap_job(tapping), dict(rigid_tapping=True), "G84 "),
            (tap_job(lambda tap: tapping(tap, hand="left")), dict(rigid_tapping=True), "G74 "),
            (tap_job(tapping), dict(rigid_tapping_m29=True), "M29 S600\nG84 "),
            (tap_job(lambda tap: tapping(tap, hand="left")), dict(rigid_tapping_m29=True), "M29 S600\nG74 "),
            (contour_job(compensation="wear"), dict(with_wear_d=True), "G1 G41 "),
        ]
        for j, options, snippet in cases:
            for units in ("mm", "inch"):
                with self.subTest(snippet=snippet, units=units):
                    setup = j.setups[0]
                    opts = dict(options)
                    if units == "inch":
                        rounded_init = tuple(
                            math.ceil(v / 25.4 * 10000 - 1e-12) / 10000 * 25.4 if i == 2 else round(v / 25.4, 4) * 25.4
                            for i, v in enumerate(setup.initial_position_mm)
                        )
                        rounded_tools = tuple(
                            replace(
                                t,
                                gauge_length_mm=round(t.gauge_length_mm / 25.4, 4) * 25.4,
                                holders=tuple(
                                    replace(
                                        h,
                                        z_max_mm=round(t.gauge_length_mm / 25.4, 4) * 25.4
                                        if h.z_max_mm == t.gauge_length_mm
                                        else h.z_max_mm,
                                    )
                                    for h in t.holders
                                ),
                            )
                            for t in setup.tools
                        )
                        by_id = {t.id: t for t in rounded_tools}
                        rounded_ops = tuple(
                            replace(n, operation=replace(n.operation, tool=by_id[n.operation.tool.id]))
                            if hasattr(n.operation, "tool") and n.operation.tool.id in by_id
                            else n
                            for n in setup.operations
                        )
                        setup = replace(
                            setup,
                            tools=rounded_tools,
                            operations=rounded_ops,
                            initial_position_mm=rounded_init,
                        )
                    if len(setup.tools) > 1:
                        # 127.0 mm == 5.0 inch exact in both mm and inch.
                        home_z = 127.0
                        setup = replace(
                            setup,
                            tool_change=ToolChangePosition(gauge_z_mm=home_z),
                            initial_position_mm=(0.0, 0.0, home_z - setup.tools[0].gauge_length_mm),
                        )
                        opts["tool_change_position_mode"] = "z_home"
                        opts["tool_change_home_z_mm"] = home_z
                    j_case = replace(j, setups=(setup,))
                    m = machine_for(j_case, units=units, **opts)
                    rust = self.assert_job(j_case, m, lowering=LoweringOptions())
                    self.assertTrue(rust["released"])
                    self.assertIn(snippet, rust["program"])
                    if options.get("rigid_tapping"):
                        self.assertNotIn("M29", rust["program"])
        j = job()
        self.assertFalse(self.assert_job(j, machine_for(j), accept=())["released"])

    def test_probing_inspection_plus_parity(self):
        from test_probing import FANUC_FEEDS, bore, corner, job as probe_job

        for switching in (False, True):
            for op, expected, accept in (
                (bore(**FANUC_FEEDS), "G65 P9814 ", ("unchecked_machine", "violation")),
                (corner(**FANUC_FEEDS), "G65 P9811 ", ("unchecked_machine",)),
            ):
                with self.subTest(switching=switching, expected=expected):
                    j = probe_job(op)
                    m = machine_for(
                        j,
                        inspection_plus_fast_feed_mm_min=2000,
                        inspection_plus_switching=switching,
                    )
                    rust = self.assert_job(j, m, accept=accept, lowering=LoweringOptions())
                    self.assertTrue(rust["released"])
                    self.assertIn(expected, rust["program"])
                    if switching:
                        self.assertIn("G65 P9832\n", rust["program"])
                        self.assertIn("G65 P9833\n", rust["program"])
                    else:
                        self.assertNotIn("G65 P9832", rust["program"])

    def test_program_golden_two_tools_z_home_and_oem_m_codes(self):
        from test_fanuc_0imb_post import Fanuc0iMBTest

        fanuc = example("fanuc_0imb_post")
        p, m = Fanuc0iMBTest.machine(None)
        python = "".join(c.text for c in fanuc.post_fanuc(p, m))
        source = dict(program=p.to_dict(), machine=m.to_dict(), lowering=asdict(LoweringOptions()))
        rust = json.loads(native.post_program(json.dumps(source)))
        self.assertEqual(rust["program"], python)
        self.assertEqual(rust["program"], (ROOT / "fixtures/posts/F0IMB1000.NC").read_text())
        fixture = ROOT / "fixtures/posts/rust/fanuc-0imb-program"
        self.assertEqual(json.loads(fixture.with_suffix(".json").read_text()), plain(source))
        self.assertEqual(fixture.with_suffix(".nc").read_text(), python)

        # Two tools with z_home and alternate OEM M codes (including M29 when rigid_tapping_m29=False).
        p2, first, second = Fanuc0iMBTest.gauge_pose_job(None)
        declared = (
            ToolSetting.for_tool(first, number=2, length_register=7),
            ToolSetting.for_tool(second, number=3, length_register=8),
        )
        mapped = dict(OEM, tool_change="M26", flood="M28", coolant_off="M29")
        _, m_zhome = Fanuc0iMBTest.machine(
            None,
            tools=declared,
            tool_change_position_mode="z_home",
            tool_change_home_z_mm=380,
            m_codes=mapped,
            optional_stop_enabled=True,
        )
        p2_stop = replace(p2, events=(*p2.events, Stop(True)))
        python2 = "".join(c.text for c in fanuc.post_fanuc(p2_stop, m_zhome))
        rust2 = json.loads(
            native.post_program(
                json.dumps(
                    dict(program=p2_stop.to_dict(), machine=m_zhome.to_dict(), lowering=asdict(LoweringOptions()))
                )
            )
        )
        self.assertEqual(rust2["program"], python2)
        self.assertIn("G1 G43 H7 Z20. F3000.\n", rust2["program"])
        self.assertIn("G1 G49 Z80. F3000.\n", rust2["program"])
        self.assertIn("G1 G43 H8 Z10. F3000.\n", rust2["program"])
        self.assertIn("M26\n", rust2["program"])
        self.assertIn("M1\n", rust2["program"])

    def test_job_golden_end_position_and_machine_model(self):
        from camlib.machine import Box
        from test_drill_cycles import job
        from test_machine import model

        j = job(dwell_s=0.5)
        m = machine_for(j, dwell_max_s=1e5)
        rust = self.assert_job(j, m, lowering=LoweringOptions())
        f = ROOT / "fixtures/posts/rust/fanuc-0imb-drill"
        self.assertEqual(rust["program"], f.with_suffix(".nc").read_text())
        source = plain(post_job_input(j, "top", machine=m, accept=("unchecked_machine",), lowering=LoweringOptions()))
        source["manifest"]["run"]["id"] = "fanuc-0imb-drill-fixture"
        self.assertEqual(source, json.loads(f.with_suffix(".json").read_text()))

        # Declared crash_model releases cleanly with accept=().
        header = j.compile().setup("top").program_header()
        declared = model(header, m)
        t = header.tools[0]
        declared = replace(
            declared,
            tool_change_routes={
                t.id: replace(
                    declared.tool_change_routes[t.id],
                    index_envelopes=(Box((-7, -7, -t.gauge_length_mm - 1), (7, 7, 1)),),
                ),
            },
        )
        p = header.initial_position_mm
        declared = replace(declared, initial_axes_mm=(p[0], p[1], p[2] + t.gauge_length_mm))
        rust_model = self.assert_job(j, replace(m, crash_model=declared), accept=(), lowering=LoweringOptions())
        self.assertTrue(rust_model["released"])
        self.assertEqual(rust_model["machine"]["status"], "clear")
        self.assertEqual(rust_model["machine"]["decoded_motions"], rust_model["motions"])

        # EndPosition parity.
        setup = j.setups[0]
        j_end = replace(j, setups=(replace(setup, end_position=EndPosition(gauge_z_mm=80.0, xy_mm=(5.0, 5.0))),))
        rust_end = self.assert_job(j_end, m, lowering=LoweringOptions())
        self.assertIn("G1 G49 Z80. F3000.\n", rust_end["program"])

    def test_controller_requires_matching_python_pair(self):
        from pathlib import Path
        from tempfile import TemporaryDirectory

        from camlib.post import GCodePost, NativeGCodeDecoder, PostEngine
        from test_drill_cycles import job

        fanuc = example("fanuc_0imb_post")
        j = job()
        m = machine_for(j)
        for post, decoder in (
            (GCodePost, NativeGCodeDecoder),
            (fanuc.Fanuc0iMBPost, NativeGCodeDecoder),
            (GCodePost, fanuc.Fanuc0iMBDecoder),
        ):
            with self.subTest(post=post.__name__, decoder=decoder.__name__):
                with self.assertRaisesRegex(ValueError, "controller 'fanuc_0i_mb' requires matching post and decoder"):
                    PostEngine(m, post, decoder=decoder)
        with TemporaryDirectory() as directory:
            target = Path(directory) / "mismatch.nc"
            with self.assertRaisesRegex(ValueError, "requires matching post and decoder"):
                j.post_nc("top", machine=m, path=target, accept={"unchecked_machine"})
            self.assertFalse(target.exists())
        self.assertTrue(self.assert_job(j, m, lowering=LoweringOptions())["program"].startswith("%\nO1000\n"))

    def test_refusals_match_python_and_rust(self):
        from test_drill_cycles import job
        from test_tapping import job as tap_job, tapping

        fanuc = example("fanuc_0imb_post")
        for j, settings, message in (
            (tap_job(tapping), {}, "rigid_tapping_m29"),
            (tap_job(lambda tap: tapping(tap, hand="left")), {}, "writes no left-hand tapping cycle"),
            (job(dwell_s=0.5), {}, "dwell_max_s"),
            (job(peck_mm=1.5), dict(peck_return_mm=0.5), "peck_reentry_mm|reentry"),
        ):
            m = machine_for(j, **settings)
            with self.subTest(message=message):
                with self.assertRaisesRegex(Exception, message):
                    j.post_nc(
                        "top",
                        machine=m,
                        post=fanuc.Fanuc0iMBPost,
                        decoder=fanuc.Fanuc0iMBDecoder,
                        accept={"unchecked_machine"},
                    )
                with self.assertRaisesRegex(ValueError, message):
                    post_job(post_job_input(j, "top", machine=m, accept=("unchecked_machine",)))


if __name__ == "__main__":
    unittest.main()

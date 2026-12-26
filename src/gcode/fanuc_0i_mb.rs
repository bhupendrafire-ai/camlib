//! Named controller contract. FANUC 0i-MB sources: B-63844EN/02 (February 2003),
//! length-offset memory A, §§5.5, 13.1-13.2, 14.4 and Appendix G.
//! See docs/fanuc-0imb-post.md for page references and external setup premises.
use super::machine::{Machine, ToolSetting};
use crate::motion::Plane;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

const OEM_KEYS: [&str; 6] = [
    "coolant_off",
    "flood",
    "spindle_ccw",
    "spindle_cw",
    "spindle_off",
    "tool_change",
];

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fanuc0iMB {
    pub startup_units: String,
    pub startup_standard_modes: bool,
    pub g92_shift_mm: [f64; 3],
    pub oem_m_codes: Vec<[String; 2]>,
    pub program_number: u32,
    pub optional_stop_enabled: bool,
    #[serde(deserialize_with = "required_option")]
    pub peck_return_mm: Option<f64>,
    #[serde(deserialize_with = "required_option")]
    pub chip_break_return_mm: Option<f64>,
    #[serde(deserialize_with = "required_option")]
    pub fine_bore_edge_deg: Option<f64>,
    pub rigid_tapping: bool,
    pub rigid_tapping_m29: bool,
    #[serde(deserialize_with = "required_option")]
    pub inspection_plus_fast_feed_mm_min: Option<f64>,
    pub inspection_plus_switching: bool,
    pub reference: String,
}

fn required_option<'de, D: serde::Deserializer<'de>>(d: D) -> Result<Option<f64>, D::Error> {
    Option::deserialize(d)
}

fn valid_oem_m_code(code: &str, rigid_tapping_m29: bool) -> bool {
    let Some(digits) = code.strip_prefix('M') else {
        return false;
    };
    if digits.is_empty()
        || digits.len() > 2
        || digits.starts_with('0')
        || !digits.bytes().all(|b| b.is_ascii_digit())
    {
        return false;
    }
    let Ok(n) = digits.parse::<u32>() else {
        return false;
    };
    if matches!(n, 1 | 2 | 30 | 98 | 99) {
        return false;
    }
    if rigid_tapping_m29 && n == 29 {
        return false;
    }
    true
}

fn opt_eq(a: Option<f64>, b: Option<f64>) -> bool {
    match (a, b) {
        (None, None) => true,
        (Some(x), Some(y)) => x == y,
        _ => false,
    }
}

impl Fanuc0iMB {
    /// Work Z of `tool`'s tip after M06: its measured table pose, or
    /// (`z_home`) the gauge line's declared Z less the tool's gauge length.
    pub fn tip_z_after_change_mm(&self, m: &Machine, tool: &ToolSetting) -> Result<f64, String> {
        if m.tool_change_position_mode == "z_home" {
            let home_z = m
                .tool_change_home_z_mm
                .ok_or("z_home tool change mode requires tool_change_home_z_mm")?;
            Ok(home_z - m.work_to_machine.origin_mm[2] - tool.gauge_length_mm)
        } else {
            let pose = tool
                .position_after_mm
                .ok_or("table tool change mode requires ToolSetting.position_after_mm")?;
            Ok(pose[2])
        }
    }

    pub fn validate(&self, m: &Machine) -> Result<(), String> {
        let d = &m.dialect;
        let require = |ok: bool, message: &str| if ok { Ok(()) } else { Err(message.to_string()) };

        require(
            self.startup_units == m.output_units,
            "startup/output units must agree; changing stored offset units is not modeled",
        )?;
        require(
            self.startup_standard_modes && self.g92_shift_mm == [0.; 3],
            "declare length-off, standard Cartesian/no-transform/no-macro/no-AI startup and zero G92 shift",
        )?;
        require(
            !(self.rigid_tapping && self.rigid_tapping_m29),
            "declare one rigid tapping premise: rigid_tapping (5200#0 = 1) or rigid_tapping_m29 (5200#0 = 0)",
        )?;
        require(
            (1..=7999).contains(&self.program_number),
            "reference program number must be 1..7999",
        )?;
        require(
            m.traverse_feed_mm_min.is_some() && !m.arcs && !m.helices && m.planes == [Plane::Xy],
            "reference uses G17 and explicit G1 traverse/curve lowering",
        )?;
        require(
            ["table", "z_home"].contains(&m.tool_change_position_mode.as_str()),
            "declare where M06 leaves the spindle: tool_change_position_mode=\"z_home\" with tool_change_home_z_mm (the gauge line's machine Z after M06; X and Y stay), or tool_change_position_mode=\"table\" with each ToolSetting.position_after_mm (the measured tip pose)",
        )?;
        require(
            m.decimals <= if m.output_units == "mm" { 3 } else { 4 },
            "reference emits at most IS-B precision",
        )?;
        require(
            m.max_tool_number <= 200 && m.max_length_register <= 200,
            "reference table subset is T/H1..200",
        )?;
        require(
            m.work_to_machine.x == [1., 0., 0.]
                && m.work_to_machine.y == [0., 1., 0.]
                && m.work_to_machine.z == [0., 0., 1.],
            "stored work offset requires Cartesian translation",
        )?;

        let mut oem: BTreeMap<&str, &str> = BTreeMap::new();
        let mut oem_values: BTreeSet<&str> = BTreeSet::new();
        for [k, v] in &self.oem_m_codes {
            oem.insert(k.as_str(), v.as_str());
            oem_values.insert(v.as_str());
        }
        require(
            self.oem_m_codes.len() == OEM_KEYS.len()
                && oem.len() == OEM_KEYS.len()
                && OEM_KEYS.iter().all(|k| oem.contains_key(k))
                && oem_values.len() == OEM_KEYS.len(),
            "bind distinct OEM tool/spindle/flood/off M functions",
        )?;
        require(
            oem.values()
                .all(|c| valid_oem_m_code(c, self.rigid_tapping_m29)),
            "OEM functions need unreserved M codes below 100 (M29 selects rigid tapping when declared)",
        )?;

        let mut expected: Vec<(&str, &str)> = vec![
            ("linear", "G1"),
            ("units_mm", "G21"),
            ("units_inch", "G20"),
            ("absolute", "G90"),
            ("plane_xy", "G17"),
            ("feed_per_minute", "G94"),
            ("radius_off", "G40"),
            ("radius_left", "G41"),
            ("radius_right", "G42"),
            ("length_off", "G49"),
            ("cycles_off", "G80"),
            ("frame_reset", "G52"),
            ("exact_stop", "G61"),
            ("length_on", "G43"),
            ("spindle_cw", oem["spindle_cw"]),
            ("spindle_ccw", oem["spindle_ccw"]),
            ("spindle_off", oem["spindle_off"]),
            ("tool_change", oem["tool_change"]),
            ("flood", oem["flood"]),
            ("coolant_off", oem["coolant_off"]),
            ("stop", "M0"),
            ("optional_stop", "M1"),
            ("end", "M30"),
            ("drill_cycle", "G81"),
            ("drill_dwell_cycle", "G82"),
            ("cycle_return_initial", "G98"),
            ("bore_cycle", "G85"),
            ("bore_dwell_cycle", "G89"),
            ("bore_stop_cycle", "G86"),
        ];
        if self.peck_return_mm.is_some() {
            expected.push(("peck_cycle", "G83"));
        }
        if self.chip_break_return_mm.is_some() {
            expected.push(("chip_break_cycle", "G73"));
        }
        if self.fine_bore_edge_deg.is_some() {
            expected.push(("fine_bore_cycle", "G76"));
        }
        if self.rigid_tapping || self.rigid_tapping_m29 {
            expected.extend([("tap_cycle", "G84"), ("tap_cycle_left", "G74")]);
        }

        let expected_probing = self
            .inspection_plus_fast_feed_mm_min
            .map(|_| "inspection_plus");
        let dialect_ok = !m.mist
            && d.commands.len() == expected.len()
            && expected
                .iter()
                .all(|(e, c)| d.code(e).is_ok_and(|v| v == *c))
            && d.work_offsets == ["G54", "G55", "G56", "G57", "G58", "G59"]
            && d.axes == ["X", "Y", "Z"]
            && d.centers == ["I", "J", "K"]
            && d.tool_word == "T"
            && d.length_word == "H"
            && d.feed_word == "F"
            && d.speed_word == "S"
            && d.parentheses_comments
            && d.tool_change == "m6"
            && d.length_activation == "explicit"
            && d.radius_tolerance_mm == 0.
            && d.radius_relative_tolerance == 0.001
            && d.arc_word_mismatch_mm == 0.
            && d.fixed_modes == ["center_incremental", "rpm_mode"]
            && d.tap_pitch_word.is_none()
            && d.compensation_word == "D"
            && d.compensation_with_move
            && d.compensated_axial_blocks.is_none()
            && d.compensation_register
            && d.compensation_amount_word.is_none()
            && d.dwell_word == "P"
            && d.dwell_resolution_s == 0.001
            && d.cycle_dwell_unit == "ms"
            && opt_eq(d.peck_reentry_mm, self.peck_return_mm)
            && opt_eq(d.chip_break_lift_mm, self.chip_break_return_mm)
            && opt_eq(d.oriented_edge_deg, self.fine_bore_edge_deg)
            && d.beam_s_max.is_none()
            && d.beam_effect == "spindle_cw"
            && d.beam_mark.is_none()
            && d.beam_power_moving.is_none()
            && d.beam_power_output.is_none()
            && d.beam_power_output_max.is_none()
            && d.beam_power_delay_s.is_none()
            && d.thread_taper_lead.is_none()
            && !d.x_diameter
            && d.thread_lead_word == "K"
            && d.height_control_word.is_none()
            && d.css_limit_word.is_none()
            && d.probing.as_deref() == expected_probing
            && opt_eq(
                d.probe_fast_feed_mm_min,
                self.inspection_plus_fast_feed_mm_min,
            )
            && d.probe_switching == self.inspection_plus_switching
            && d.rotary_words.is_none();
        require(
            dialect_ok,
            "reference dialect differs from declared FANUC/OEM subset",
        )?;

        // Offset memory A keeps one value per number for both H and D: a D
        // register must never be one of the H registers.
        let lengths: BTreeSet<u32> = m.tools.iter().map(|t| t.length_register).collect();
        require(
            !m.tools
                .iter()
                .any(|t| t.diameter_register.is_some_and(|r| lengths.contains(&r))),
            "D (cutter compensation) registers must differ from every H register (offset memory A shares them)",
        )?;

        let scale = if m.output_units == "inch" { 25.4 } else { 1. };
        let factor = 10_f64.powi(m.decimals as i32);
        for tool in &m.tools {
            let after_z = self.tip_z_after_change_mm(m, tool)?;
            if m.tool_change_position_mode == "z_home"
                && let Some(stated) = tool.position_after_mm
                && (stated[2] - after_z).abs() > 1e-9
            {
                let home_z = m.tool_change_home_z_mm.unwrap();
                return Err(format!(
                    "tool {:?}: position_after_mm states the tip at Z {} after M06, but tool_change_home_z_mm {} (work Z {}) less its gauge length {} is Z {}: correct the gauge length or the home Z, or leave position_after_mm out (z_home derives it)",
                    tool.tool,
                    stated[2],
                    home_z,
                    after_z + tool.gauge_length_mm,
                    tool.gauge_length_mm,
                    after_z
                ));
            }
            let mut values = Vec::with_capacity(5);
            if let Some(stated) = tool.position_after_mm {
                values.extend_from_slice(&stated);
            }
            values.push(after_z);
            values.push(tool.gauge_length_mm);
            for value in values {
                let rounded = (value / scale * factor).round() / factor * scale;
                if (rounded - value).abs() > 1e-9 {
                    return Err(
                        "tool table poses and gauge lengths must be representable at output precision"
                            .into(),
                    );
                }
            }
        }
        Ok(())
    }
}

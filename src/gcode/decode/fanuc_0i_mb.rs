//! Independent FANUC 0i-MB actual-word guard, ported from Fanuc0iMBDecoder.
//! Never imports the formatter. The common reader reconstructs all motions/cycles.
use super::*;

#[derive(Clone, Default)]
pub(super) struct FanucState {
    opened: bool,
    numbered: bool,
    end_seen: bool,
    /// M29 S read; the next block must be the G84/G74 it selects.
    rigid_armed: bool,
}

fn parse_unsigned_word(text: &str) -> Option<f64> {
    if text.is_empty() {
        return None;
    }
    let body = text.strip_prefix(['+', '-']).unwrap_or(text);
    if body.is_empty() {
        return None;
    }
    let ok = match body.split_once('.') {
        Some((int, frac)) => {
            (!int.is_empty() || !frac.is_empty())
                && int.bytes().all(|b| b.is_ascii_digit())
                && frac.bytes().all(|b| b.is_ascii_digit())
        }
        None => body.bytes().all(|b| b.is_ascii_digit()),
    };
    if ok { text.parse::<f64>().ok() } else { None }
}

impl Decoder {
    pub(super) fn fanuc_initialized(&self) -> Result<(), String> {
        if !self.fanuc.opened || !self.fanuc.numbered {
            return Err("FANUC percent/O framing is missing".into());
        }
        Ok(())
    }

    pub(super) fn read_fanuc(
        &mut self,
        f: &crate::gcode::fanuc_0i_mb::Fanuc0iMB,
        line: &str,
        context: Option<&Context>,
    ) -> Result<Vec<Event>, String> {
        if self.ended
            || line.len() > 1024
            || line
                .bytes()
                .any(|b| !(b == b'\t' || (0x20..=0x7e).contains(&b)))
        {
            return Err("invalid FANUC physical block/end".into());
        }
        let upper = line.trim().to_ascii_uppercase();
        let mut body = String::new();
        let mut comment = false;
        for ch in upper.chars() {
            match ch {
                '(' if !comment => {
                    comment = true;
                    body.push(' ');
                }
                ')' if comment => comment = false,
                '(' | ')' => return Err("unsupported FANUC comment/block syntax".into()),
                _ if !comment => body.push(ch),
                _ => (),
            }
        }
        if comment || body.contains(';') {
            return Err("unsupported FANUC comment/block syntax".into());
        }
        let body = body.trim();
        if body.is_empty() {
            return Ok(vec![]);
        }
        if body == "%" {
            if !self.fanuc.opened {
                self.fanuc.opened = true;
            } else if self.fanuc.end_seen {
                self.ended = true;
            } else {
                return Err("closing percent requires M30".into());
            }
            return Ok(vec![]);
        }
        if !self.fanuc.opened || self.fanuc.end_seen {
            return Err("invalid FANUC program framing".into());
        }
        if let Some(number) = body.strip_prefix('O')
            && (1..=4).contains(&number.len())
            && number.bytes().all(|b| b.is_ascii_digit())
        {
            if self.fanuc.numbered || number.parse::<u32>().ok() != Some(f.program_number) {
                return Err("unexpected O number".into());
            }
            self.fanuc.numbered = true;
            return Ok(vec![]);
        }
        if !self.fanuc.numbered {
            return Err("FANUC O number required".into());
        }

        let compact: String = body.chars().filter(|c| !c.is_whitespace()).collect();
        let bytes = compact.as_bytes();
        let mut idx = 0usize;
        let mut pieces: Vec<(char, &str, f64)> = Vec::new();
        while idx < bytes.len() {
            let address = bytes[idx] as char;
            if !address.is_ascii_uppercase() {
                return Err("unsupported FANUC words".into());
            }
            idx += 1;
            let start = idx;
            if idx < bytes.len() && matches!(bytes[idx], b'+' | b'-') {
                idx += 1;
            }
            let mut dots = 0usize;
            while idx < bytes.len() {
                let b = bytes[idx];
                if b.is_ascii_digit() {
                    idx += 1;
                } else if b == b'.' && dots == 0 {
                    dots += 1;
                    idx += 1;
                } else {
                    break;
                }
            }
            let text = &compact[start..idx];
            let Some(value) = parse_unsigned_word(text) else {
                return Err("unsupported FANUC words".into());
            };
            pieces.push((address, text, value));
        }

        let mut gs: Vec<f64> = Vec::new();
        let mut values: BTreeMap<char, f64> = BTreeMap::new();
        for &(address, _, value) in &pieces {
            if address == 'G' {
                gs.push(value);
            } else if values.insert(address, value).is_some() {
                return Err("duplicate/nonfinite FANUC words".into());
            }
        }
        if values.values().any(|v| !v.is_finite() || v.abs() > 1e9) {
            return Err("duplicate/nonfinite FANUC words".into());
        }

        let tapping = gs == [84.0] || gs == [74.0];
        if self.fanuc.rigid_armed && !tapping {
            // Appendix G: P/S 203 (position of M29 or S) and 204 (axis move
            // between the M29 block and G84/G74).
            return Err("M29 must be directly followed by its G84/G74 rigid tapping block".into());
        }
        // Without the premise, M29 is an ordinary (OEM-bound or undeclared) M code.
        if values.get(&'M') == Some(&29.0) && f.rigid_tapping_m29 {
            if !gs.is_empty() || values.len() != 2 || !values.contains_key(&'S') {
                return Err("write M29 S alone in the block before G84/G74".into());
            }
            if self.cycle_active || self.rpm <= 0. || values[&'S'] != self.rpm {
                return Err(
                    "M29 S must repeat the running spindle speed, outside a canned cycle".into(),
                );
            }
            self.fanuc.rigid_armed = true;
            return Ok(vec![]);
        }
        if tapping {
            if f.rigid_tapping_m29 && !self.fanuc.rigid_armed {
                return Err(
                    "rigid tapping under 5200#0 = 0 needs M29 S in the block before G84/G74".into(),
                );
            }
            self.fanuc.rigid_armed = false;
        }

        let precision = if self.machine.output_units == "mm" {
            3usize
        } else {
            4usize
        };
        let scale10 = 10_f64.powi(precision as i32);
        for &(word, text, value) in &pieces {
            if "XYZIJKFRQ".contains(word) {
                let Some((_, frac)) = text.split_once('.') else {
                    return Err("FANUC dimensional words need explicit decimals within IS-B/eight-digit range".into());
                };
                if frac.len() > precision || value.abs() * scale10 >= 1e8 {
                    return Err("FANUC dimensional words need explicit decimals within IS-B/eight-digit range".into());
                }
            }
        }

        if gs == [1.0, 43.0] || gs == [1.0, 49.0] {
            let activating = gs[1] == 43.0;
            let keys_ok = if activating {
                values.len() == 3
                    && values.contains_key(&'H')
                    && values.contains_key(&'Z')
                    && values.contains_key(&'F')
            } else {
                values.len() == 2 && values.contains_key(&'Z') && values.contains_key(&'F')
            };
            let (Some(active), Some(units)) = (self.active.as_ref(), self.units) else {
                return Err("invalid explicit length compensation block".into());
            };
            if !keys_ok {
                return Err("invalid explicit length compensation block".into());
            }
            let feed = values[&'F'];
            if self.rpm != 0.
                || self.coolant != Coolant::Off
                || feed <= 0.
                || feed * units > self.machine.max_feed_mm_min
            {
                return Err(
                    "compensation transition needs stopped spindle/coolant and valid feed".into(),
                );
            }
            self.validate_initialized()?;
            if self.offset != Some(self.machine.work_offset) {
                return Err("work offset required before length activation".into());
            }
            let expected = if activating {
                self.position[2]
            } else {
                self.position[2] + active.gauge_length_mm
            };
            if (values[&'Z'] * units - expected).abs() > 1e-9 {
                return Err("length compensation block would move the physical tip".into());
            }
            if activating {
                return Ok(vec![self.length(Some(values[&'H']))?]);
            }
            if self.length.is_none() {
                return Err("length cancellation without active offset".into());
            }
            return self.read_base("G49", context);
        }

        if gs.len() == 2 && gs[0] == 1.0 && [40.0, 41.0, 42.0].contains(&gs[1]) {
            // §14.4: cutter compensation start-up/cancel with its G01 XY move.
            return self.read_base(body, context);
        }
        if gs.len() > 1 {
            return Err("unsupported combined G functions".into());
        }
        let g = gs.first().copied();
        if g == Some(43.0) || (g == Some(49.0) && self.length.is_some()) {
            return Err(
                "bare G43/G49 can move the tool; explicit Z/F compensation block required".into(),
            );
        }
        if matches!(g, Some(20.0 | 21.0))
            && g != Some(if self.machine.output_units == "mm" {
                21.0
            } else {
                20.0
            })
        {
            return Err("file units differ from installed offset units".into());
        }
        if g == Some(52.0) {
            if values.len() != 3 || !['X', 'Y', 'Z'].iter().all(|a| values.get(a) == Some(&0.)) {
                return Err("only explicit all-axis local zero supported".into());
            }
            self.ready.insert("frame_reset".into());
            // B-63844EN, local coordinate system (printed pp. 79-89): G52 IP_
            // sets the local shift, G52 with zero cancels it; the block moves
            // no axis, its X/Y/Z words are the shift.
            self.hold_axes();
            return Ok(vec![]);
        }
        let tc_code = self.machine.dialect.code("tool_change")?;
        let tc_num: f64 = tc_code
            .strip_prefix('M')
            .and_then(|s| s.parse::<u32>().ok())
            .map(f64::from)
            .ok_or("invalid FANUC tool_change M code")?;
        if let Some(m_val) = values.get(&'M').copied()
            && (m_val == 0.0 || m_val == 1.0 || m_val == tc_num)
        {
            if self.rpm != 0. || self.coolant != Coolant::Off {
                return Err("stop spindle/coolant before stop/ATC".into());
            }
            if m_val == tc_num && self.length.is_some() {
                return Err("cancel length explicitly before ATC".into());
            }
            if m_val == 1.0 && !f.optional_stop_enabled {
                return Err("optional stop disabled".into());
            }
        }
        if values.get(&'S').is_some_and(|v| v.fract() != 0.) {
            return Err("RPM must be integral".into());
        }
        let result = self.read_base(body, context)?;
        if values.get(&'M') == Some(&30.0) {
            self.fanuc.end_seen = true;
            self.ended = false;
        }
        Ok(result)
    }
}

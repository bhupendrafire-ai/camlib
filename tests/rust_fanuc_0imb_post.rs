//! Golden program authored by the Python FANUC 0i-MB post, kept equal by its parity test.
use camlib::gcode::{Machine, controller::Controller, decode::Decoder};
use serde_json::Value;
use std::{collections::BTreeSet, sync::atomic::AtomicBool};

const INPUT: &str = include_str!("../fixtures/posts/rust/fanuc-0imb-program.json");
const NC: &str = include_str!("../fixtures/posts/rust/fanuc-0imb-program.nc");

#[test]
fn python_fanuc_fixture_is_byte_identical() {
    let text = camlib::gcode::post_program(INPUT, &AtomicBool::new(false)).unwrap();
    let result: Value = serde_json::from_str(&text).unwrap();
    assert_eq!(result["program"], NC);
    assert_eq!(result["lines"], NC.lines().count());
    assert_eq!(result["motions"], 1);
}

fn machine() -> Machine {
    let input: Value = serde_json::from_str(INPUT).unwrap();
    serde_json::from_value(input["machine"].clone()).unwrap()
}

fn decoder_for(m: &Machine) -> Decoder {
    Decoder::new(m, [5., 0., 3.], BTreeSet::new()).unwrap()
}

fn initialized_for(m: &Machine) -> Decoder {
    let mut d = decoder_for(m);
    for line in NC.lines().take(17) {
        d.read_line(line, None).unwrap();
    }
    d.validate_initialized().unwrap();
    d
}

#[test]
fn independent_decoder_rejects_tampered_words_framing_and_length_blocks() {
    let m = machine();
    for (line, message) in [
        ("G0 X10. Z3.", "undeclared"),
        ("G1 X10 Z3. F1200.", "explicit decimals"),
        ("G1 X10.0001 Z3. F1200.", "explicit decimals"),
        ("G1 X100000. Z3. F1200.", "explicit decimals"),
        ("G52 X1. Y0. Z0.", "local zero"),
        ("G20", "installed offset units"),
        ("G43 H7", "bare G43/G49"),
        ("G49", "bare G43/G49"),
        ("G1 G43 H7 Z4. F3000.", "physical tip"),
        ("G1 G49 Z3. F3000.", "physical tip"),
        ("G1 G17 X10. F1200.", "combined G"),
        ("M1", "optional stop"),
        ("M3 S100.5", "integral"),
        ("%", "requires M30"),
        ("O1000", "unexpected O"),
        ("G1 X10. ; comment", "comment/block syntax"),
        ("(nested (comment))", "comment/block syntax"),
    ] {
        let error = initialized_for(&m).read_line(line, None).unwrap_err();
        assert!(error.contains(message), "{line}: {error}");
    }

    // Omitting any header line breaks initialization or parsing.
    for omitted in [
        "%",
        "O1000",
        "G21",
        "G90",
        "G17",
        "G94",
        "G40",
        "G49",
        "G80",
        "G52 X0. Y0. Z0.",
        "G61",
        "M5",
        "M9",
    ] {
        let mut d = decoder_for(&m);
        let result = NC
            .lines()
            .take(13)
            .filter(|l| *l != omitted)
            .try_for_each(|l| d.read_line(l, None).map(|_| ()));
        assert!(
            result.is_err() || d.validate_initialized().is_err(),
            "{omitted}"
        );
    }

    // Explicit G1 G49 must precede ATC and closing % must follow M30.
    let mut d = initialized_for(&m);
    assert!(
        d.read_line("M6", None)
            .unwrap_err()
            .contains("cancel length explicitly before ATC")
    );
    d.read_line("G1 G49 Z63. F3000.", None).unwrap();
    d.read_line("M30", None).unwrap();
    assert!(!d.ended);
    assert!(d.read_line("G21", None).unwrap_err().contains("framing"));
    d.read_line("%", None).unwrap();
    assert!(d.ended);
    assert!(d.read_line("%", None).is_err());
}

#[test]
fn independent_decoder_enforces_m29_rigid_tapping_protocol() {
    let mut m_m29 = machine();
    if let Some(Controller::Fanuc0iMB(f)) = &mut m_m29.controller {
        f.rigid_tapping_m29 = true;
    }
    m_m29.dialect.commands.extend([
        camlib::gcode::Command {
            effect: "tap_cycle".into(),
            code: "G84".into(),
        },
        camlib::gcode::Command {
            effect: "tap_cycle_left".into(),
            code: "G74".into(),
        },
    ]);
    m_m29.validate().unwrap();

    let arm = |m: &Machine| {
        let mut d = initialized_for(m);
        d.read_line("M3 S600", None).unwrap();
        d
    };
    // G84 without M29 S refused under 5200#0 = 0.
    assert!(
        arm(&m_m29)
            .read_line("G84 X5. Y0. Z-5. R3. F600.", None)
            .unwrap_err()
            .contains("needs M29 S in the block before G84/G74")
    );
    // M29 S with wrong speed refused.
    assert!(
        arm(&m_m29)
            .read_line("M29 S601", None)
            .unwrap_err()
            .contains("M29 S must repeat the running spindle speed")
    );
    // M29 without S or mixed with G code refused.
    assert!(
        arm(&m_m29)
            .read_line("M29", None)
            .unwrap_err()
            .contains("write M29 S alone")
    );
    // Intervening block between M29 S and G84 refused (Appendix G P/S 203/204).
    let mut d = arm(&m_m29);
    d.read_line("M29 S600", None).unwrap();
    assert!(
        d.read_line("G1 Z3. F3000.", None)
            .unwrap_err()
            .contains("M29 must be directly followed by its G84/G74")
    );
    // Valid M29 S600 immediately before G84 decodes cleanly.
    let mut d = arm(&m_m29);
    let ctx = camlib::gcode::decode::Context {
        id: 1,
        operation: "tap".into(),
        kind: camlib::motion::MoveKind::Tap,
    };
    d.read_line("M29 S600", Some(&ctx)).unwrap();
    let events = d
        .read_line("G84 X5. Y0. Z-5. R3. F600.", Some(&ctx))
        .unwrap();
    assert_eq!(events.len(), 1);
    d.read_line("G80", Some(&ctx)).unwrap();

    // Under rigid_tapping = true (5200#0 = 1), stray M29 is refused.
    let mut m_direct = machine();
    if let Some(Controller::Fanuc0iMB(f)) = &mut m_direct.controller {
        f.rigid_tapping = true;
    }
    m_direct.dialect.commands.extend([
        camlib::gcode::Command {
            effect: "tap_cycle".into(),
            code: "G84".into(),
        },
        camlib::gcode::Command {
            effect: "tap_cycle_left".into(),
            code: "G74".into(),
        },
    ]);
    m_direct.validate().unwrap();
    assert!(
        arm(&m_direct)
            .read_line("M29 S600", None)
            .unwrap_err()
            .contains("undeclared")
    );
}

#[test]
fn machine_contract_refuses_invalid_fanuc_premises() {
    let cancel = AtomicBool::new(false);
    let check_err = |mutate: &dyn Fn(&mut Value), expected: &str| {
        let mut input: Value = serde_json::from_str(INPUT).unwrap();
        mutate(&mut input);
        let err = camlib::gcode::post_program(&input.to_string(), &cancel).unwrap_err();
        assert!(err.contains(expected), "expected {expected:?}, got {err:?}");
    };

    check_err(
        &|v| v["machine"]["controller"]["name"] = "unknown".into(),
        "unknown variant",
    );
    check_err(
        &|v| {
            v["machine"]["controller"]["rigid_tapping"] = true.into();
            v["machine"]["controller"]["rigid_tapping_m29"] = true.into();
        },
        "one rigid tapping premise",
    );
    check_err(
        &|v| v["machine"]["controller"]["program_number"] = 8000.into(),
        "1..7999",
    );
    check_err(
        &|v| v["machine"]["controller"]["g92_shift_mm"] = serde_json::json!([1.0, 0.0, 0.0]),
        "zero G92",
    );
    check_err(
        &|v| v["machine"]["controller"]["startup_units"] = "inch".into(),
        "startup/output units must agree",
    );
    check_err(
        &|v| v["machine"]["tools"][0]["diameter_register"] = 7.into(),
        "offset memory A shares them",
    );
    check_err(
        &|v| v["machine"]["tools"][0]["gauge_length_mm"] = 60.0001.into(),
        "representable at output precision",
    );
    check_err(
        &|v| {
            v["machine"]["dialect"]["commands"]
                .as_array_mut()
                .unwrap()
                .push(serde_json::json!({"effect": "dwell", "code": "G4"}));
        },
        "reference dialect differs",
    );
    check_err(
        &|v| {
            for pair in v["machine"]["controller"]["oem_m_codes"]
                .as_array_mut()
                .unwrap()
            {
                if pair[0] == "tool_change" {
                    pair[1] = "M30".into();
                }
            }
        },
        "unreserved M codes",
    );
    check_err(
        &|v| {
            v["machine"]["controller"]["rigid_tapping_m29"] = true.into();
            for pair in v["machine"]["controller"]["oem_m_codes"]
                .as_array_mut()
                .unwrap()
            {
                if pair[0] == "coolant_off" {
                    pair[1] = "M29".into();
                }
            }
        },
        "M29 selects rigid tapping",
    );
}

#[test]
fn fanuc_job_replays_and_applies_the_gate() {
    let source = include_str!("../fixtures/posts/rust/fanuc-0imb-drill.json");
    let result = camlib::post_job::run(source, &AtomicBool::new(false)).unwrap();
    let report: Value = serde_json::from_str(&result).unwrap();
    assert_eq!(report["released"], true);
    assert_eq!(
        report["program"],
        include_str!("../fixtures/posts/rust/fanuc-0imb-drill.nc")
    );
    assert_eq!(report["motions"], report["posting"]["checked_motions"]);

    let mut input: Value = serde_json::from_str(source).unwrap();
    input["accept"] = serde_json::json!([]);
    let result = camlib::post_job::run(&input.to_string(), &AtomicBool::new(false)).unwrap();
    let report: Value = serde_json::from_str(&result).unwrap();
    assert_eq!(report["released"], false);
    assert!(report["program"].is_null());
    assert_eq!(
        report["refused"]["statuses"],
        serde_json::json!(["unchecked_machine"])
    );
}

#[test]
fn controller_declaration_cannot_be_overridden_by_a_default_post_or_dialect() {
    let cancel = AtomicBool::new(false);
    let mut input: Value = serde_json::from_str(INPUT).unwrap();
    input["post"] = "default".into();
    assert!(
        camlib::gcode::post_program(&input.to_string(), &cancel)
            .unwrap_err()
            .contains("unknown field `post`")
    );
    let mut input: Value = serde_json::from_str(INPUT).unwrap();
    let default: Value =
        serde_json::from_str(include_str!("../fixtures/posts/rust/standalone-rest.json")).unwrap();
    input["machine"]["dialect"] = default["machine"]["dialect"].clone();
    assert!(
        camlib::gcode::post_program(&input.to_string(), &cancel)
            .unwrap_err()
            .contains("reference dialect differs")
    );
    let report: Value =
        serde_json::from_str(&camlib::gcode::post_program(INPUT, &cancel).unwrap()).unwrap();
    assert!(
        report["program"]
            .as_str()
            .unwrap()
            .starts_with("%\nO1000\n")
    );
    assert_eq!(
        report["definition"]["post_version"],
        camlib::gcode::post::FANUC_0I_MB_VERSION
    );
    assert_eq!(
        report["definition"]["decoder_version"],
        camlib::gcode::decode::FANUC_0I_MB_VERSION
    );
}

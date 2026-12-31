use std::{
    collections::BTreeMap,
    process::{Command, Output},
};

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_physics-lab"))
        .args(args)
        .output()
        .unwrap()
}

fn csv(output: &Output) -> BTreeMap<String, String> {
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    let text = String::from_utf8(output.stdout.clone()).unwrap();
    let lines: Vec<_> = text.lines().collect();
    assert_eq!(
        lines.len(),
        2,
        "stdout must contain only a header and a summary"
    );
    let headers: Vec<_> = lines[0].split(',').collect();
    let values: Vec<_> = lines[1].split(',').collect();
    assert_eq!(headers.len(), values.len());
    headers
        .into_iter()
        .zip(values)
        .map(|(k, v)| (k.to_owned(), v.to_owned()))
        .collect()
}

#[test]
fn default_user_entry_runs_a_settled_stack_and_emits_parseable_csv() {
    let output = run(&[]);
    let summary = csv(&output);
    assert_eq!(summary["scene"], "stack");
    assert_eq!(summary["steps"], "600");
    assert_eq!(summary["bodies"], "6");
    assert_eq!(summary["unsupported_samples"], "0");
    assert!(summary["final_penetration"].parse::<f64>().unwrap() < 0.01);
    assert!(String::from_utf8_lossy(&output.stderr).contains("body 5: position="));
}

#[test]
fn both_broad_phases_have_identical_cli_physics_summaries() {
    let nxn = csv(&run(&["stack", "nxn", "pgs", "120", "3", "20"]));
    let sap = csv(&run(&["stack", "sap", "pgs", "120", "3", "20"]));
    for key in [
        "candidate_samples",
        "contact_samples",
        "max_detected_penetration",
        "final_penetration",
        "max_post_step_joint_error",
        "final_joint_error",
        "unsupported_samples",
    ] {
        assert_eq!(nxn[key], sap[key], "{key}");
    }
}

#[test]
fn free_flight_and_chain_are_available_through_actual_binary() {
    let summary = csv(&run(&["chain", "nxn", "free", "10", "20", "0"]));
    assert_eq!(summary["joints"], "20");
    assert_eq!(summary["bodies"], "21");
    assert_eq!(summary["iterations"], "0");
    assert!(summary["final_joint_error"].parse::<f64>().unwrap() > 0.);
}

#[test]
fn invalid_arguments_fail_cleanly_and_help_is_available() {
    let help = run(&["--help"]);
    assert!(help.status.success());
    assert!(String::from_utf8_lossy(&help.stdout).contains("Fixed timestep"));
    for args in [
        vec!["unknown"],
        vec!["stack", "tree"],
        vec!["stack", "sap", "xpbd"],
        vec!["stack", "sap", "pgs", "0"],
        vec!["stack", "sap", "pgs", "-1"],
        vec!["chain", "sap", "pgs", "10", "2", "0"],
        vec!["stack", "sap", "pgs", "1", "1", "1", "extra"],
    ] {
        let output = run(&args);
        assert_eq!(output.status.code(), Some(2), "{args:?}");
        assert!(String::from_utf8_lossy(&output.stderr).contains("error:"));
        assert!(!String::from_utf8_lossy(&output.stderr).contains("panicked"));
    }
}

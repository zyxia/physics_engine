use std::{
    collections::BTreeMap,
    process::{Command, Output},
};

fn run(args: &[&str]) -> Output {
    Command::new(env!("CARGO_BIN_EXE_triangle-sdf-demo"))
        .args(args)
        .output()
        .unwrap()
}
fn fields(output: Output) -> BTreeMap<String, String> {
    assert!(
        output.status.success(),
        "{}",
        String::from_utf8_lossy(&output.stderr)
    );
    String::from_utf8(output.stdout)
        .unwrap()
        .lines()
        .filter_map(|line| {
            line.split_once('=')
                .map(|(key, value)| (key.into(), value.into()))
        })
        .collect()
}
fn number(values: &BTreeMap<String, String>, key: &str) -> f64 {
    values[key].parse::<f64>().unwrap()
}

#[test]
fn default_trace_contains_only_the_seed_and_accepted_steps() {
    let output = run(&["--headless"]);
    let text = std::str::from_utf8(&output.stdout).unwrap();
    for removed in ["exact", "objective_error", "position_error"] {
        assert!(!text.contains(removed));
    }
    let count = text
        .lines()
        .skip_while(|line| !line.starts_with("k phi "))
        .skip(1)
        .count();
    let result = fields(output);
    assert_eq!(count, result["iterations"].parse::<usize>().unwrap() + 1);
    assert!(count > 2);
    assert!(number(&result, "initial_phi") > 0.);
    assert!((number(&result, "final_phi") + 0.45).abs() < 1e-12);
    assert!(number(&result, "final_residual") <= 1e-9);
    assert_eq!(result["status"], "Converged");
    assert_eq!(result["verdict"], "overlap");
}

#[test]
fn limited_runs_report_only_what_has_been_observed() {
    for k in ["0", "1", "2"] {
        let result = fields(run(&["--headless", "--iterations", k]));
        assert_eq!(result["iterations"], k);
        assert_eq!(result["status"], "IterationLimit");
        assert!(number(&result, "final_phi") > 0.);
        assert_eq!(result["verdict"], "unresolved");
    }
    let entered = fields(run(&["--headless", "--iterations", "3"]));
    assert_eq!(entered["status"], "IterationLimit");
    assert!(number(&entered, "final_phi") < 0.);
    assert_eq!(entered["verdict"], "overlap");
}

#[test]
fn sphere_parameters_and_center_singularity_are_visible_through_cli() {
    let tangent = fields(run(&[
        "--headless",
        "--center",
        "0.35",
        "0.8",
        "0.15",
        "--radius",
        "0.8",
    ]));
    assert!(number(&tangent, "final_phi").abs() < 1e-12);
    assert_eq!(tangent["verdict"], "near tangent");
    let separated = fields(run(&["--headless", "--scene", "separated"]));
    assert!((number(&separated, "final_phi") - 0.4).abs() < 1e-12);
    assert_eq!(separated["verdict"], "separated");
    let center = fields(run(&["--headless", "--scene", "center"]));
    assert_eq!(center["status"], "CenterSingularity");
    assert_eq!(center["normal"], "None");
    assert_eq!(center["sphere_point"], "None");
    assert!((number(&center, "final_phi") + 0.8).abs() < 1e-12);
}

#[test]
fn help_and_invalid_headless_arguments_never_open_a_window() {
    assert!(run(&["--help"]).status.success());
    for args in [
        vec!["--headless", "--scene", "bad"],
        vec!["--headless", "--radius", "-1"],
        vec!["--headless", "--center", "NaN", "0", "0"],
        vec!["--headless", "--seed", "4"],
        vec!["--headless", "--initial-step", "0"],
        vec!["--headless", "--iterations", "10001"],
        vec!["--headless", "--capture", "not-created.png"],
    ] {
        let output = run(&args);
        assert!(!output.status.success(), "{args:?}");
        assert!(!String::from_utf8_lossy(&output.stderr).contains("panicked"));
    }
}

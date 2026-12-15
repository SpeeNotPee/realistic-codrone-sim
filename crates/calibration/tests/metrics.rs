//! metric tests: the five spec targets computed from paired real and
//! simulated values, and what happens without data.

use calibration::metrics::{
    LandingSample, METRIC_IDS, battery_voltage, hover_height, move_landing, rmse, step_velocity,
    turn_yaw,
};

#[test]
fn rmse_of_pairs_is_the_root_mean_square_difference() {
    let pairs = [[0.0, 1.0, 1.3], [0.1, 2.0, 1.6], [0.2, 0.0, 0.0]];
    let r = rmse(&pairs).unwrap();
    assert!((r - ((0.09 + 0.16) / 3.0f64).sqrt()).abs() < 1e-12);
    assert_eq!(rmse(&[]), None);
}

#[test]
fn velocity_metric_passes_under_a_tenth_of_a_metre_per_second() {
    let pairs: Vec<[f64; 3]> = (0..50).map(|i| [i as f64, 0.5, 0.55]).collect();
    let m = step_velocity(&pairs, 4);
    assert_eq!(m.id, "step_velocity_rmse");
    assert_eq!(m.unit, "m/s");
    assert!((m.value.unwrap() - 0.05).abs() < 1e-12);
    assert_eq!(m.pass, Some(true));
    assert_eq!(m.segments, 4);
    let pairs: Vec<[f64; 3]> = (0..50).map(|i| [i as f64, 0.5, 0.65]).collect();
    assert_eq!(step_velocity(&pairs, 4).pass, Some(false));
}

#[test]
fn height_is_reported_in_cm_and_yaw_and_battery_in_their_units() {
    let h: Vec<[f64; 3]> = (0..10).map(|i| [i as f64, 0.75, 0.77]).collect();
    let m = hover_height(&h, 1);
    assert_eq!(m.unit, "cm");
    assert!((m.value.unwrap() - 2.0).abs() < 1e-9);
    assert_eq!(m.pass, Some(true));
    let y: Vec<[f64; 3]> = (0..10).map(|i| [i as f64, 90.0, 96.0]).collect();
    let m = turn_yaw(&y, 2);
    assert_eq!(
        (m.unit.as_str(), m.value, m.pass),
        ("deg", Some(6.0), Some(false))
    );
    let b: Vec<[f64; 3]> = (0..10).map(|i| [i as f64, 3.80, 3.83]).collect();
    let m = battery_voltage(&b, 3);
    assert_eq!(m.unit, "V");
    assert!((m.value.unwrap() - 0.03).abs() < 1e-9);
    assert!(m.note.contains("ocv"), "{}", m.note);
}

#[test]
fn metrics_without_data_are_missing_not_failed() {
    let m = step_velocity(&[], 0);
    assert_eq!((m.value, m.pass, m.segments), (None, None, 0));
    let m = move_landing(&[]);
    assert_eq!((m.value, m.pass), (None, None));
}

fn landing(direction: &str, measured: [f64; 2], simulated: [f64; 2]) -> LandingSample {
    LandingSample {
        segment: direction.to_string(),
        direction: direction.into(),
        measured,
        simulated,
    }
}

#[test]
fn move_landing_compares_medians_per_direction_and_reports_the_worst() {
    // forward: measured median 1.00, sim median 1.03 -> 3 cm
    // left: measured median 0.98 (y), sim median 1.04 -> 6 cm
    let samples = vec![
        landing("forward", [0.95, 0.0], [1.03, 0.0]),
        landing("forward", [1.00, 0.01], [1.03, 0.0]),
        landing("forward", [1.10, -0.01], [1.03, 0.0]),
        landing("left", [0.0, 0.98], [0.0, 1.04]),
        landing("left", [0.02, 0.97], [0.0, 1.04]),
        landing("left", [-0.02, 1.20], [0.0, 1.04]),
    ];
    let m = move_landing(&samples);
    assert_eq!(m.unit, "cm");
    assert!((m.value.unwrap() - 6.0).abs() < 1e-6, "{:?}", m.value);
    assert_eq!(m.pass, Some(false));
    assert_eq!(m.segments, 6);
    assert!(m.note.contains("left"), "{}", m.note);
}

#[test]
fn metric_ids_are_the_five_spec_targets_in_order() {
    assert_eq!(
        METRIC_IDS,
        [
            "step_velocity_rmse",
            "hover_height_rmse",
            "turn_yaw_error",
            "battery_voltage_rmse",
            "move_landing_median"
        ]
    );
}

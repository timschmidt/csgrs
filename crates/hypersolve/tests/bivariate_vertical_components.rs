//! R06: vertical components are whole closed intervals, not empty point fibers.
#[path = "support/bivariate_vertical_components.rs"]
mod acceptance;
/// Check every closed first-coordinate boundary and each defining power from one through four.
#[test]
fn pure_vertical_components_keep_closed_bounds_and_powers() {
    acceptance::pure_vertical_components_keep_closed_bounds_and_powers();
}
/// Verify residual branch incidence at crossings with pure and repeated vertical components.
#[test]
fn vertical_crossings_split_regular_residual_branches() {
    acceptance::vertical_crossings_split_regular_residual_branches();
}
/// Check node, cusp, isolated contact and one-sided boundary attachments on whole vertical intervals.
#[test]
fn vertical_singular_and_boundary_contacts_retain_all_half_branches() {
    acceptance::vertical_singular_and_boundary_contacts_retain_all_half_branches();
}
/// Retain selected irrational abscissas and distinguish exact columns separated by two to the power minus eighty.
#[test]
fn selected_vertical_roots_keep_algebraic_coordinates_and_nearby_columns() {
    acceptance::selected_vertical_roots_keep_algebraic_coordinates_and_nearby_columns();
}
/// Require typed refusals for degree, coefficient, domain and budget limits, followed by successful reuse.
#[test]
fn vertical_limits_invalid_inputs_and_budget_retry_remain_explicit() {
    acceptance::vertical_limits_invalid_inputs_and_budget_retry_remain_explicit();
}

/// Reconstruct both selected vertical components in a child process and restrict their defining source.
#[test]
#[cfg(any(not(target_arch = "wasm32"), target_os = "wasi"))]
fn vertical_source_replays_and_restricts_in_a_fresh_process() {
    /// The exact libtest filter also identifies the only accepted harness prefix.
    const CASE: &str = "vertical_source_replays_and_restricts_in_a_fresh_process";
    use hyperreal::Real;
    use hypersolve::bivariate_topology::{BivariateCurveDomain, decompose_bivariate_curve};
    use hypersolve::{BivariatePolynomial, bivariate_arithmetic::bivariate_multiply};
    /// Printed by the child only after reconstructing and restricting the replayed equation.
    const REPLAYED: &str =
        "replayed vertical source with two components, one restricted component and an empty trim";
    if let Some(path) = std::env::var_os("CSGRS_R06_ARCHIVE_CHILD") {
        let data = std::fs::read_to_string(path).unwrap();
        let (coefficients, first, second): (Vec<Vec<Real>>, [Real; 2], [Real; 2]) =
            serde_json::from_str(&data).unwrap();
        let equation = BivariatePolynomial::new(coefficients);
        let domain = BivariateCurveDomain { first, second };
        let topology = decompose_bivariate_curve(&equation, &domain, Default::default()).unwrap();
        assert_eq!(topology.equation(), &equation);
        assert_eq!(topology.vertical_components().len(), 2);
        assert!(
            topology
                .vertical_components()
                .iter()
                .all(|v| v.defining_exponent() == 2)
        );
        assert_eq!(
            topology
                .rational_fiber(&Real::zero(), Default::default())
                .unwrap()
                .roots()
                .len(),
            2
        );
        let mut trim = domain.clone();
        trim.first = [1.into(), 2.into()];
        assert_eq!(
            decompose_bivariate_curve(&equation, &trim, Default::default())
                .unwrap()
                .vertical_components()
                .len(),
            1
        );
        trim.first = [3.into(), 4.into()];
        assert!(
            decompose_bivariate_curve(&equation, &trim, Default::default())
                .unwrap()
                .is_empty()
        );
        println!("{REPLAYED}");
        return;
    }
    let axis = BivariatePolynomial::new(vec![vec![(-2).into()], vec![], vec![1.into()]]);
    let circle = BivariatePolynomial::new(vec![
        vec![(-3).into(), 0.into(), 1.into()],
        vec![],
        vec![1.into()],
    ]);
    let equation = bivariate_multiply(&bivariate_multiply(&axis, &axis), &circle);
    let domain = BivariateCurveDomain {
        first: [(-2).into(), 2.into()],
        second: [(-2).into(), 2.into()],
    };
    let path = std::env::temp_dir().join(format!(
        "hypersolve-r06-{}-{}.json",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    std::fs::write(
        &path,
        serde_json::to_string(&(equation.coefficients, domain.first, domain.second)).unwrap(),
    )
    .unwrap();
    let child = std::process::Command::new(replay_binary::path().unwrap())
        .args(["--exact", CASE, "--nocapture"])
        .env("CSGRS_R06_ARCHIVE_CHILD", &path)
        .output();
    std::fs::remove_file(path).unwrap();
    let child = child.unwrap();
    let stdout = String::from_utf8_lossy(&child.stdout);
    assert!(
        child.status.success() && replay_record::unique(&stdout, CASE, REPLAYED) == Some(REPLAYED),
        "expected one successful vertical source replay\n{stdout}\n{}",
        String::from_utf8_lossy(&child.stderr)
    );
}

/// Preserve signed rational scale and multiplicity while rejecting unsupported irrational bounds and coefficients.
#[test]
fn content_scalars_and_unsupported_algebraic_bounds_remain_explicit() {
    acceptance::content_scalars_and_unsupported_algebraic_bounds_remain_explicit();
}

#[cfg(any(not(target_arch = "wasm32"), target_os = "wasi"))]
#[path = "support/replay_binary.rs"]
/// Select the test child that receives the serialized source and parameter bounds.
mod replay_binary;

#[cfg(any(not(target_arch = "wasm32"), target_os = "wasi"))]
#[path = "support/replay_record.rs"]
mod replay_record;

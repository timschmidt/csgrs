//! Exact filled-set expectations and native-process checks for ordinary SVG ingress.

use hypercurve::{Curve2, CurvePath2, CurveRegion2, FillRule, Point2, Real};

#[cfg(not(target_arch = "wasm32"))]
#[path = "child.rs"]
pub(super) mod child;

/// Assemble the four directed line supports of an independently specified rectangle.
pub(super) fn expected_rectangle([x0, y0, x1, y1]: [Real; 4]) -> CurveRegion2 {
    let points = [
        Point2::new(x0.clone(), y0.clone()),
        Point2::new(x1.clone(), y0),
        Point2::new(x1, y1.clone()),
        Point2::new(x0, y1),
    ];
    let boundary = CurvePath2::try_new(
        (0..4)
            .map(|i| {
                Curve2::try_line(points[i].clone().into(), points[(i + 1) % 4].clone().into())
                    .unwrap()
            })
            .collect(),
    )
    .unwrap();
    CurveRegion2::try_from_boundary_paths(&[boundary], FillRule::NonZero).unwrap()
}

/// Identify a completed receiver by its input variable and optional transform fixture index.
pub(super) fn receipt(input: &str, index: Option<usize>) -> String {
    match index {
        Some(index) => format!("verified SVG input {input} case {index}"),
        None => format!("verified SVG input {input}"),
    }
}

/// Run one exact libtest case with the exported document. Require the receiver’s
/// confirmation after both policy passes as well as one successful test result.
#[cfg(not(target_arch = "wasm32"))]
pub(super) fn replay(test: &str, input: &str, document: &str, case: Option<(&str, usize)>) {
    let mut command = child::command(test);
    command.env(input, document);
    if let Some((key, index)) = case {
        command.env(key, index.to_string());
    }
    let expected = receipt(input, case.map(|(_, index)| index));
    let stdout = child::require(command.output().unwrap(), &expected);
    assert!(
        stdout
            .lines()
            .any(|line| line.starts_with("test result: ok. 1 passed; 0 failed; 0 ignored;")),
        "{stdout}"
    );
    for line in stdout.lines() {
        println!("fresh {input} replay: {line}");
    }
}

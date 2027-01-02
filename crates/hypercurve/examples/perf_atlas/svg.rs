//! SVG workloads with exact decimal input, native geometry import and finite display export.
use super::{counted, guarded, prebuilt};
use hypercurve::{
    SvgOptions, export_svg_document_with_options, import_svg_document, parse_svg_path_data,
};
use perf_atlas::{Atlas, Rng, Shaped, powers_of_two};
use std::f64::consts::PI;
use std::fmt::Write as _;

/// Start at the origin and append `n` drawing commands along a zigzag.
/// Use lines, quadratics or cubics for L, Q or C and unit-radius arcs
/// otherwise. At zero digits, write the template coordinates unchanged.
/// A positive width truncates or randomly extends their fractional parts,
/// so it can change the path. The initial move, radii and flags stay fixed.
fn path_data(kind: char, n: usize, digits: u32, rng: &mut Rng) -> String {
    let mut number = |value: f64| -> String {
        if digits == 0 {
            format!("{value}")
        } else {
            let abs = value.abs();
            // All template controls are multiples of a quarter. Keep the sign
            // and as much of that fractional prefix as the requested width permits.
            let hundredths = format!("{:02}", (abs.fract() * 100.0) as u8);
            let mut mantissa: String = hundredths
                .trim_end_matches('0')
                .chars()
                .take(digits as usize)
                .collect();
            for _ in mantissa.len()..digits as usize {
                mantissa.push(char::from(b'0' + rng.below(10) as u8));
            }
            let sign = if value.is_sign_negative() { "-" } else { "" };
            format!("{sign}{}.{mantissa}", abs as i64)
        }
    };
    let mut d = String::from("M0 0");
    for i in 0..n {
        let x = i as f64 + 1.0;
        let y = if i % 2 == 0 { 1.0 } else { 0.0 };
        let _ = match kind {
            'L' => write!(d, " L{} {}", number(x), number(y)),
            'Q' => write!(
                d,
                " Q{} {} {} {}",
                number(x - 0.5),
                number(2.0 * y - 0.5),
                number(x),
                number(y)
            ),
            'C' => write!(
                d,
                " C{} {} {} {} {} {}",
                number(x - 0.75),
                number(y + 1.0),
                number(x - 0.25),
                number(y - 1.0),
                number(x),
                number(y)
            ),
            _ => write!(d, " A1 1 0 0 1 {} {}", number(x), number(y)),
        };
    }
    d
}

/// Join `n` equally spaced samples of a circle of radius R = 1,000,000,
/// rounded to integer coordinates. The atlas uses at least four samples.
/// L draws chords and C uses rounded tangent controls. A requests arcs
/// of radius R and B requests radius 2R. Both emit SVG A commands.
/// Rounding can give successive arcs different centers. The final drawing
/// command returns to the first vertex before the explicit close.
fn closed_document(kind: char, n: usize) -> String {
    let r = 1_000_000.0;
    let vertex = |i: usize| {
        let theta = 2.0 * PI * i as f64 / n as f64;
        ((r * theta.cos()).round(), (r * theta.sin()).round())
    };
    let (x0, y0) = vertex(0);
    let mut d = format!("M{x0} {y0}");
    let h = 4.0 / 3.0 * (PI / n as f64 / 2.0).tan() * r;
    for i in 1..=n {
        let (x, y) = vertex(i % n);
        let _ = match kind {
            'L' => write!(d, " L{x} {y}"),
            'C' => {
                let ta = 2.0 * PI * (i - 1) as f64 / n as f64;
                let tb = 2.0 * PI * i as f64 / n as f64;
                write!(
                    d,
                    " C{} {} {} {} {x} {y}",
                    (r * ta.cos() - h * ta.sin()).round(),
                    (r * ta.sin() + h * ta.cos()).round(),
                    (r * tb.cos() + h * tb.sin()).round(),
                    (r * tb.sin() - h * tb.cos()).round()
                )
            }
            'A' => write!(d, " A{r} {r} 0 0 1 {x} {y}"),
            _ => write!(d, " A{} {} 0 0 1 {x} {y}", 2.0 * r, 2.0 * r),
        };
    }
    d.push_str(" Z");
    format!(r#"<svg xmlns="http://www.w3.org/2000/svg"><path d="{d}"/></svg>"#)
}

/// Sweep drawing command counts separately from decimal input width.
/// Parsing counts subpaths. Guarded import counts boundary fragments
/// across all loops and requires a certified result. Export imports its
/// fixture outside the timed call and counts UTF-8 bytes including both
/// replay metadata and display geometry. A failed setup remains an error.
/// The arc export sweep stops at 64 commands to limit setup work.
pub(super) fn register(atlas: &mut Atlas, segments: &[f64]) {
    atlas.operation(
        "svg",
        "parse_svg_path_data by commands",
        "path commands",
        "Parse SVG path data of n commands into exact native subpaths (decimal coordinates become exact rationals).",
    );
    for (kind, command) in [
        ("L (lines)", 'L'),
        ("Q (quadratics)", 'Q'),
        ("C (cubics)", 'C'),
        ("A (arcs)", 'A'),
    ] {
        atlas.sweep(
            kind,
            segments,
            |n, rng| path_data(command, n as usize, 0, rng),
            |d| counted(parse_svg_path_data(d).map_err(Into::into).map(|s| s.len())),
        );
    }
    atlas.fuzz(
        "random commands and digits",
        &powers_of_two(2, 8),
        |n, rng| {
            let command = ['L', 'Q', 'C', 'A'][rng.below(4) as usize];
            let digits = rng.below(24) as u32;
            path_data(command, n as usize, digits, rng)
        },
        |d| counted(parse_svg_path_data(d).map_err(Into::into).map(|s| s.len())),
    );

    atlas.operation(
        "svg",
        "parse_svg_path_data by digits",
        "decimal digits per coordinate",
        "Parse 16 path commands whose coordinates carry growing numbers of decimal fraction digits.",
    );
    for (kind, command) in [("L (lines)", 'L'), ("C (cubics)", 'C')] {
        atlas.sweep(
            kind,
            &powers_of_two(0, 8),
            |digits, rng| path_data(command, 16, digits as u32, rng),
            |d| counted(parse_svg_path_data(d).map_err(Into::into).map(|s| s.len())),
        );
    }

    /// Drawing commands and radii used to close the four imported filled paths.
    const SVG_LOOPS: [(&str, char); 4] = [
        ("polygon (L)", 'L'),
        ("cubic loop (C)", 'C'),
        ("arc polygon, radius 2R (A)", 'B'),
        ("near-co-circular arcs, radius R (A)", 'A'),
    ];
    atlas.operation(
        "svg",
        "import_svg_document",
        "path commands",
        "Import a filled SVG document with one closed path of n commands, including exact arrangement into a CurveRegion2.",
    );
    for (kind, command) in SVG_LOOPS {
        atlas.sweep(
            kind,
            segments,
            |n, _| closed_document(command, n as usize),
            |doc| {
                let geometry = guarded(|| import_svg_document(doc));
                Shaped::new(geometry, |g| {
                    g.as_ref().ok().map(|g| perf_atlas::Shape {
                        nodes: g
                            .region()
                            .boundary_loops()
                            .iter()
                            .map(|l| l.len() as u64)
                            .sum(),
                        ..perf_atlas::Shape::default()
                    })
                })
            },
        );
    }

    atlas.operation(
        "svg",
        "export_svg_document",
        "path commands",
        "Export a prebuilt imported region with native replay metadata and a finite display path. Display tolerance is 100 units for a nominal radius of one million. The measured output count is its UTF-8 byte length.",
    );
    // Cap the arc fixture size separately because setup includes region import.
    let arc_segments = powers_of_two(2, 6);
    for (kind, command) in SVG_LOOPS {
        atlas.sweep(
            kind,
            if matches!(command, 'A' | 'B') {
                &arc_segments
            } else {
                segments
            },
            |n, _| import_svg_document(&closed_document(command, n as usize)).map_err(Into::into),
            |geometry| {
                let options = SvgOptions {
                    curve_tolerance: 100.0,
                    ..SvgOptions::default()
                };
                export_svg_document_with_options(prebuilt(geometry)?, options)
                    .map_err(Box::<dyn std::error::Error>::from)
                    .map(|s| s.len())
            },
        );
    }
}

/// Decimal fixture checks before parser normalization can hide a sign or width change.
#[cfg(test)]
mod tests {
    use super::*;

    /// Four chords form a diamond with both diagonals equal to two
    /// million. Replay the export as a filled region and compare sets.
    #[test]
    fn polygon_export_replays_the_filled_diamond() {
        let input = import_svg_document(&closed_document('L', 4)).unwrap();
        let options = SvgOptions {
            curve_tolerance: 100.0,
            ..SvgOptions::default()
        };
        let document = export_svg_document_with_options(&input, options).unwrap();
        assert!(document.contains("data-hypercurve-path="));
        let replay = import_svg_document(&document).unwrap();
        for geometry in [&input, &replay] {
            assert_eq!(
                geometry.region().filled_area().unwrap(),
                Some(hypercurve::Real::from(2_000_000_000_000_i64))
            );
        }
        let difference = input
            .region()
            .boolean_region(replay.region(), hypercurve::BooleanOp::Xor)
            .unwrap();
        assert!(difference.is_empty());
    }

    /// The second quadratic control has negative half-unit y before jittering.
    #[test]
    fn fractional_controls_keep_sign_prefix_and_decimal_width() {
        let data = path_data('Q', 2, 8, &mut Rng::new(17));
        let numbers: Vec<_> = data
            .split(" Q")
            .skip(1)
            .flat_map(str::split_whitespace)
            .collect();
        assert_eq!(numbers.len(), 8);
        assert!(numbers[0].starts_with("0.5"));
        assert!(numbers[5].starts_with("-0.5"));
        assert!(
            numbers
                .iter()
                .all(|n| n.split_once('.').unwrap().1.len() == 8)
        );
        assert_eq!(parse_svg_path_data(&data).unwrap().len(), 1);
    }
}

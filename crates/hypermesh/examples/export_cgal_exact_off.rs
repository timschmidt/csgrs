//! Export both operands of a competitive Boolean fixture as rational triangle
//! OFF files for the CGAL adapter. This writes input geometry only.

/// Canonical mesh generators and parsers for the supported fixture selectors.
#[path = "../competitive/support.rs"]
#[allow(dead_code)]
mod competitive_support;

use std::fmt::Write as _;
use std::path::{Path, PathBuf};

use competitive_support::{
    ExactMeshPair, THIN_DYADIC_DIVISIONS, WIDE_RATIONAL_DIVISIONS, clipped_voxel_torus_case,
    corpus, dense_coplanar_box_case, exact_mesh_pair, exact_yeahright_full_rotated_case,
    large_boolean_case, sparse_multishell_tetrahedra_case, thin_dyadic_overlapping_box_case,
    thin_dyadic_shift, wide_rational_overlapping_box_case, wide_rational_shift,
};
use hypermesh::{Real, TriangleMesh};

/// Append a signed, reduced numerator and positive denominator, including
/// `/1` for integers. A coordinate without a stored rational value violates
/// the fixture contract and stops the export before the mesh is written.
fn write_exact_scalar(value: &Real, output: &mut String) {
    let rational = value
        .exact_rational()
        .expect("the exact CGAL fixture coordinate must be rational");
    if rational.is_negative() {
        output.push('-');
    }
    write!(
        output,
        "{}/{}",
        rational.numerator(),
        rational.denominator()
    )
    .unwrap();
}

/// Emit xyz rows and zero-based oriented triangle indices in source order.
/// Format the complete mesh in memory before writing or replacing this file.
/// File-system errors terminate the command.
fn write_exact_triangle_mesh(path: &Path, mesh: &TriangleMesh) {
    let mut output = String::new();
    writeln!(
        output,
        "OFF\n{} {} 0",
        mesh.positions.len(),
        mesh.triangles.len()
    )
    .unwrap();
    for point in mesh.positions.iter() {
        for (axis, coordinate) in [&point.x, &point.y, &point.z].into_iter().enumerate() {
            if axis != 0 {
                output.push(' ');
            }
            write_exact_scalar(coordinate, &mut output);
        }
        output.push('\n');
    }
    for triangle in mesh.triangles.iter() {
        writeln!(output, "3 {} {} {}", triangle.v0, triangle.v1, triangle.v2).unwrap();
    }
    std::fs::write(path, output)
        .unwrap_or_else(|error| panic!("failed to write {}: {error}", path.display()));
}

/// Materialize the requested operands and their filename stem. Parameterized
/// families include the parsed positive shift even between registered corpus
/// sizes. Ordinary fixtures use their generator's canonical name.
fn fixture_for_export(fixture: &str) -> (String, ExactMeshPair) {
    if let Some(shift) = wide_rational_shift(fixture) {
        return (
            format!("wide_rational_boxes_{shift}"),
            wide_rational_overlapping_box_case(WIDE_RATIONAL_DIVISIONS, shift),
        );
    }
    if let Some(shift) = thin_dyadic_shift(fixture) {
        return (
            format!("thin_dyadic_boxes_{shift}"),
            thin_dyadic_overlapping_box_case(THIN_DYADIC_DIVISIONS, shift),
        );
    }
    let case = if fixture == "yeahright_full_resolution_rotated_intersection" {
        exact_yeahright_full_rotated_case()
    } else {
        exact_mesh_pair(match fixture {
            "clipped_voxel_torus_33" => clipped_voxel_torus_case(33),
            "clipped_voxel_torus_65" => clipped_voxel_torus_case(65),
            "dense_coplanar_boxes_4" => dense_coplanar_box_case(4),
            "dense_coplanar_boxes_16" => dense_coplanar_box_case(16),
            "dense_coplanar_boxes_32" => dense_coplanar_box_case(32),
            "sparse_multishell_tetrahedra_64" => sparse_multishell_tetrahedra_case(64),
            "sparse_multishell_tetrahedra_512" => sparse_multishell_tetrahedra_case(512),
            "subdivided_overlapping_boxes_3072_each" => large_boolean_case(),
            _ => corpus()
                .into_iter()
                .find(|case| case.name == fixture)
                .unwrap_or_else(|| panic!("unknown competitive fixture {fixture}")),
        })
    };
    (case.name.to_owned(), case)
}

/// Write the left and right operands to the given directory and return their
/// paths in that order. A failure on the right can leave the completed left
/// operand in the directory.
fn export_fixture(fixture: &str, output_directory: &Path) -> [PathBuf; 2] {
    let (stem, case) = fixture_for_export(fixture);
    let left = output_directory.join(format!("{stem}-left.off"));
    let right = output_directory.join(format!("{stem}-right.off"));
    write_exact_triangle_mesh(&left, &case.left);
    write_exact_triangle_mesh(&right, &case.right);
    [left, right]
}

/// Accept a fixture and output directory. Print both paths after the pair
/// has been written successfully.
fn main() {
    let mut args = std::env::args().skip(1);
    let fixture = args
        .next()
        .expect("expected <competitive-fixture> <output-directory>");
    let output_directory = PathBuf::from(
        args.next()
            .expect("expected <competitive-fixture> <output-directory>"),
    );
    assert!(
        args.next().is_none(),
        "expected exactly one fixture and one output directory"
    );
    std::fs::create_dir_all(&output_directory)
        .unwrap_or_else(|error| panic!("failed to create {}: {error}", output_directory.display()));
    let [left, right] = export_fixture(&fixture, &output_directory);
    println!("{}\n{}", left.display(), right.display());
}

/// Regressions for fixture identity and exact rational OFF tokens.
#[cfg(test)]
mod tests {
    use super::*;

    /// Distinct supported shifts once overwrote each other's left and right
    /// files. A padded selector for a registered shift keeps its canonical stem.
    #[test]
    fn output_stems_distinguish_shifts_in_both_families() {
        let directory = tempfile::tempdir().unwrap();
        for family in ["wide_rational_boxes", "thin_dyadic_boxes"] {
            let mut saved = Vec::new();
            for (suffix, shift) in [("7", 7), ("8", 8), ("064", 64)] {
                let paths = export_fixture(&format!("{family}_{suffix}"), directory.path());
                for (path, side) in paths.into_iter().zip(["left", "right"]) {
                    assert_eq!(
                        path,
                        directory
                            .path()
                            .join(format!("{family}_{shift}-{side}.off"))
                    );
                    let contents = std::fs::read(&path).unwrap();
                    assert!(contents.starts_with(b"OFF\n1538 3072 0\n"));
                    saved.push((path, contents));
                }
            }
            for (path, contents) in saved {
                assert_eq!(std::fs::read(path).unwrap(), contents);
            }
        }
    }

    /// Preserve sign, reduction and integer denominators in the text consumed
    /// by the exact CGAL reader.
    #[test]
    fn signed_rationals_are_written_without_decimal_rounding() {
        let third = (Real::from(-2) / Real::from(6)).unwrap();
        for (value, expected) in [(third, "-1/3"), (Real::zero(), "0/1"), (Real::one(), "1/1")] {
            let mut output = String::new();
            write_exact_scalar(&value, &mut output);
            assert_eq!(output, expected);
        }
    }
}

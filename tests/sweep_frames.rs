//! Strict sweep frame transport.
//!
//! The sweep places each profile slice rigidly in the plane normal to the
//! path's chord bisector and transports frames by exact minimal rotations.
//! These tests check outcome categories, rational frame invariants and strict
//! Boolean composition. The helix uses a finite-coordinate placement oracle;
//! the rational fixture compares exact distances, normal projections and
//! transport-axis projections. Native edge/face checks do not prove embedding
//! or vertex-link manifoldness, and volume identities alone do not prove set
//! equality. Printed timings are diagnostics without performance thresholds.

use csgrs::errors::{ValidationError, ValidationErrorKind};
use csgrs::{GeometryCertainty, GeometryContext, curve, solid, solid::SolidExt};
use hyperlattice::{Point3, Real, Vector3};
use hyperlimit::PredicatePolicy;
use hypermesh::{BooleanOp, MeshContext, TriangleMesh};
use hyperreal::Rational;
use std::cmp::Ordering;
use std::time::Instant;

/// Strict native policy for face validity and geometric edge-pairing witnesses.
const STRICT_MESH: MeshContext = MeshContext::new(PredicatePolicy::STRICT);
/// Policies compared where exact inputs should certify or terminal use must differ.
const CONTEXTS: [GeometryContext; 2] =
    [GeometryContext::STRICT, GeometryContext::APPROXIMATE_512];

/// Preserves a finite binary64 fixture's exact binary value, not its decimal spelling.
fn dyadic(value: f64) -> Real {
    Real::try_from(value).expect("finite fixture")
}

/// Exact signed-integer fixture literal.
fn int(value: i64) -> Real {
    Real::from(value)
}

/// Exact integer path vertex without finite-coordinate conversion.
fn point(x: i64, y: i64, z: i64) -> Point3 {
    Point3::new(int(x), int(y), int(z))
}

/// Rational fixture literal; a zero denominator is a test-author error.
fn fraction(numerator: i64, denominator: u64) -> Real {
    Rational::fraction(numerator, denominator)
        .expect("nonzero denominator")
        .into()
}

/// Divides an integer direction by its caller-supplied exact positive length.
///
/// Fixture authors establish unit norm; this helper does not normalize or check it.
fn unit(x: i64, y: i64, z: i64, length: u64) -> Vector3 {
    Vector3::new([
        fraction(x, length),
        fraction(y, length),
        fraction(z, length),
    ])
}

/// Requires the stored rational form expected of the chosen rational-frame fixture.
///
/// This does not prove or recover rationality of an arbitrary symbolic expression.
fn exact(value: &Real) -> Rational {
    value
        .exact_rational_ref()
        .expect("rational sweep inputs keep rational coordinates")
        .clone()
}

/// Sine-addition zero with an asserted unresolved strict comparison.
///
/// Consumers exercise the policy-authorized 512-bit terminal separately; its
/// approximate decision is not an exact certificate of this identity.
fn terminally_unresolved_zero() -> Real {
    let zero = (Real::e() + Real::one()).sin()
        - Real::e().sin() * Real::one().cos()
        - Real::e().cos() * Real::one().sin();
    assert!(matches!(
        hyperlimit::compare_reals(&zero, &Real::zero(), PredicatePolicy::STRICT),
        hyperlimit::PredicateOutcome::Unknown { .. }
    ));
    zero
}

/// At y = 1 the first band joins (2,1,0) and (0,1,2) to
/// (√2,1,2−√2). These distinct points lie on x + z = 2. The fixed
/// diagonal makes a zero-area triangle even though both chords are valid.
#[test]
fn right_angle_sweep_rejects_a_collinear_wall_without_panicking() {
    let path = [point(0, 0, 0), point(0, 0, 2), point(1, 0, 2)];
    let rectangle = curve::rectangle(int(2), int(1), GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .unwrap();
    for context in CONTEXTS {
        let error = curve::sweep(&rectangle, &path, context).unwrap_err();
        assert!(matches!(error, ValidationError::Geometry(_)), "{error:?}");
    }
}

/// An irregular profile, so no nontrivial rotation maps it onto itself.
const PROFILE: [[i64; 2]; 4] = [[-1, -1], [2, -1], [1, 1], [-1, 2]];

/// Admits the asymmetric integer quadrilateral used to distinguish frame rotations.
fn irregular_profile() -> hypercurve::CurveRegion2 {
    curve::polygon(
        &PROFILE.map(|[x, y]| [int(x), int(y)]),
        GeometryContext::STRICT,
    )
    .and_then(csgrs::GeometryOutcome::require_certified)
    .expect("valid profile fixture")
}

/// Requires indexed edge closure and certified native face/geometric-edge checks.
///
/// Despite the helper's historical name, these predicates do not inspect vertex
/// links, self-intersection or unit winding, and do not prove an embedded solid.
fn assert_certified_closed_solid(mesh: &TriangleMesh, label: &str) {
    assert!(
        mesh.has_paired_indexed_edges().unwrap(),
        "{label}: open index topology"
    );
    for outcome in [
        mesh.has_unique_nondegenerate_triangles(&STRICT_MESH),
        mesh.has_paired_geometric_edges(&STRICT_MESH),
    ] {
        let outcome = outcome.expect("strict mesh predicate");
        assert_eq!(outcome.certainty, hypermesh::MeshCertainty::Certified);
        assert!(outcome.into_value(), "{label}: geometric edge pairing failed");
    }
}

/// Rational scalar-triple-product sum, six times signed volume for a closed mesh.
///
/// Assumes valid indices and stored rational results; overlaps contribute with
/// multiplicity. This helper does not establish closure or material ownership.
fn six_volume(mesh: &TriangleMesh) -> Rational {
    let sum = mesh.triangles.iter().fold(Real::zero(), |sum, triangle| {
        let a = mesh.positions[triangle.v0].to_vector();
        let b = mesh.positions[triangle.v1].to_vector();
        let c = mesh.positions[triangle.v2].to_vector();
        sum + a.dot(&b.cross(&c))
    });
    exact(&sum)
}

/// Groups positions by the nearest path point using lossy binary64 distances.
///
/// Returned offsets retain exact coordinates. This fixture-only grouping
/// assumes nearest-center ownership, which callers check through slice counts
/// and placement invariants; it is not a certified general slice classifier.
fn slice_offsets(mesh: &TriangleMesh, path: &[Point3]) -> Vec<Vec<Vector3>> {
    let approximate = |point: &Point3| {
        [&point.x, &point.y, &point.z].map(|value| value.to_f64_lossy().expect("finite"))
    };
    let centers = path.iter().map(approximate).collect::<Vec<_>>();
    let mut slices = vec![Vec::new(); path.len()];
    for position in mesh.positions.iter() {
        let [x, y, z] = approximate(position);
        let nearest = (0..centers.len())
            .min_by(|&left, &right| {
                let distance = |index: usize| {
                    let [cx, cy, cz] = centers[index];
                    (x - cx).powi(2) + (y - cy).powi(2) + (z - cz).powi(2)
                };
                distance(left).total_cmp(&distance(right))
            })
            .expect("nonempty path");
        slices[nearest].push(position - &path[nearest]);
    }
    slices
}

/// Lexicographically orders exact projection pairs without depending on mesh row order.
fn sorted_pairs(mut pairs: Vec<(Rational, Rational)>) -> Vec<(Rational, Rational)> {
    pairs.sort_by(|left, right| {
        left.0
            .partial_cmp(&right.0)
            .and_then(|order| match order {
                Ordering::Equal => left.1.partial_cmp(&right.1),
                order => Some(order),
            })
            .expect("rationals are totally ordered")
    });
    pairs
}

/// Sorted, unnormalized dot projections onto `(axis, normal × axis)`.
///
/// For the fixture's unit normals `a` and `b`, minimal rotation fixes
/// `axis = a × b` and maps `a × axis` to `b × axis`, preserving both dot
/// products. No axis-length division is needed for this transport witness;
/// the pairs are not coefficients in a normalized basis.
fn axis_coordinates(
    offsets: &[Vector3],
    normal: &Vector3,
    axis: &Vector3,
) -> Vec<(Rational, Rational)> {
    let across = normal.cross(axis);
    sorted_pairs(
        offsets
            .iter()
            .map(|offset| (exact(&offset.dot(axis)), exact(&offset.dot(&across))))
            .collect(),
    )
}

/// The 40-slice example helix completes with certified native edge/face predicates.
///
/// Checks exact output counts and binary64 radius/normal residuals below 1e-12.
/// Those finite checks concern the polygonal profile and authored sampled path,
/// not exact equality to a continuous circular helix or an analytic swept tube.
#[test]
fn strict_sweep_completes_the_sampled_helix_of_the_extrude_example() {
    // The path and profile of examples/extrude.rs. The strict sweep formerly
    // returned InvalidArguments when a frame transport axis lacked a
    // structural nonzero certificate.
    let path = (0..40)
        .map(|index| {
            let t = f64::from(index) * 0.15;
            Point3::new(
                dyadic(t.cos() * 0.6),
                dyadic(t.sin() * 0.6),
                dyadic(f64::from(index) * 0.04),
            )
        })
        .collect::<Vec<_>>();
    let profile = curve::circle(dyadic(0.08), 12, GeometryContext::STRICT)
        .and_then(csgrs::GeometryOutcome::require_certified)
        .expect("valid profile fixture");
    let start = Instant::now();
    let outcome =
        curve::sweep(&profile, &path, GeometryContext::STRICT).expect("strict sweep");
    eprintln!("strict 40-slice helix sweep: {:?}", start.elapsed());
    assert_eq!(outcome.certainty, GeometryCertainty::Certified);
    let mesh = outcome.into_value();
    assert_eq!(mesh.positions.len(), 40 * 12);
    assert_eq!(mesh.triangles.len(), 2 * 12 * 39 + 2 * 10);
    assert_certified_closed_solid(&mesh, "helix sweep");

    // Independent binary64 oracle for the placement: each slice is a rigid
    // copy of the 12-gon of radius 0.08 in the plane through its path point
    // normal to the chord bisector.
    let approximate = |point: &Point3| {
        [&point.x, &point.y, &point.z].map(|value| value.to_f64_lossy().expect("finite"))
    };
    let centers = path.iter().map(approximate).collect::<Vec<_>>();
    let unit_chord = |from: usize, to: usize| {
        let delta: [f64; 3] =
            std::array::from_fn(|axis| centers[to][axis] - centers[from][axis]);
        let length = delta.iter().map(|value| value * value).sum::<f64>().sqrt();
        delta.map(|value| value / length)
    };
    let slices = slice_offsets(&mesh, &path);
    for (index, offsets) in slices.iter().enumerate() {
        assert_eq!(offsets.len(), 12, "slice {index}");
        let normal = if index == 0 {
            unit_chord(0, 1)
        } else if index + 1 == path.len() {
            unit_chord(index - 1, index)
        } else {
            let incoming = unit_chord(index - 1, index);
            let outgoing = unit_chord(index, index + 1);
            let sum: [f64; 3] = std::array::from_fn(|axis| incoming[axis] + outgoing[axis]);
            let length = sum.iter().map(|value| value * value).sum::<f64>().sqrt();
            sum.map(|value| value / length)
        };
        for offset in offsets {
            let offset = offset
                .0
                .clone()
                .map(|value| value.to_f64_lossy().expect("finite"));
            let radius = offset.iter().map(|value| value * value).sum::<f64>().sqrt();
            let along = (0..3).map(|axis| offset[axis] * normal[axis]).sum::<f64>();
            assert!(
                (radius - 0.08).abs() < 1.0e-12,
                "slice {index} radius {radius}"
            );
            assert!(along.abs() < 1.0e-12, "slice {index} normal offset {along}");
        }
    }
}

/// Transport an in-plane offset by two reflections, independently of
/// axis-angle and Rodrigues construction. Reflection across the source
/// plane takes its normal to the negative. The bisector reflection then
/// takes that negative to the target normal, fixing the common axis.
/// The two unit normals in this fixture are never opposite.
fn reflect_transport(offset: &Vector3, from: &Vector3, to: &Vector3) -> Vector3 {
    let reflect = |v: &Vector3, normal: &Vector3| {
        let factor = (int(2) * v.dot(normal) / normal.dot(normal)).unwrap();
        v - &(normal.clone() * factor)
    };
    reflect(&reflect(offset, from), &(from + to))
}

/// Eight length-25 chords form a nonplanar loop. Their bisectors have
/// rational unit normals. A final minimal turn would rotate the first
/// profile within its plane. The seam must instead connect to the original
/// four vertices, with the prescribed diagonal and no duplicate cap.
#[test]
fn closed_sweep_connects_the_last_frame_to_the_original_first_frame() {
    let path = [
        point(0, 0, 0),
        point(0, 0, 25),
        point(24, 0, 32),
        point(24, 0, 7),
        point(24, 24, 14),
        point(24, 24, 39),
        point(0, 24, 32),
        point(0, 24, 7),
        point(0, 0, 0),
    ];
    let normals = [
        unit(0, -4, 3, 5),
        unit(3, 0, 4, 5),
        unit(4, 0, -3, 5),
        unit(0, 4, -3, 5),
        unit(0, 3, 4, 5),
        unit(-4, 0, 3, 5),
        unit(-3, 0, -4, 5),
        unit(0, -3, -4, 5),
    ];
    let mut offsets = PROFILE.map(|[x, y]| Vector3::new([int(x), int(y), int(0)]));
    let mut previous = Vector3::z();
    let mut slices = Vec::new();
    for (center, normal) in path.iter().zip(&normals) {
        offsets = offsets.map(|v| reflect_transport(&v, &previous, normal));
        slices.push(offsets.each_ref().map(|v| center.clone() + v));
        previous = normal.clone();
    }
    let continued = reflect_transport(&offsets[0], &previous, &normals[0]);
    assert_ne!(exact(&continued[0]), exact(&slices[0][0].x));

    for context in CONTEXTS {
        let region = irregular_profile();
        let sweep = || curve::sweep(&region, &path, context).unwrap();
        #[cfg(feature = "dispatch-trace")]
        let outcome = {
            use hyperreal::dispatch_trace as trace;
            trace::reset();
            let result = trace::with_recording(sweep);
            let counts = trace::take_trace();
            assert_eq!(
                counts.path_count(
                    "hyperlattice_matrix",
                    "constructor",
                    "rotation-between-unit-vectors"
                ),
                8
            );
            assert_eq!(
                counts.path_count("hyperlattice_vector", "method", "normalize-checked"),
                44
            );
            result
        };
        #[cfg(not(feature = "dispatch-trace"))]
        let outcome = sweep();
        assert_eq!(outcome.certainty, GeometryCertainty::Certified);
        let mesh = outcome.into_value();
        assert_certified_closed_solid(&mesh, "closed sweep");
        assert_eq!(mesh.positions.len(), 32);
        assert_eq!(mesh.triangles.len(), 64);
        // Compare oriented triangles modulo cyclic permutation and face order.
        for i in 0..slices.len() {
            let here = &slices[i];
            let next = &slices[(i + 1) % slices.len()];
            for j in 0..PROFILE.len() {
                let k = (j + 1) % PROFILE.len();
                for expected in [
                    [&here[j], &here[k], &next[k]],
                    [&here[j], &next[k], &next[j]],
                ] {
                    assert!(
                        mesh.triangles.iter().any(|face| {
                            let points = face.indices().map(|index| &mesh.positions[index]);
                            (0..3).any(|r| (0..3).all(|v| points[(r + v) % 3] == expected[v]))
                        }),
                        "missing oriented face at slice {i}, edge {j}"
                    );
                }
            }
        }
    }
}

/// Three length-15 chords with rational unit directions and rational unit
/// bisectors keep every transported frame and profile vertex rational.
fn rational_frame_path() -> [Point3; 4] {
    [
        point(0, 0, 0),
        point(-14, -2, 5),
        point(-16, 8, 16),
        point(-14, -2, 27),
    ]
}

/// Transport consumes one unit-direction pair per slice. Pin the cost of
/// constructing those directions and check both policies preserve the mesh
/// and its construction evidence.
#[cfg(feature = "dispatch-trace")]
#[test]
fn rational_frame_transport_reuses_unit_directions_under_both_policies() {
    use hyperreal::dispatch_trace as trace;

    let path = rational_frame_path();
    let [strict, approximate] = CONTEXTS.map(|context| {
        let region = irregular_profile();
        trace::reset();
        let result = trace::with_recording(|| curve::sweep(&region, &path, context)).unwrap();
        let counts = trace::take_trace();
        assert_eq!(result.certainty, GeometryCertainty::Certified);
        assert_eq!(
            counts.path_count(
                "hyperlattice_matrix",
                "constructor",
                "rotation-between-unit-vectors"
            ),
            4
        );
        assert_eq!(
            counts.path_count(
                "hyperlattice_matrix",
                "rotation-between-unit-vectors",
                "algebraic-rodrigues"
            ),
            0
        );
        // Three chords, two bisectors and four internal normalizations per turn.
        assert_eq!(
            counts.path_count("hyperlattice_vector", "method", "normalize-checked"),
            21
        );
        assert_eq!(
            counts.path_count("hyperlattice_vector", "method", "normalize"),
            0
        );
        assert_eq!(result.value.positions.len(), 16);
        assert_eq!(result.value.triangles.len(), 28);
        result.value
    });
    assert_eq!(strict, approximate);
    assert_eq!(
        strict.construction_evidence(),
        approximate.construction_evidence()
    );
}

/// Rational chord/bisector fixtures preserve rigid slices and minimal frame transport.
///
/// Checks stored rational coordinates, exact radii/pairwise distances, normal
/// orthogonality and transport-axis projections. Three strict Booleans with a
/// cube must certify, pass native mesh checks and satisfy rational volume
/// identities with a nontrivial intersection; the identities are not set proofs.
#[test]
fn rational_rotation_minimizing_frames_are_exact_and_compose_with_a_cube() {
    let path = rational_frame_path();
    // Independently derived slice normals: the end chords and the two
    // normalized chord bisectors.
    let normals = [
        unit(-14, -2, 5, 15),
        unit(-2, 1, 2, 3),
        unit(0, 0, 1, 1),
        unit(2, -10, 11, 15),
    ];
    let start = Instant::now();
    let outcome = curve::sweep(&irregular_profile(), &path, GeometryContext::STRICT)
        .expect("strict sweep");
    let sweep_time = start.elapsed();
    assert_eq!(outcome.certainty, GeometryCertainty::Certified);
    let tube = outcome.into_value();
    assert_certified_closed_solid(&tube, "rational sweep");
    for position in tube.positions.iter() {
        for coordinate in [&position.x, &position.y, &position.z] {
            assert!(coordinate.exact_rational_ref().is_some());
        }
    }

    let profile = PROFILE
        .map(|[x, y]| Vector3::new([int(x), int(y), Real::zero()]))
        .to_vec();
    let slices = slice_offsets(&tube, &path);
    let squared_lengths = |offsets: &[Vector3]| {
        let mut lengths = offsets
            .iter()
            .flat_map(|left| offsets.iter().map(move |right| left - right))
            .chain(offsets.iter().cloned())
            .map(|offset| exact(&offset.dot(&offset)))
            .collect::<Vec<_>>();
        lengths.sort_by(|left, right| left.partial_cmp(right).expect("total order"));
        lengths
    };
    let profile_lengths = squared_lengths(&profile);
    for (index, offsets) in slices.iter().enumerate() {
        assert_eq!(offsets.len(), PROFILE.len(), "slice {index}");
        // Rigid copy of the profile: equal radii and pairwise distances.
        assert_eq!(squared_lengths(offsets), profile_lengths, "slice {index}");
        for offset in offsets {
            assert_eq!(exact(&offset.dot(&normals[index])), Rational::zero());
        }
    }
    // The first frame is the minimal rotation from +z, and each later frame
    // is the minimal rotation between consecutive normals.
    let z = Vector3::z();
    let axis = z.cross(&normals[0]);
    assert_eq!(
        axis_coordinates(&profile, &z, &axis),
        axis_coordinates(&slices[0], &normals[0], &axis)
    );
    for index in 1..path.len() {
        let axis = normals[index - 1].cross(&normals[index]);
        assert_eq!(
            axis_coordinates(&slices[index - 1], &normals[index - 1], &axis),
            axis_coordinates(&slices[index], &normals[index], &axis),
            "transport into slice {index}"
        );
    }

    // A cube across the middle chord: every strict Boolean decides, and the
    // exact volumes satisfy the regularized-set identities.
    let cube = solid::cube(int(4))
        .expect("valid cube")
        .translated(int(-17), int(1), fraction(17, 2))
        .expect("exact translation");
    let start = Instant::now();
    let results = [
        BooleanOp::Difference,
        BooleanOp::Intersection,
        BooleanOp::Union,
    ]
    .map(|operation| {
        let outcome =
            solid::boolean_with_context(&tube, &cube, operation, GeometryContext::STRICT)
                .expect("strict Boolean with the swept solid");
        assert_eq!(outcome.certainty, GeometryCertainty::Certified);
        let mesh = outcome.into_value();
        assert_certified_closed_solid(&mesh, "Boolean result");
        mesh
    });
    eprintln!(
        "rational sweep: {sweep_time:?}; three strict Booleans with a cube: {:?}",
        start.elapsed()
    );
    let [difference, intersection, union] = results.map(|mesh| six_volume(&mesh));
    let (tube_volume, cube_volume) = (six_volume(&tube), six_volume(&cube));
    assert!(intersection > Rational::zero() && intersection < cube_volume.clone());
    assert!(difference > Rational::zero());
    assert_eq!(difference + intersection.clone(), tube_volume.clone());
    assert_eq!(union + intersection, tube_volume + cube_volume);
}

/// Unresolved strict reversal names its predicate; terminal resolution rejects the path.
///
/// Both calls use the same symbolic zero and distinguish undecided geometry
/// from an invalid reversal after the approximate policy decides that zero.
#[test]
fn undecided_path_reversal_is_reported_as_undecided() {
    let zero = terminally_unresolved_zero();
    // The chords (0, 0, 1) and (zero, 0, -2) reverse exactly when zero = 0.
    let path = [
        point(0, 0, 0),
        point(0, 0, 1),
        Point3::new(zero, Real::zero(), int(-1)),
    ];
    let error = curve::sweep(&irregular_profile(), &path, GeometryContext::STRICT)
        .expect_err("strict refinement cannot decide the reversal");
    assert_eq!(
        error,
        ValidationError::PredicateUndecided {
            predicate: "sweep path reversal",
            policy: PredicatePolicy::STRICT,
            refinement: Some(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }),
        }
    );
    assert_eq!(error.kind(), ValidationErrorKind::Undecided);
    // The approximate terminal decides the zero, so the path reverses.
    assert_eq!(
        curve::sweep(&irregular_profile(), &path, GeometryContext::APPROXIMATE_512),
        Err(ValidationError::InvalidArguments)
    );
}

/// A -Z start reflects X by a Y half turn, with exact first-slice vertex checks.
///
/// A symbolic axis relation is undecided under strict policy; approximate
/// terminal use must appear in the successful outcome's certainty receipt.
#[test]
fn initial_tangent_orientation_is_decided_under_the_policy() {
    // An initial chord along -z receives the half turn about y.
    let path = [point(0, 0, 0), point(0, 0, -10), point(10, 0, -20)];
    for context in CONTEXTS {
        let outcome = curve::sweep(&irregular_profile(), &path, context).expect("valid sweep");
        assert_eq!(outcome.certainty, GeometryCertainty::Certified);
        let mesh = outcome.into_value();
        assert_certified_closed_solid(&mesh, "-z sweep");
        let first = &slice_offsets(&mesh, &path)[0];
        let expected = PROFILE.map(|[x, y]| (Rational::new(-x), Rational::new(y)));
        let actual = first
            .iter()
            .map(|offset| {
                assert_eq!(exact(&offset.0[2]), Rational::zero());
                (exact(&offset.0[0]), exact(&offset.0[1]))
            })
            .collect::<Vec<_>>();
        assert_eq!(sorted_pairs(actual), sorted_pairs(expected.to_vec()));
    }

    // Whether the initial chord lies on the z axis can be undecidable.
    let path = [
        point(0, 0, 0),
        Point3::new(terminally_unresolved_zero(), Real::zero(), int(-10)),
        point(10, 0, -20),
    ];
    assert_eq!(
        curve::sweep(&irregular_profile(), &path, GeometryContext::STRICT),
        Err(ValidationError::PredicateUndecided {
            predicate: "sweep initial tangent orientation",
            policy: PredicatePolicy::STRICT,
            refinement: Some(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }),
        })
    );
    let outcome = curve::sweep(&irregular_profile(), &path, GeometryContext::APPROXIMATE_512)
        .expect("the approximate terminal decides the axis");
    assert_eq!(outcome.certainty, GeometryCertainty::Approximate512Consumed);
    assert!(outcome.value.has_paired_indexed_edges().unwrap());
}

/// Empty/short, revisited and reversing paths retain typed invalid-input outcomes.
///
/// Both empty and filled profiles require valid paths under both policies.
/// Unresolved predicates have separate witnesses.
#[test]
fn invalid_sweep_paths_remain_invalid_arguments() {
    let a = Point3::new(int(-1), int(1), int(-1));
    let b = Point3::new(int(1), int(1), int(-1));
    let invalid_paths = [
        vec![],
        vec![point(0, 0, 0)],
        vec![point(0, 0, 0), point(0, 0, 0)],
        // Closed with only two distinct points.
        vec![point(0, 0, 0), point(1, 0, 0), point(0, 0, 0)],
        // The incoming and outgoing chords at the seam point in opposite
        // directions. No interior pair reverses.
        vec![
            point(0, 0, 0),
            point(1, 0, 0),
            point(1, 1, 0),
            point(2, 0, 0),
            point(0, 0, 0),
        ],
        // An open path that revisits a vertex.
        vec![a.clone(), b.clone(), point(1, -1, 1), point(-1, 1, 1), a, b],
        // A chord that exactly reverses its predecessor.
        vec![point(0, 0, 0), point(0, 0, 1), point(0, 0, -1)],
    ];
    for path in invalid_paths {
        for context in CONTEXTS {
            for region in [irregular_profile(), curve::empty()] {
                let error = curve::sweep(&region, &path, context).expect_err("invalid path");
                assert_eq!(error, ValidationError::InvalidArguments, "{path:?}");
                assert_eq!(error.kind(), ValidationErrorKind::InvalidInput);
            }
        }
    }
}

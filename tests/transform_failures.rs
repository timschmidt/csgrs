//! Transform failure is not a successfully constructed (possibly empty) model.
#[path = "support/uncertainty.rs"]
mod uncertainty;

use csgrs::parts::{
    AttachmentFrame, AttachmentRole, BlueprintEdgeStyle, BlueprintProjection, BlueprintView,
    InstallationVector, annotate, dimension, dimension_x, dimension_z, export_blueprint_svg,
};
use csgrs::{
    Real, TriangleMesh,
    adapter::{AdapterError, RawTriangleMesh},
    errors::ValidationError,
    solid::{self, SolidExt},
};
use hyperlattice::{Matrix4, Point3, Problem, Vector3};
use hypermesh::{HypermeshError, MeshContext, Plane, Triangle};
use std::error::Error;

/// A mesh whose only triangle references a missing position row.
fn malformed() -> TriangleMesh {
    TriangleMesh::new(vec![Point3::origin()], vec![Triangle::new(0, 1, 0)])
}

/// Invertible projective map `(x, y, z) -> (1/x, y/x, z/x)`, undefined at X = 0.
fn reciprocal_x() -> Matrix4 {
    // (x, y, z) -> (1/x, y/x, z/x). Invertible, but undefined on x = 0.
    Matrix4::from_row_major([0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0].map(Real::from))
}

/// Singular scale is rejected through free and fluent APIs, including on empties.
#[test]
fn singular_transform_is_a_failure_even_for_empty_input() {
    let singular = Matrix4::affine_nonuniform_scale([Real::zero(), Real::one(), Real::one()]);
    for mesh in [solid::empty(), solid::cube(Real::one()).unwrap()] {
        assert!(solid::transform(&mesh, &singular).is_err());
        assert!(mesh.transformed(&singular).is_err());
        assert!(solid::scale(&mesh, Real::zero(), Real::one(), Real::one()).is_err());
    }
}

/// A plane with zero normal cannot silently produce an empty reflection result.
#[test]
fn invalid_plane_does_not_become_empty_geometry() {
    let invalid =
        Plane::from_coefficients(Real::zero(), Real::zero(), Real::zero(), Real::one());
    assert!(solid::mirror(&solid::cube(Real::one()).unwrap(), &invalid).is_err());
}

/// Native matrix and Euler paths both reject malformed triangle indices.
#[test]
fn native_transforms_reject_invalid_indices() {
    let mesh = malformed();
    let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
    assert!(mesh.try_transformed(&context, &Matrix4::identity()).is_err());
    assert!(
        mesh.try_rotated_xyz_degrees(&context, Real::zero(), Real::zero(), Real::zero())
            .is_err()
    );
}

/// Translation and rotation wrappers retain native index validation.
#[test]
fn modeling_transforms_reject_invalid_indices() {
    let mesh = malformed();
    assert!(
        mesh.translated(Real::one(), Real::zero(), Real::zero())
            .is_err()
    );
    assert!(solid::rotate(&mesh, Real::zero(), Real::zero(), Real::zero()).is_err());
}

/// Finite vertices do not admit an edge crossing infinity; preserve the indexed
/// unbounded error, its category, source chain and scalar-adapter payload.
#[test]
fn projective_triangle_cannot_cross_infinity_between_finite_vertices() {
    let mesh = TriangleMesh::new(
        vec![
            Point3::new((-1).into(), 0.into(), 0.into()),
            Point3::new(1.into(), 0.into(), 0.into()),
            Point3::new(1.into(), 1.into(), 0.into()),
        ],
        vec![Triangle::new(0, 1, 2)],
    );
    let context = MeshContext::new(hyperlimit::PredicatePolicy::STRICT);
    // Its edge contains x = 0, although every supplied vertex has nonzero x.
    assert_eq!(
        mesh.try_transformed(&context, &reciprocal_x()).unwrap_err(),
        HypermeshError::UnboundedProjectiveTriangle { triangle_index: 0 }
    );
    let error = solid::transform(&mesh, &reciprocal_x()).unwrap_err();
    assert_eq!(
        error,
        ValidationError::Mesh(HypermeshError::UnboundedProjectiveTriangle {
            triangle_index: 0
        })
    );
    assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::Unbounded);
    assert!(
        error
            .source()
            .unwrap()
            .downcast_ref::<HypermeshError>()
            .is_some()
    );
    assert!(matches!(
        RawTriangleMesh::from_native(mesh).transform(&reciprocal_x()),
        Err(AdapterError::Construction(ValidationError::Mesh(
            HypermeshError::UnboundedProjectiveTriangle { triangle_index: 0 }
        )))
    ));
}

/// Per-triangle scale signs permit disconnected charts on opposite sides of
/// infinity; both policies return the independently computed positions and winding.
#[test]
fn separate_components_may_have_opposite_projective_scale_signs() {
    let positions = [
        (1, 0, 0),
        (2, 0, 0),
        (1, 1, 0),
        (-1, 0, 0),
        (-2, 0, 0),
        (-1, 1, 0),
    ]
    .map(|(x, y, z)| Point3::new(x.into(), y.into(), z.into()))
    .to_vec();
    let mesh = TriangleMesh::new(
        positions,
        vec![Triangle::new(0, 1, 2), Triangle::new(3, 4, 5)],
    );
    let half = (Real::one() / Real::from(2)).unwrap();
    let expected = [
        Point3::new(1.into(), 0.into(), 0.into()),
        Point3::new(half.clone(), 0.into(), 0.into()),
        Point3::new(1.into(), 1.into(), 0.into()),
        Point3::new((-1).into(), 0.into(), 0.into()),
        Point3::new(-half, 0.into(), 0.into()),
        Point3::new((-1).into(), (-1).into(), 0.into()),
    ];
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
    ] {
        let result = solid::transform_with_context(&mesh, &reciprocal_x(), context).unwrap();
        assert_eq!(result.certainty, csgrs::GeometryCertainty::Certified);
        assert_eq!(&result.value.positions[..], &expected);
        // The determinant is -1; reverse winding to preserve the represented orientation.
        assert_eq!(
            &result.value.triangles[..],
            &[Triangle::new(2, 1, 0), Triangle::new(5, 4, 3)]
        );
    }
}

/// An unreferenced position at infinity still yields the typed unbounded category.
#[test]
fn a_vertex_at_infinity_is_a_typed_unbounded_result() {
    let point = TriangleMesh::new(vec![Point3::origin()], Vec::new());
    let error = solid::transform(&point, &reciprocal_x()).unwrap_err();
    assert_eq!(error, ValidationError::Mesh(HypermeshError::PointAtInfinity));
    assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::Unbounded);
}

/// An unresolved zero scale stays undecided under strict policy before and after
/// an approximate call interprets it as an invalid collapsed axis.
#[test]
fn unknown_transform_is_not_invalid_input_or_empty_success() {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let zero = uncertainty::terminal_zero(&sine * &sine + &cosine * &cosine - Real::one());
    let cube = RawTriangleMesh::cube(Real::one()).unwrap();
    assert!(matches!(
        cube.scale(zero.clone(), Real::one(), Real::one()),
        Err(AdapterError::Construction(
            ValidationError::PredicateUndecided { .. }
        ))
    ));
    assert!(matches!(
        cube.scale_with_context(
            zero.clone(),
            Real::one(),
            Real::one(),
            csgrs::GeometryContext::APPROXIMATE_512
        ),
        Err(AdapterError::Construction(ValidationError::InvalidArguments))
    ));
    assert!(matches!(
        cube.scale(zero, Real::one(), Real::one()),
        Err(AdapterError::Construction(
            ValidationError::PredicateUndecided { .. }
        ))
    ));
}

/// A scale/translation/rotation/reflection chain retains independently expected
/// signed volume 24, geometric edge closure and Boolean self-removal to empty.
#[test]
fn exact_transforms_preserve_topology_volume_and_subsequent_composition() {
    let cube = solid::cube(Real::one()).unwrap();
    let scaled = solid::scale(&cube, -2, 3, 4).unwrap();
    let shifted = scaled.translated(5, 6, 7).unwrap();
    let rotated = solid::rotate(&shifted, 0, 0, 90).unwrap();
    let reflected = solid::mirror(&rotated, &Plane::axis_aligned(0, 0.into())).unwrap();
    for mesh in [scaled, shifted, rotated, reflected] {
        // Independent signed tetrahedral volume: |det(scale)| * unit cube = 24.
        let six_volume = mesh.triangles.iter().fold(Real::zero(), |volume, t| {
            let [a, b, c] = t.indices().map(|i| mesh.positions[i].to_vector());
            volume + a.dot(&b.cross(&c))
        });
        assert_eq!(six_volume, Real::from(144));
        assert!(
            mesh.has_paired_geometric_edges(&csgrs::GeometryContext::STRICT.mesh_context())
                .unwrap()
                .value
        );
        let restored = solid::empty().try_union(&mesh).unwrap();
        let removed = restored.try_difference(&mesh).unwrap();
        assert!(removed.positions.is_empty() && removed.triangles.is_empty());
    }
}

/// Valid transforms preserve canonical emptiness, while mutation after a
/// successful Boolean and translation does not bypass later index validation.
#[test]
fn canonical_empty_transforms_compose_and_mutated_indices_still_fail() {
    let empty = solid::empty().translated(1, 2, 3).unwrap();
    let empty = solid::scale(&empty, -1, 2, 3).unwrap();
    let empty = solid::rotate(&empty, 0, 0, 90).unwrap();
    let empty = solid::mirror(&empty, &Plane::axis_aligned(0, 0.into())).unwrap();
    assert!(empty.positions.is_empty() && empty.triangles.is_empty());
    let cube = solid::cube(Real::one()).unwrap();
    let mut restored = empty.try_union(&cube).unwrap();
    restored.translated(1, 0, 0).unwrap();
    std::sync::Arc::make_mut(&mut restored.triangles)[0].v0 = restored.positions.len();
    assert!(matches!(
        restored.translated(1, 0, 0),
        Err(ValidationError::Mesh(
            HypermeshError::VertexIndexOutOfBounds { .. }
        ))
    ));
}

/// The scalar adapter retains the invalid-scale payload and native error source.
#[test]
fn adapter_preserves_the_native_validation_payload() {
    let cube = RawTriangleMesh::cube(Real::one()).unwrap();
    let error = cube
        .scale(Real::zero(), Real::one(), Real::one())
        .unwrap_err();
    assert!(matches!(
        error,
        AdapterError::Construction(ValidationError::InvalidArguments)
    ));
    assert!(
        error
            .source()
            .unwrap()
            .downcast_ref::<ValidationError>()
            .is_some()
    );
}

/// Collapsing the origin to the null tuple is invalid projective input.
/// Preserve the mesh diagnostic when it crosses the modeling error boundary.
#[test]
fn null_homogeneous_point_preserves_invalid_input_category() {
    let mut matrix = Matrix4::identity();
    matrix.0[3][3] = Real::zero();
    let mesh = TriangleMesh::new(vec![Point3::origin()], vec![]);
    let native = mesh
        .try_transformed(
            &hypermesh::MeshContext::new(hypermesh::PredicatePolicy::STRICT),
            &matrix,
        )
        .unwrap_err();
    let error = ValidationError::from(native);
    assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::InvalidInput);
    assert_eq!(
        error,
        ValidationError::Mesh(HypermeshError::InvalidHomogeneousPoint)
    );
}

/// Under either policy, a finite point arbitrarily close to the projective
/// horizon can require refinement. The invertible reciprocal chart maps the
/// exact rational control to the independently known coordinate 2^1536.
#[test]
fn near_horizon_transform_preserves_failure_category() {
    let tiny = Real::from(2).powi_i64(-1536).unwrap();
    let mesh = |x| TriangleMesh::new(vec![Point3::new(x, 0.into(), 0.into())], vec![]);
    let near = mesh(uncertainty::terminal_zero(Real::zero()) + &tiny);
    for context in [
        csgrs::GeometryContext::STRICT,
        csgrs::GeometryContext::APPROXIMATE_512,
    ] {
        let error =
            solid::transform_with_context(&near, &reciprocal_x(), context).unwrap_err();
        assert_eq!(error.kind(), csgrs::errors::ValidationErrorKind::Undecided);
        assert!(matches!(
            error,
            ValidationError::Mesh(HypermeshError::PredicateUndecided { .. })
        ));
        let finite =
            solid::transform_with_context(&mesh(tiny.clone()), &reciprocal_x(), context)
                .unwrap();
        assert_eq!(finite.certainty, csgrs::GeometryCertainty::Certified);
        assert_eq!(
            finite.value.positions[0],
            Point3::new(Real::from(2).powi_i64(1536).unwrap(), 0.into(), 0.into())
        );
    }
}

/// Build a mounting frame at the origin to isolate strict direction failures.
fn mounting(axis: Vector3, up: Option<Vector3>) -> Result<AttachmentFrame, ValidationError> {
    AttachmentFrame::new("mount", Point3::origin(), axis, up, AttachmentRole::Mounting)
}

/// Distinguish coincident geometry from a missing proof, including a
/// third displacement whose sign is required after two nonzero terms.
#[test]
fn parts_retain_strict_failures_and_measure_exact_distances() {
    let unknown = uncertainty::terminal_zero(Real::zero());
    let vector = Vector3::new([unknown.clone(), Real::zero(), Real::zero()]);
    let undecided = |predicate| ValidationError::PredicateUndecided {
        predicate,
        policy: hyperlimit::PredicatePolicy::STRICT,
        refinement: Some(hyperlimit::PredicateRefinement {
            needed: hyperlimit::RefinementNeed::RealRefinement,
            stage: hyperlimit::Escalation::Undecided,
        }),
    };
    assert_eq!(
        mounting(vector.clone(), None).unwrap_err(),
        undecided("attachment axis")
    );
    let install = |axis| InstallationVector::new(axis, Vector3::zero(), false, false);
    assert_eq!(
        install(vector).unwrap_err(),
        undecided("installation direction")
    );
    assert_eq!(
        install(Vector3::zero()).unwrap_err(),
        ValidationError::ZeroParameter {
            name: "installation direction"
        }
    );
    let measure = |end| dimension(Point3::origin(), end, Vector3::zero());
    assert_eq!(
        measure(Point3::origin()).unwrap_err(),
        ValidationError::ZeroParameter {
            name: "dimension displacement"
        }
    );
    assert_eq!(
        measure(Point3::new(3.into(), 4.into(), unknown.clone())).unwrap_err(),
        undecided("dimension displacement")
    );
    assert_eq!(
        dimension_x(Point3::origin(), unknown, Vector3::zero()).unwrap_err(),
        undecided("dimension length")
    );
    for (x, y) in [(3, 4), (-5, 0)] {
        assert_eq!(
            measure(Point3::new(x.into(), y.into(), Real::zero()))
                .unwrap()
                .length,
            Real::from(5)
        );
    }
}

/// Construction admits the axis alone. Mating checks the projected up
/// vector and rechecks the child before the parent after public mutations.
#[test]
fn mating_preserves_roll_and_normalization_failures() {
    let mut parent = mounting(Vector3::z(), None).unwrap();
    let unresolved = Vector3::new([
        uncertainty::terminal_zero(Real::zero()),
        Real::zero(),
        Real::zero(),
    ]);
    let mate = |up| mounting(Vector3::z(), Some(up)).unwrap().mate(&parent);
    for up in [Vector3::zero(), Vector3::z()] {
        assert_eq!(
            mate(up).unwrap_err(),
            ValidationError::ZeroParameter {
                name: "projected attachment up vector"
            }
        );
    }
    assert_eq!(
        mate(unresolved.clone()).unwrap_err(),
        ValidationError::PredicateUndecided {
            predicate: "projected attachment up vector",
            policy: hyperlimit::PredicatePolicy::STRICT,
            refinement: Some(hyperlimit::PredicateRefinement {
                needed: hyperlimit::RefinementNeed::RealRefinement,
                stage: hyperlimit::Escalation::Undecided
            }),
        }
    );
    let mut child = parent.clone();
    parent.axis = Vector3::zero();
    for (axis, problem) in [
        (unresolved, Problem::UnknownZero),
        (Vector3::zero(), Problem::DivideByZero),
    ] {
        child.axis = axis;
        let error = child.mate(&parent).unwrap_err();
        assert_eq!(
            error.source().unwrap().downcast_ref::<Problem>(),
            Some(&problem)
        );
        assert_eq!(error, ValidationError::Scalar(problem));
    }
}

/// Project away axial up components and rotate X,Y,Z to Y,Z,X without
/// importing the ratio of axis lengths into the placement.
#[test]
fn explicit_roll_aligns_frames_rigidly() {
    let vector = |xyz: [i32; 3]| Vector3::new(xyz.map(Real::from));
    let mut child = mounting(vector([0, 0, 2]), Some(vector([0, 1, 3]))).unwrap();
    let mut parent = mounting(vector([5, 0, 0]), Some(vector([2, 0, 1]))).unwrap();
    child.origin = Point3::origin() + Vector3::x();
    parent.origin = Point3::origin() + Vector3::z();
    let placement = child.mate(&parent).unwrap();
    assert_eq!(
        placement.transform_point3(&child.origin).unwrap(),
        parent.origin
    );
    for (from, to) in [
        (Vector3::x(), Vector3::y()),
        (Vector3::y(), Vector3::z()),
        (Vector3::z(), Vector3::x()),
    ] {
        assert_eq!(placement.transform_direction3(&from), to);
    }
}

/// Ring sample zero uses the rational tangent of the original displacement.
/// Premature normalization would hide the exact 3-4-5 projection.
#[test]
fn mixed_axis_solids_keep_the_rational_tangent() {
    let axis = Vector3::new([Real::from(3), Real::from(4), Real::pi()]);
    let frustum =
        solid::frustum_between(Point3::origin(), Point3::origin() + axis.clone(), 5, 5, 4)
            .unwrap();
    assert_eq!(
        frustum.positions[2],
        Point3::new((-4).into(), 3.into(), Real::zero())
    );
    let arrow = solid::arrow(Point3::origin(), axis, 4, false).unwrap();
    assert_eq!(arrow.positions[2].z, Real::zero());
}

/// A warmed symbolic sign must not rotate a previously assembled child or
/// the first sample of a regenerated three-sided frustum. Disable primitive
/// retention for the second build so the cached mesh cannot mask a change.
#[test]
fn symbolic_frame_refinement_keeps_assembly_and_ring_orientation() {
    use solid::cache::{self, CachePolicy};
    let tiny = Real::from(2).powi_i64(-1100).unwrap();
    let delta = Real::one().sin() - (Real::one() + &tiny).sin();
    let axis = Vector3::new([Real::pi(), tiny, delta]);
    let child = mounting(Vector3::z(), Some(Vector3::y())).unwrap();
    let parent = mounting(axis.clone(), None).unwrap();
    let place = || {
        child
            .mate(&parent)
            .unwrap()
            .transform_direction3(&Vector3::x())
    };
    let ring = || {
        solid::frustum_between(Point3::origin(), Point3::origin() + axis.clone(), 1, 1, 3)
            .unwrap()
    };
    let tangent = place();
    let cold = ring();
    assert_eq!(tangent[1], Real::zero());
    assert_eq!(
        tangent[2].refine_sign_until(-64),
        Some(hyperreal::RealSign::Negative)
    );
    assert_eq!(cold.positions[2], Point3::origin() + tangent.clone());
    assert_eq!(
        axis[2].refine_sign_until(-1400),
        Some(hyperreal::RealSign::Negative)
    );
    assert!(place() == tangent);
    let rebuilt = cache::with_policy(CachePolicy::DISABLED, ring);
    assert!(cold.positions == rebuilt.positions);
    assert_eq!(cold.triangles, rebuilt.triangles);
}

/// Start with one visible stroke so a failed append cannot erase prior work.
fn drawing() -> BlueprintView {
    let mut view = BlueprintView {
        projection: BlueprintProjection::Front,
        exploded: false,
        edges: Vec::new(),
    };
    let measure = dimension_x(Point3::origin(), Real::one(), Vector3::zero()).unwrap();
    annotate(&mut view, &measure, "prior").unwrap();
    view.edges.truncate(1);
    assert_eq!(view.edges.len(), 1);
    view
}

/// An unproved zero cannot decide whether to emit either kind of stroke.
#[test]
fn blueprint_projection_uncertainty_is_atomic() {
    let mut view = drawing();
    let saved = view.edges.clone();
    let zero = uncertainty::terminal_zero(Real::zero());
    let mut measure = dimension_z(
        Point3::origin(),
        Real::one(),
        Vector3::new([zero.clone(), Real::zero(), Real::zero()]),
    )
    .unwrap();
    for predicate in [
        "dimension extension projection",
        "dimension line projection",
    ] {
        assert_eq!(
            annotate(&mut view, &measure, "uncertain").err(),
            Some(ValidationError::PredicateUndecided {
                predicate,
                policy: hyperlimit::PredicatePolicy::STRICT,
                refinement: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }),
            })
        );
        assert_eq!(view.edges, saved);
        measure.end = Point3::new(zero.clone(), Real::zero(), Real::one());
        measure.offset = Vector3::y();
    }
}

/// A unit vertical displacement proves visibility even with undecided X.
/// An end-on measurement needs no display conversion of the full depth.
#[test]
fn blueprint_end_on_uses_only_visible_displacements() {
    let mut view = drawing();
    let offset = Vector3::new([
        uncertainty::terminal_zero(Real::zero()),
        Real::one(),
        Real::zero(),
    ]);
    let measure = dimension_z(
        Point3::origin(),
        Real::from(2).powi_i64(2048).unwrap(),
        offset,
    )
    .unwrap();
    annotate(&mut view, &measure, "end-on").unwrap();
    assert_eq!(view.edges.len(), 3);
    for edge in &view.edges[1..] {
        assert_eq!(edge.part_handle, "end-on");
        assert_eq!(edge.start.y, Real::zero());
        assert_eq!(edge.end.y, Real::one());
    }
}

/// Finite endpoints on opposite sides of the origin can overflow either span.
#[test]
fn blueprint_rejects_overflowing_view_box() {
    let huge = Real::from(2).powi_i64(1023).unwrap();
    for horizontal in [true, false] {
        let mut view = drawing();
        let edge = &mut view.edges[0];
        if horizontal {
            edge.start.x = -&huge;
            edge.end.x = huge.clone();
        } else {
            edge.start.y = -&huge;
            edge.end.y = huge.clone();
        }
        assert_eq!(
            export_blueprint_svg(&view).err(),
            Some(ValidationError::UnsupportedPrimitive {
                reason: "blueprint view box requires finite positive spans",
            })
        );
    }
}

/// A one-unit margin rounds away at large magnitudes. The box still needs width.
#[test]
fn blueprint_padding_survives_rounding() {
    let mut view = drawing();
    let huge = Real::from(2).powi_i64(1023).unwrap();
    view.edges[0].start.x = huge.clone();
    view.edges[0].end.x = huge;
    let svg = export_blueprint_svg(&view).unwrap();
    let spans: Vec<f64> = svg
        .split_once("viewBox=\"")
        .unwrap()
        .1
        .split('"')
        .next()
        .unwrap()
        .split_whitespace()
        .map(|v| v.parse().unwrap())
        .collect();
    assert_eq!(spans.len(), 4);
    assert!(spans.iter().all(|v| v.is_finite()));
    assert!(spans[2] > 0.0 && spans[3] > 0.0);
}

/// Suppressed geometry contributes neither conversion failures nor bounds.
#[test]
fn blueprint_rejects_unavailable_coordinates_only_for_drawable_edges() {
    let mut view = drawing();
    view.edges[0].end.x = Real::from(2).powi_i64(2048).unwrap();
    assert_eq!(
        export_blueprint_svg(&view).err(),
        Some(ValidationError::UnsupportedPrimitive {
            reason: "blueprint coordinate has no finite binary64 display value",
        })
    );
    view.edges[0].style = BlueprintEdgeStyle::Suppressed;
    assert_eq!(
        export_blueprint_svg(&view).unwrap(),
        "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 1 1\"></svg>\n"
    );
}

/// The common displacement must not enter the denominator of the label frame.
/// Its X coordinate can be undecided even though the drawing line is horizontal.
#[cfg(feature = "hershey-text")]
#[test]
fn blueprint_label_uses_unshifted_direction() {
    let mut view = drawing();
    let offset = Vector3::new([
        uncertainty::terminal_zero(Real::zero()),
        Real::one(),
        Real::zero(),
    ]);
    let measure = dimension_x(Point3::origin(), Real::one(), offset).unwrap();
    annotate(&mut view, &measure, "translated").unwrap();
    let labels = &view.edges[4..];
    assert!(!labels.is_empty());
    let mut ys = labels.iter().flat_map(|edge| [&edge.start.y, &edge.end.y]);
    let first = ys.next().unwrap();
    let (mut low, mut high) = (first, first);
    for y in ys {
        if y.certified_cmp_until(low, Real::DEFAULT_COMPARISON_FLOOR)
            .ordering()
            .unwrap()
            .is_lt()
        {
            low = y;
        }
        if y.certified_cmp_until(high, Real::DEFAULT_COMPARISON_FLOOR)
            .ordering()
            .unwrap()
            .is_gt()
        {
            high = y;
        }
    }
    // The horizontal line is at Y = 1 and the gap is 2.
    assert_eq!(low + high, Real::from(6));
}

/// Both extensions share a collapse decision. SVG converts each drawable
/// endpoint once, independent of any suppressed geometry in the same view.
#[cfg(feature = "dispatch-trace")]
#[test]
fn blueprint_decision_and_conversion_counts() {
    use hyperreal::dispatch_trace as trace;

    let mut view = drawing();
    view.edges[0].style = BlueprintEdgeStyle::Suppressed;
    let measure = dimension_z(Point3::origin(), Real::one(), Vector3::x()).unwrap();
    trace::reset();
    trace::with_recording(|| annotate(&mut view, &measure, "end-on")).unwrap();
    let rows = trace::take_trace();
    assert_eq!(rows.operation_count("hyperlimit", "point2_equal"), 2);
    assert_eq!(view.edges.len(), 3);

    trace::reset();
    let svg = trace::with_recording(|| export_blueprint_svg(&view)).unwrap();
    let rows = trace::take_trace();
    assert_eq!(svg.matches("<line ").count(), 2);
    assert_eq!(
        rows.path_count("hyperlattice_point", "export", "point2-to-f64-array-lossy"),
        4
    );
}

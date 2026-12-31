//! Fuzz selected predicate laws and report replay over bounded rational coordinates.
//!
//! Inputs decode four planar and five spatial points with i16 numerators and
//! denominators 1..=16. Most calls use APPROXIMATE_512; a separate planar
//! orientation call requires a certified STRICT decision on every generated
//! triple. Repeated circle and sphere sites require certified zero signs.
//! Retained triangle queries and a planar query with an unrelated collapse
//! hint must agree with certified direct locations under both policies.
//! The segment and triangle reports must retain identical plane events
//! for each rational segment and ordered triangle.
//! Even-odd reports must replay with certified decisions at the first
//! vertex and at the planar coordinates of the first spatial point.
//! The four spatial supports must certify containment of all five points and
//! retain the first extremizers found by an independent integer projection.
//! Both policies must certify plane/box extrema against all eight scaled
//! corners and recover the shared point for a collapsed box.
//! Most comparisons consume values only. Several laws and report checks run only
//! when a result decides, so matching uncertainty or a skipped branch is not a
//! completion witness. Sequential/parallel orientation and point-line batches also
//! compare complete outcomes. Fixed boundary/separation fixtures supplement the
//! generated configurations; this is not exhaustive public-API or input coverage.
//!
//! The typed libFuzzer macro rejects short/undecodable bytes, or writes diagnostics
//! and rejects input in RUST_LIBFUZZER_DEBUG_PATH mode. Otherwise its generated
//! inner runner calls predicate_invariants. The macro's initializer/input/runner
//! functions live inside an anonymous constant and do not all have attached docs.
//! The authored helper docs do not establish generated-item coverage.
//!
//! No independent whole-target work, memory, cancellation, or time limit is
//! enforced here. Run with external fuzz containment, for example the commands
//! in this fuzz workspace's README. This target asserts invariants and may panic
//! on a mismatch; merely compiling it does not demonstrate that the laws pass.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`")]
#![no_main]

use arbitrary::Arbitrary;
use hyperlimit::{
    BallIntersection, CoplanarProjection, LineSide, Plane3, Point2, Point3, PredicateOutcome,
    PredicatePolicy, SegmentPlaneRelation, Sign, SupportDop3, SupportDopPlaneRelation,
    SupportDopRelation, SupportSlab3, TriangleDegeneracy, classify_ball_sign,
    classify_ball3_intersection, classify_circle_line2, classify_circle_line2_batch,
    classify_circle_line2_batch_parallel, classify_circle_segment2, classify_circle_segment2_batch,
    classify_circle_segment2_batch_parallel, classify_coplanar_triangles,
    classify_halfspace_feasibility3, classify_homogeneous_point_plane, classify_interval_sign,
    classify_plane_aabb3_report, classify_point_convex_planes3, classify_point_convex_polygon2,
    classify_point_line, classify_point_line_batch, classify_point_line_batch_parallel,
    classify_point_ring_even_odd, classify_point_ring_even_odd_report,
    classify_ray_triangle3_intersection, classify_ray_triangle3_intersection_batch,
    classify_ray_triangle3_intersection_batch_parallel, classify_ray_triangle3_intersection_report,
    classify_segment_triangle3_intersection, classify_segment_triangle3_intersection_batch,
    classify_segment_triangle3_intersection_batch_parallel,
    classify_segment_triangle3_intersection_report, classify_segment3_intersection,
    classify_segment3_intersection_batch, classify_segment3_intersection_batch_parallel,
    classify_triangle_triangle3, classify_triangle3_degeneracy,
    compare_point_aabb3_distance_squared, compare_point_line3_distance_squared,
    compare_point_plane_distance_squared, compare_point_segment3_distance_squared,
    incircle2 as incircle2d, incircle2_evidence,
    incircle2_with_evidence as incircle2d_with_evidence, insphere3 as insphere3d,
    insphere3_evidence, insphere3_with_evidence as insphere3d_with_evidence,
    intersect_segment_with_oriented_plane, intersect_three_planes, intersect_two_planes,
    orient2 as orient2d, orient2_batch as orient2d_batch,
    orient2_batch_parallel as orient2d_batch_parallel, projected_line_parameter3,
    projected_segment_parameter3,
};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;
#[path = "../../tests/support/certified.rs"]
mod receipt;
use receipt::certified;

/// Policy permitting the approximate terminal for most target calls, including rational fixtures.
const APPROX: PredicatePolicy = PredicatePolicy::APPROXIMATE_512;

/// Two independently encoded rational coordinates for planar predicate fixtures.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct RawPoint {
    /// Signed i16 numerator of the x coordinate.
    x_num: i16,
    /// Byte reduced modulo 16, then incremented, to give the x denominator.
    x_den: u8,
    /// Signed i16 numerator of the y coordinate.
    y_num: i16,
    /// Byte reduced modulo 16, then incremented, to give the y denominator.
    y_den: u8,
}

impl RawPoint {
    /// Convert both components exactly using the target's positive-denominator recipe.
    fn into_point(self) -> Point2 {
        Point2::new(
            rational(self.x_num, self.x_den),
            rational(self.y_num, self.y_den),
        )
    }
}

/// Three independently encoded rational coordinates for spatial predicate fixtures.
///
/// Conversion uses i16 numerators and positive denominators 1..=16 without
/// primitive-float ingress. This specifies inputs, not the selected proof path.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct RawPoint3 {
    /// Signed i16 numerator of the x coordinate.
    x_num: i16,
    /// Byte reduced modulo 16, then incremented, to give the x denominator.
    x_den: u8,
    /// Signed i16 numerator of the y coordinate.
    y_num: i16,
    /// Byte reduced modulo 16, then incremented, to give the y denominator.
    y_den: u8,
    /// Signed i16 numerator of the z coordinate.
    z_num: i16,
    /// Byte reduced modulo 16, then incremented, to give the z denominator.
    z_den: u8,
}

impl RawPoint3 {
    /// Scale x, y, z and x+y+z by lcm(1,...,16) independently of Real arithmetic.
    /// The sum has magnitude at most 3 × 32768 × 720720, well within i64.
    fn scaled_projections(self) -> [i64; 4] {
        let scale = |num: i16, den: u8| i64::from(num) * (720_720 / (1 + i64::from(den % 16)));
        let x = scale(self.x_num, self.x_den);
        let y = scale(self.y_num, self.y_den);
        let z = scale(self.z_num, self.z_den);
        [x, y, z, x + y + z]
    }

    /// Convert all three components exactly using the target's positive-denominator recipe.
    fn into_point(self) -> Point3 {
        Point3::new(
            rational(self.x_num, self.x_den),
            rational(self.y_num, self.y_den),
            rational(self.z_num, self.z_den),
        )
    }
}

/// Four planar and five spatial byte-derived points, reused across the invariant families.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct Input {
    /// Planar orientation/circle site, ring vertex and query, and center of fixed translated contacts.
    a: RawPoint,
    /// Second planar orientation/circle site, line endpoint, and ring vertex.
    b: RawPoint,
    /// Third planar orientation/circle site, sidedness query, and ring vertex.
    c: RawPoint,
    /// Planar circle query, second line query, ring vertex, and lifted-triangle site.
    d: RawPoint,
    /// First spatial site; shared segment/ray origin, triangle vertex, and pinned halfspace point.
    p: RawPoint3,
    /// Second spatial site and segment endpoint; sets the ray direction from p.
    q: RawPoint3,
    /// Third spatial site, second segment start, and oriented-plane/triangle vertex.
    r: RawPoint3,
    /// Fourth spatial site, second segment end, triangle vertex, and segment/plane-event start.
    s: RawPoint3,
    /// Sphere query, segment/plane-event end, and fifth support-DOP witness.
    t: RawPoint3,
}

fuzz_target!(|input: Input| {
    predicate_invariants(input);
});

/// Exercise value symmetries, retained evidence, report replay, and selected exact fixtures.
///
/// Orientation uses cyclic/swapped triples, scalar and batch paths, and a strict
/// cross-check. Ring reversal, report classification and replay require
/// certified results for an existing vertex and a separate rational query.
/// Both direct and indexed replay use the original traversal. Repeated circle/sphere
/// sites must certify zero. Under both policies retained signs must agree
/// with direct certified signs. Lifted coefficients must be rational with
/// known zero statuses. Both uniform and mixed signs
/// require certified rational endpoint decisions.
///
/// Spatial checks enumerate the values of x−2y+4z+r.z over the box
/// spanned by p and q. They recover coordinate-plane intersections, reverse segment
/// inputs, and verify endpoint zero distances and point-sized sphere/AABB contacts.
/// Segment/ray triangle fixtures share the origin with a triangle vertex: their
/// incidence assertion is specific to that configuration. Segment and ray reports
/// must decide and replay with certified receipts. Degeneracy must decide. Segment/plane and
/// coplanar records must validate, with crossing candidates checked where applicable.
/// The projected relation must decide exactly, including degenerate triples.
/// Lifted triangle pairs lie in z=0, and swapped relations are compared if decided.
///
/// Fixed fixtures check half parameters, zero-radius circle contacts, square/cube
/// boundary points, unit-DOP boundary/separation, and feasible/infeasible coordinate
/// halfspaces. Both unit-DOP report families require certified source replay.
/// Generated support DOPs must certify source containment. Integer projections
/// determine the first minimum and maximum indices, including ties. Replaying
/// each indexed point must recover its exact stored projection.
///
/// Many branches permit Unknown by skipping checks; most compare values without
/// certainty receipts. Panics on failed expectations/assertions or an underlying
/// invariant failure. There is no target-wide resource/cancellation budget.
fn predicate_invariants(input: Input) {
    let a = input.a.into_point();
    let b = input.b.into_point();
    let c = input.c.into_point();
    let d = input.d.into_point();
    let p = input.p.into_point();
    let q = input.q.into_point();
    let r = input.r.into_point();
    let s = input.s.into_point();
    let t = input.t.into_point();

    let abc = orient2d(&a, &b, &c, APPROX);
    let bca = orient2d(&b, &c, &a, APPROX);
    let bac = orient2d(&b, &a, &c, APPROX);

    let sign = certified(abc);
    assert_eq!(
        certified(bca),
        sign,
        "cyclic orientation should preserve sign"
    );
    assert_eq!(
        certified(bac),
        sign.reversed(),
        "swapping two vertices should reverse sign"
    );

    let batch_cases = [
        (a.clone(), b.clone(), c.clone()),
        (b.clone(), a.clone(), c.clone()),
    ];
    let batch = orient2d_batch(&batch_cases, APPROX);
    assert_eq!(orient2d_batch_parallel(&batch_cases, APPROX), batch);
    assert_eq!(batch[0].value(), orient2d(&a, &b, &c, APPROX).value());
    assert_eq!(batch[1].value(), orient2d(&b, &a, &c, APPROX).value());

    let line_side = classify_point_line(&a, &b, &c, APPROX).value();
    if let Some(sign) = orient2d(&a, &b, &c, APPROX).value() {
        assert_eq!(line_side, Some(LineSide::from(sign)));
    }

    let ring = [a.clone(), b.clone(), c.clone(), d.clone()];
    let reversed_ring = [d.clone(), c.clone(), b.clone(), a.clone()];
    let projected = Point2::new(p.x.clone(), p.y.clone());
    let indexed = hyperlimit::RingView::indexed(&reversed_ring, &[3, 2, 1, 0]).unwrap();
    for query in [&a, &projected] {
        let location = certified(classify_point_ring_even_odd(&ring, query, APPROX));
        assert_eq!(
            certified(classify_point_ring_even_odd(&reversed_ring, query, APPROX)),
            location,
            "even-odd point/ring classification must be invariant under ring reversal"
        );
        let report = certified(classify_point_ring_even_odd_report(&ring, query, APPROX));
        assert_eq!(
            report.location, location,
            "even-odd report relation must match scalar classifier"
        );
        for view in [hyperlimit::RingView::direct(&ring), indexed] {
            certified(report.replay(view, query, APPROX))
                .expect("even-odd ring report must replay against exact sources");
        }
    }

    let orientation = hyperlimit::line2_orientation(&a, &b);
    assert_eq!(
        hyperlimit::classify_point_line_with_orientation(&orientation, &c, APPROX).value(),
        line_side
    );

    let query = hyperlimit::line2_orientation_query(&c);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        assert_eq!(
            hyperlimit::classify_point_line_with_orientation_and_query(
                &orientation,
                &query,
                policy
            ),
            hyperlimit::classify_point_line_with_orientation(&orientation, &c, policy),
        );
        assert_eq!(
            hyperlimit::classify_point_segment_with_orientation_and_query(
                &orientation,
                &query,
                policy
            ),
            hyperlimit::classify_point_segment_with_orientation(&orientation, &c, policy),
        );
    }

    let line_batch_cases = [
        (a.clone(), b.clone(), c.clone()),
        (a.clone(), b.clone(), d.clone()),
    ];
    let line_batch = classify_point_line_batch(&line_batch_cases, APPROX);
    assert_eq!(
        classify_point_line_batch_parallel(&line_batch_cases, APPROX),
        line_batch
    );
    assert_eq!(
        line_batch[0].value(),
        classify_point_line(&a, &b, &c, APPROX).value()
    );
    assert_eq!(
        line_batch[1].value(),
        classify_point_line(&a, &b, &d, APPROX).value()
    );

    // Repeating a determinant row forces zero even if the sites fail
    // to determine a unique circle or sphere.
    assert_decided_zero(incircle2d(&a, &b, &c, &a, APPROX));
    assert_decided_zero(incircle2d(&a, &b, &c, &b, APPROX));
    assert_decided_zero(incircle2d(&a, &b, &c, &c, APPROX));
    assert_decided_zero(insphere3d(&p, &q, &r, &s, &p, APPROX));
    assert_decided_zero(insphere3d(&p, &q, &r, &s, &q, APPROX));
    assert_decided_zero(insphere3d(&p, &q, &r, &s, &r, APPROX));
    assert_decided_zero(insphere3d(&p, &q, &r, &s, &s, APPROX));

    let collapse_hint = hyperlimit::triangle2_facts(&a, &b, &a);
    let planar = hyperlimit::triangle2_orientation(&a, &b, &c, PredicatePolicy::STRICT);
    let spatial = hyperlimit::triangle3_orientation(&p, &q, &r, APPROX);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let location = certified(hyperlimit::classify_point_triangle(&a, &b, &c, &d, policy));
        assert_eq!(
            certified(hyperlimit::classify_point_triangle_with_orientation(
                &planar, &d, policy
            )),
            location
        );
        assert_eq!(
            certified(hyperlimit::classify_point_triangle_with_facts(
                &a,
                &b,
                &c,
                &d,
                collapse_hint,
                policy
            )),
            location
        );
        assert_eq!(
            certified(hyperlimit::classify_point_triangle3_with_orientation(
                &spatial, &s, policy
            )),
            certified(hyperlimit::classify_point_triangle3(&p, &q, &r, &s, policy))
        );
    }

    let incircle_evidence = incircle2_evidence(&a, &b, &c);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let evidence = &incircle_evidence;
        assert_eq!(
            certified(incircle2d_with_evidence(evidence, &d, policy)),
            certified(incircle2d(&a, &b, &c, &d, policy)),
            "retained incircle evidence must agree with the scalar predicate"
        );
        for site in evidence.sites() {
            assert_eq!(
                certified(incircle2d_with_evidence(evidence, site, policy)),
                Sign::Zero
            );
        }
    }
    assert!(
        incircle_evidence
            .coefficient_facts()
            .coefficient_exact
            .all_exact_rational,
        "rational fuzz sites must produce exact rational lifted-circle coefficients"
    );
    assert_eq!(
        incircle_evidence
            .coefficient_facts()
            .coefficient_unknown_zero_count(),
        0,
        "rational lifted-circle coefficients should have decidable zero status"
    );

    let insphere_evidence = insphere3_evidence(&p, &q, &r, &s);
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let evidence = &insphere_evidence;
        assert_eq!(
            certified(insphere3d_with_evidence(evidence, &t, policy)),
            certified(insphere3d(&p, &q, &r, &s, &t, policy)),
            "retained insphere evidence must agree with the scalar predicate"
        );
        for site in evidence.sites() {
            assert_eq!(
                certified(insphere3d_with_evidence(evidence, site, policy)),
                Sign::Zero
            );
        }
    }
    assert!(
        insphere_evidence
            .coefficient_facts()
            .coefficient_exact
            .all_exact_rational,
        "rational fuzz sites must produce exact rational lifted-sphere coefficients"
    );
    assert_eq!(
        insphere_evidence
            .coefficient_facts()
            .coefficient_unknown_zero_count(),
        0,
        "rational lifted-sphere coefficients should have decidable zero status"
    );

    let interval = classify_interval_sign(&a.x, &b.x, APPROX);
    let ax_sign = sign_of_rational(&a.x);
    let bx_sign = sign_of_rational(&b.x);
    assert_eq!(certified(interval), (ax_sign == bx_sign).then_some(ax_sign));

    let radius = rational((input.a.x_num.unsigned_abs() % 7) as i16, input.a.x_den);
    let ball = classify_ball_sign(&a.x, &radius, APPROX).expect("nonnegative rational radius");
    let lower = a.x.clone() - radius.clone();
    let upper = a.x.clone() + radius;
    let lo = sign_of_rational(&lower);
    let hi = sign_of_rational(&upper);
    assert_eq!(certified(ball), (lo == hi).then_some(lo));
    assert_eq!(
        ball,
        classify_interval_sign(&lower, &upper, APPROX),
        "ball and interval must agree on both sign and certainty"
    );

    let strict = hyperlimit::orient2(&a, &b, &c, PredicatePolicy::STRICT);
    assert_eq!(certified(strict), sign);

    let common_a = common_scale_point3(input.p.x_num, input.p.y_num, input.p.z_num);
    let common_b = common_scale_point3(input.q.x_num, input.q.y_num, input.q.z_num);
    let common_c = common_scale_point3(input.r.x_num, input.r.y_num, input.r.z_num);
    let common_d = common_scale_point3(input.s.x_num, input.s.y_num, input.s.z_num);
    let common = hyperlimit::orient3(&common_a, &common_b, &common_c, &common_d, APPROX);
    let swapped = hyperlimit::orient3(&common_b, &common_a, &common_c, &common_d, APPROX);
    if let (Some(sign), Some(swapped)) = (common.value(), swapped.value()) {
        // These generated points all use one unreduced prime denominator, so
        // they cover the common-scale rational-vector regime before scalar
        // expansion. The public invariant remains purely
        // predicate-level: swapping two vertices reverses the certified
        // tetrahedron orientation sign.
        assert_eq!(sign.reversed(), swapped);
    }

    let x_plane = coordinate_plane(0, &p.x);
    let y_plane = coordinate_plane(1, &p.y);
    let z_plane = coordinate_plane(2, &p.z);
    let homogeneous = intersect_three_planes(&x_plane, &y_plane, &z_plane);
    assert_eq!(
        homogeneous.to_affine_point().ok(),
        Some(p.clone()),
        "coordinate-plane triple should recover the generated rational point"
    );
    for plane in [&x_plane, &y_plane, &z_plane] {
        assert_eq!(
            classify_homogeneous_point_plane(&homogeneous, plane, APPROX).value(),
            Some(true),
            "homogeneous intersection point must satisfy each source plane"
        );
    }
    let line = intersect_two_planes(&x_plane, &y_plane);
    assert_eq!(
        line.intersect_plane(&z_plane),
        homogeneous,
        "two-plane line plus third-plane intersection should match direct plane triple"
    );

    let segment_relation = classify_segment3_intersection(&p, &q, &r, &s, APPROX).value();
    let segment_batch_cases = [(p.clone(), q.clone(), r.clone(), s.clone())];
    assert_eq!(
        classify_segment3_intersection_batch(&segment_batch_cases, APPROX)[0].value(),
        segment_relation,
        "3D segment batch relation must match scalar relation"
    );
    assert_eq!(
        classify_segment3_intersection_batch_parallel(&segment_batch_cases, APPROX)[0].value(),
        segment_relation,
        "parallel 3D segment batch relation must match scalar relation"
    );
    assert_eq!(
        segment_relation,
        classify_segment3_intersection(&r, &s, &p, &q, APPROX).value(),
        "3D segment intersection classification must be symmetric under segment exchange"
    );
    assert_eq!(
        segment_relation,
        classify_segment3_intersection(&q, &p, &r, &s, APPROX).value(),
        "3D segment intersection classification must be invariant under endpoint reversal"
    );

    let zero = Real::from(0);
    assert_eq!(
        compare_point_line3_distance_squared(&p, &p, &q, &zero, APPROX).value(),
        Some(core::cmp::Ordering::Equal),
        "a source endpoint has zero squared distance to its generated line"
    );
    assert_eq!(
        compare_point_segment3_distance_squared(&p, &p, &q, &zero, APPROX).value(),
        Some(core::cmp::Ordering::Equal),
        "a source endpoint has zero squared distance to its generated segment"
    );
    assert_eq!(
        compare_point_plane_distance_squared(&p, &z_plane, &zero, APPROX).value(),
        Some(core::cmp::Ordering::Equal),
        "a coordinate-plane source point has zero squared distance to its plane"
    );
    assert_eq!(
        classify_ball3_intersection(&p, &zero, &p, &zero, APPROX)
            .unwrap()
            .value(),
        Some(BallIntersection::ExternalContact),
        "equal zero-radius balls touch exactly at their shared center"
    );
    assert_eq!(
        compare_point_aabb3_distance_squared(&p, &p, &p, &zero, APPROX).value(),
        Some(core::cmp::Ordering::Equal),
        "zero-volume AABB and zero-radius sphere touch exactly at their shared point"
    );
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let report = certified(classify_plane_aabb3_report(&z_plane, &p, &p, policy));
        assert_eq!(
            report.support_points.as_ref(),
            Some(&[p.clone(), p.clone()])
        );
        assert_eq!(
            report.validate_against_sources(&z_plane, &p, &p, policy),
            PredicateOutcome::decided(
                Ok(()),
                hyperlimit::Certainty::Exact,
                hyperlimit::Escalation::Exact
            ),
            "point-sized AABB plane report must replay exact support extrema"
        );
        assert_eq!(
            report.relation,
            hyperlimit::PlaneAabbRelation::Intersecting,
            "point-sized AABB on its coordinate plane must intersect"
        );
    }

    let ray_direction = Point3::new(&q.x - &p.x, &q.y - &p.y, &q.z - &p.z);
    let segment_triangle =
        classify_segment_triangle3_intersection(&p, &q, &p, &r, &s, APPROX).value();
    let ray_triangle =
        classify_ray_triangle3_intersection(&p, &ray_direction, &p, &r, &s, APPROX).value();
    let segment_triangle_batch = [(p.clone(), q.clone(), p.clone(), r.clone(), s.clone())];
    assert_eq!(
        classify_segment_triangle3_intersection_batch(&segment_triangle_batch, APPROX)[0].value(),
        segment_triangle,
        "segment/triangle batch relation must match scalar relation"
    );
    assert_eq!(
        classify_segment_triangle3_intersection_batch_parallel(&segment_triangle_batch, APPROX)[0]
            .value(),
        segment_triangle,
        "parallel segment/triangle batch relation must match scalar relation"
    );
    let ray_triangle_batch = [(
        p.clone(),
        ray_direction.clone(),
        p.clone(),
        r.clone(),
        s.clone(),
    )];
    assert_eq!(
        classify_ray_triangle3_intersection_batch(&ray_triangle_batch, APPROX)[0].value(),
        ray_triangle,
        "ray/triangle batch relation must match scalar relation"
    );
    assert_eq!(
        classify_ray_triangle3_intersection_batch_parallel(&ray_triangle_batch, APPROX)[0].value(),
        ray_triangle,
        "parallel ray/triangle batch relation must match scalar relation"
    );
    if let Some(segment_relation) = segment_triangle {
        assert_eq!(
            ray_triangle.map(|relation| relation.may_intersect()),
            Some(segment_relation.may_intersect()),
            "segment and forward ray at a triangle vertex must retain the same contact candidate"
        );
    }
    {
        let report = certified(classify_segment_triangle3_intersection_report(
            &p, &q, &p, &r, &s, APPROX,
        ))
        .unwrap();
        assert_eq!(
            Some(report.relation),
            segment_triangle,
            "segment/triangle report relation must match scalar classifier"
        );
        certified(report.validate_against_sources(&p, &q, &p, &r, &s, APPROX))
            .expect("segment/triangle report must replay against exact sources");
        if report.relation.may_intersect()
            && report.relation != hyperlimit::SegmentTriangleIntersection::Coplanar
        {
            assert!(
                report.has_candidate_point(),
                "non-coplanar segment/triangle contacts must retain a candidate point"
            );
        }
    }
    {
        let report = certified(classify_ray_triangle3_intersection_report(
            &p,
            &ray_direction,
            &p,
            &r,
            &s,
            APPROX,
        ));
        assert_eq!(
            Some(report.relation),
            ray_triangle,
            "ray/triangle report relation must match scalar classifier"
        );
        certified(report.validate_against_sources(&p, &ray_direction, &p, &r, &s, APPROX))
            .expect("ray/triangle report must replay against exact sources");
        if report.relation.may_intersect()
            && report.relation != hyperlimit::RayTriangleIntersection::Coplanar
        {
            assert!(
                report.has_candidate_point(),
                "non-coplanar ray/triangle contacts must retain a candidate point"
            );
        }
    }

    let triangle_degeneracy = classify_triangle3_degeneracy(&p, &q, &r, APPROX);
    assert!(
        matches!(
            triangle_degeneracy,
            PredicateOutcome::Decided {
                value: TriangleDegeneracy::NonDegenerate | TriangleDegeneracy::Degenerate,
                ..
            }
        ),
        "rational 3D triangle degeneracy should be exactly decided"
    );

    let segment_plane = intersect_segment_with_oriented_plane(&p, &q, &r, &s, &t, APPROX);
    let report = certified(classify_segment_triangle3_intersection_report(
        &s, &t, &p, &q, &r, APPROX,
    ))
    .unwrap();
    assert_eq!(segment_plane, report.plane_event);
    certified(segment_plane.validate(APPROX))
        .expect("segment/plane event must be internally coherent");
    certified(segment_plane.validate_against_sources(&p, &q, &r, &s, &t, APPROX))
        .expect("segment/plane event must replay against its source points");
    if certified(segment_plane.relation).unwrap() == SegmentPlaneRelation::ProperCrossing {
        assert!(
            segment_plane.point.is_some() && segment_plane.parameter_ratio.is_some(),
            "proper segment/plane crossings must retain exact construction data"
        );
    }

    let lifted = [
        Point3::new(a.x.clone(), a.y.clone(), 0.into()),
        Point3::new(b.x.clone(), b.y.clone(), 0.into()),
        Point3::new(c.x.clone(), c.y.clone(), 0.into()),
        Point3::new(d.x.clone(), d.y.clone(), 0.into()),
        Point3::new(&a.x + &Real::from(1), a.y.clone(), 0.into()),
        Point3::new(a.x.clone(), &a.y + &Real::from(1), 0.into()),
    ];
    let coplanar = classify_coplanar_triangles(&lifted, [0, 1, 2], [3, 4, 5], APPROX)
        .expect("six points cover both triples");
    assert_eq!(coplanar.certainty, hyperlimit::Certainty::Exact);
    assert!(!matches!(
        coplanar.relation,
        hyperlimit::CoplanarTriangleRelation::Unknown(_)
    ));
    coplanar
        .validate_against_sources(&lifted, [0, 1, 2], [3, 4, 5], APPROX)
        .expect("coplanar classifier must validate and replay");
    if let Some(tri_tri) = classify_triangle_triangle3(
        &lifted[0], &lifted[1], &lifted[2], &lifted[3], &lifted[4], &lifted[5], APPROX,
    )
    .value()
    {
        tri_tri
            .validate_against_triangles(
                [&lifted[0], &lifted[1], &lifted[2]],
                [&lifted[3], &lifted[4], &lifted[5]],
                APPROX,
            )
            .expect("triangle/triangle report must replay against exact sources");
        let swapped = classify_triangle_triangle3(
            &lifted[3], &lifted[4], &lifted[5], &lifted[0], &lifted[1], &lifted[2], APPROX,
        )
        .value()
        .expect("swapped exact triangle pair should decide");
        assert_eq!(
            tri_tri.relation, swapped.relation,
            "triangle/triangle relation must be symmetric under pair exchange"
        );
    }

    let exact_half = (Real::from(1) / &Real::from(2)).expect("half is rational");
    assert_eq!(
        certified(projected_segment_parameter3(
            &Point3::new(2.into(), 0.into(), 0.into()),
            &Point3::new(0.into(), 0.into(), 0.into()),
            &Point3::new(4.into(), 0.into(), 0.into()),
            CoplanarProjection::Xy,
            APPROX
        ))
        .unwrap(),
        exact_half.clone(),
        "projected segment parameter should preserve exact affine ratios"
    );
    assert_eq!(
        certified(projected_line_parameter3(
            &Point3::new(0.into(), (-2).into(), 0.into()),
            &Point3::new(0.into(), 2.into(), 0.into()),
            &Point3::new((-1).into(), 0.into(), 0.into()),
            &Point3::new(1.into(), 0.into(), 0.into()),
            CoplanarProjection::Xy,
            APPROX
        ))
        .unwrap(),
        exact_half,
        "projected line crossing parameter should preserve determinant ratios"
    );

    let unit_x_from_a = Point2::new(&a.x + &Real::from(1), a.y.clone());
    assert_eq!(
        classify_circle_line2(&a, &zero, &a, &unit_x_from_a, APPROX)
            .unwrap()
            .value(),
        Some(hyperlimit::CircleLineRelation::Tangent),
        "zero-radius circle centered on a nondegenerate line has one boundary contact"
    );
    let circle_line_batch = [(a.clone(), zero.clone(), a.clone(), unit_x_from_a.clone())];
    assert_eq!(
        classify_circle_line2_batch(&circle_line_batch, APPROX)[0],
        classify_circle_line2(&a, &zero, &a, &unit_x_from_a, APPROX),
        "circle/line batch relation must match scalar relation"
    );
    assert_eq!(
        classify_circle_line2_batch_parallel(&circle_line_batch, APPROX)[0],
        classify_circle_line2(&a, &zero, &a, &unit_x_from_a, APPROX),
        "parallel circle/line batch relation must match scalar relation"
    );
    assert_eq!(
        classify_circle_segment2(&a, &zero, &a, &a, APPROX)
            .unwrap()
            .value(),
        Some(hyperlimit::CircleSegmentRelation::BoundaryPoint),
        "zero-radius circle and degenerate segment at the center touch exactly once"
    );
    let circle_segment_batch = [(a.clone(), zero.clone(), a.clone(), a.clone())];
    assert_eq!(
        classify_circle_segment2_batch(&circle_segment_batch, APPROX)[0],
        classify_circle_segment2(&a, &zero, &a, &a, APPROX),
        "circle/segment batch relation must match scalar relation"
    );
    assert_eq!(
        classify_circle_segment2_batch_parallel(&circle_segment_batch, APPROX)[0],
        classify_circle_segment2(&a, &zero, &a, &a, APPROX),
        "parallel circle/segment batch relation must match scalar relation"
    );

    let unit_square = vec![
        Point2::new(0.into(), 0.into()),
        Point2::new(1.into(), 0.into()),
        Point2::new(1.into(), 1.into()),
        Point2::new(0.into(), 1.into()),
    ];
    assert_eq!(
        classify_point_convex_polygon2(&unit_square, &Point2::new(0.into(), 0.into()), APPROX)
            .value(),
        Some(hyperlimit::ConvexPointLocation::Boundary),
        "convex polygon composition must retain exact boundary points"
    );
    let unit_cube_planes = vec![
        Plane3::new(Point3::new((-1).into(), 0.into(), 0.into()), 0.into()),
        Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), (-1).into()),
        Plane3::new(Point3::new(0.into(), (-1).into(), 0.into()), 0.into()),
        Plane3::new(Point3::new(0.into(), 1.into(), 0.into()), (-1).into()),
        Plane3::new(Point3::new(0.into(), 0.into(), (-1).into()), 0.into()),
        Plane3::new(Point3::new(0.into(), 0.into(), 1.into()), (-1).into()),
    ];
    assert_eq!(
        classify_point_convex_planes3(
            &unit_cube_planes,
            &Point3::new(0.into(), 0.into(), 0.into()),
            APPROX
        )
        .value(),
        Some(hyperlimit::ConvexPointLocation::Boundary),
        "convex plane composition must retain exact boundary points"
    );

    let dop_axes = [
        Point3::new(1.into(), 0.into(), 0.into()),
        Point3::new(0.into(), 1.into(), 0.into()),
        Point3::new(0.into(), 0.into(), 1.into()),
        Point3::new(1.into(), 1.into(), 1.into()),
    ];
    let dop_points = [p.clone(), q.clone(), r.clone(), s.clone(), t.clone()];
    let dop = certified(SupportDop3::from_points(&dop_axes, &dop_points, APPROX));
    assert_eq!(dop.source_point_count(), dop_points.len());
    assert_eq!(dop.slabs().len(), dop_axes.len());
    for point in &dop_points {
        assert!(
            certified(dop.classify_point(point, APPROX)).is_inside_or_boundary(),
            "support k-DOP built from exact points must contain every source witness"
        );
    }
    let projections =
        [input.p, input.q, input.r, input.s, input.t].map(RawPoint3::scaled_projections);
    // Each scaled value has magnitude at most 8 × 32768 × 720720.
    let values = (0_usize..8).map(|mask| {
        projections[mask & 1][0] - 2 * projections[(mask >> 1) & 1][1]
            + 4 * projections[(mask >> 2) & 1][2]
            + projections[2][2]
    });
    let lo = values.clone().min().unwrap();
    let hi = values.max().unwrap();
    let plane = Plane3::new(Point3::new(1.into(), (-2).into(), 4.into()), r.z.clone());
    for policy in [PredicatePolicy::STRICT, APPROX] {
        let report = certified(classify_plane_aabb3_report(&plane, &p, &q, policy));
        assert_eq!(report.lower_value, Rational::fraction(lo, 720_720).unwrap());
        assert_eq!(report.upper_value, Rational::fraction(hi, 720_720).unwrap());
        let expected = if hi < 0 {
            hyperlimit::PlaneAabbRelation::Below
        } else if lo > 0 {
            hyperlimit::PlaneAabbRelation::Above
        } else {
            hyperlimit::PlaneAabbRelation::Intersecting
        };
        assert_eq!(report.relation, expected);
        assert!(report.support_points.is_some());
        certified(report.validate_against_sources(&plane, &p, &q, policy)).unwrap();
    }
    for (axis, slab) in dop.slabs().iter().enumerate() {
        assert_eq!(slab.axis, dop_axes[axis]);
        let min = (0..projections.len())
            .min_by_key(|&i| projections[i][axis])
            .unwrap();
        let max = (0..projections.len())
            .min_by_key(|&i| -projections[i][axis])
            .unwrap();
        assert_eq!(slab.min_witness, Some(min));
        assert_eq!(slab.max_witness, Some(max));
        assert_eq!(
            slab.project_point(&dop_points[min]),
            slab.min,
            "min support witness projection must replay exactly"
        );
        assert_eq!(
            slab.project_point(&dop_points[max]),
            slab.max,
            "max support witness projection must replay exactly"
        );
    }

    let unit_dop = SupportDop3::from_slabs(vec![
        SupportSlab3::new(
            Point3::new(1.into(), 0.into(), 0.into()),
            0.into(),
            1.into(),
        ),
        SupportSlab3::new(
            Point3::new(0.into(), 1.into(), 0.into()),
            0.into(),
            1.into(),
        ),
        SupportSlab3::new(
            Point3::new(0.into(), 0.into(), 1.into()),
            0.into(),
            1.into(),
        ),
    ]);
    for (min_x, expected) in [
        (1, SupportDopRelation::BoundaryTouch),
        (2, SupportDopRelation::Separated),
    ] {
        let min = Point3::new(min_x.into(), 0.into(), 0.into());
        let max = Point3::new((min_x + 1).into(), 1.into(), 1.into());
        assert_eq!(
            certified(unit_dop.classify_aabb3(&min, &max, APPROX)),
            expected
        );
        let report = certified(unit_dop.classify_aabb3_report(&min, &max, APPROX));
        assert_eq!(report.relation, expected);
        if expected == SupportDopRelation::Separated {
            assert_eq!(report.terminal_slab, Some(0));
        }
        certified(report.replay(Some((&unit_dop, &min, &max)), APPROX)).unwrap();
    }
    for (offset, expected) in [
        (-1, SupportDopPlaneRelation::Intersecting),
        (-2, SupportDopPlaneRelation::Below),
    ] {
        let plane = Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), offset.into());
        let report = certified(unit_dop.classify_plane3_report(&plane, APPROX));
        assert_eq!(report.relation, expected);
        certified(report.replay(Some((&unit_dop, &plane)), APPROX)).unwrap();
    }

    let fixed_point_halfspaces = vec![
        Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), -&p.x),
        Plane3::new(Point3::new((-1).into(), 0.into(), 0.into()), p.x.clone()),
        Plane3::new(Point3::new(0.into(), 1.into(), 0.into()), -&p.y),
        Plane3::new(Point3::new(0.into(), (-1).into(), 0.into()), p.y.clone()),
        Plane3::new(Point3::new(0.into(), 0.into(), 1.into()), -&p.z),
        Plane3::new(Point3::new(0.into(), 0.into(), (-1).into()), p.z.clone()),
    ];
    let feasibility = certified(classify_halfspace_feasibility3(
        &fixed_point_halfspaces,
        APPROX,
    ));
    assert!(feasibility.is_feasible());
    assert_eq!(feasibility.witness.as_ref(), Some(&p));
    assert!(certified(
        feasibility.validate_against_planes(&fixed_point_halfspaces, APPROX)
    ));
    let impossible_halfspaces = vec![
        Plane3::new(Point3::new(1.into(), 0.into(), 0.into()), 1.into()),
        Plane3::new(Point3::new((-1).into(), 0.into(), 0.into()), 0.into()),
    ];
    let report = certified(classify_halfspace_feasibility3(
        &impossible_halfspaces,
        APPROX,
    ));
    assert_eq!(report.status, hyperlimit::HalfspaceFeasibility::Infeasible);
    assert!(report.infeasibility_certificate.is_some());
    assert!(certified(
        report.validate_against_planes(&impossible_halfspaces, APPROX)
    ));
}

/// Convert an i16 numerator and byte-modulo-16-plus-one denominator to an exact Real.
///
/// The denominator is always in 1..=16, justifying the constructor expect.
fn rational(numerator: i16, denominator_byte: u8) -> Real {
    let denominator = u64::from(denominator_byte % 16) + 1;
    Rational::fraction(i64::from(numerator), denominator)
        .expect("positive generated denominator")
        .into()
}

/// Map three i16 values to fractions with numerators 1..=16 and common denominator 17.
///
/// Each numerator is coprime to the prime denominator, preserving denominator 17
/// in reduced form and exercising shared rational scale in spatial orientation.
fn common_scale_point3(x: i16, y: i16, z: i16) -> Point3 {
    /// Map any i16 to 1..=16 using Euclidean remainder modulo 16, then adding one.
    fn positive_numerator(value: i16) -> i64 {
        i64::from(value).rem_euclid(16) + 1
    }

    Point3::new(
        Rational::fraction(positive_numerator(x), 17)
            .expect("prime denominator")
            .into(),
        Rational::fraction(positive_numerator(y), 17)
            .expect("prime denominator")
            .into(),
        Rational::fraction(positive_numerator(z), 17)
            .expect("prime denominator")
            .into(),
    )
}

/// Construct the plane x_axis = coordinate with a positive unit coordinate normal.
///
/// The stored offset is minus coordinate, so the plane equation is normal dot
/// point + offset = 0. Panics for an axis outside 0..=2; call sites use fixed axes.
fn coordinate_plane(axis: usize, coordinate: &Real) -> Plane3 {
    let normal = match axis {
        0 => Point3::new(1.into(), 0.into(), 0.into()),
        1 => Point3::new(0.into(), 1.into(), 0.into()),
        2 => Point3::new(0.into(), 0.into(), 1.into()),
        _ => unreachable!("fuzz helper only builds 3D coordinate planes"),
    };
    Plane3::new(normal, -coordinate)
}

/// Repeated rational sites give a certified zero determinant, including degenerate bases.
fn assert_decided_zero(outcome: PredicateOutcome<Sign>) {
    assert_eq!(certified(outcome), Sign::Zero);
}

/// Map the guaranteed structural sign of a rational to the predicate sign enum.
///
/// Panics if structural facts lack a sign; all callers pass exactly constructed
/// rational coordinates, for which that absence would violate the fixture premise.
fn sign_of_rational(value: &Real) -> Sign {
    match value.structural_facts().sign {
        Some(hyperreal::RealSign::Negative) => Sign::Negative,
        Some(hyperreal::RealSign::Zero) => Sign::Zero,
        Some(hyperreal::RealSign::Positive) => Sign::Positive,
        None => unreachable!("fuzz inputs are generated as exact rationals"),
    }
}

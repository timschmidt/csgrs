<h1>
  hyperlimit
  <img src="./doc/hyperlimit.png" alt="Hyper, a clever mathematician" width="144" align="right">
</h1>

`hyperlimit` provides exact-aware geometric predicates over
`hyperreal::Real`. Each predicate returns either a classified value with the
stage and certainty that decided it, or explicit uncertainty.

The crate owns reusable predicate semantics, exact constructions that support
those predicates, and strict escalation. It does not own curves,
triangulations, meshes, BSP trees, CSG grammar, or application topology.

## Why a predicate layer?

Geometry algorithms change combinatorial structure at branch points: a point
is left or right of a line, inside or outside a ring, above or below a plane,
or within a circumsphere. An epsilon comparison can make those answers depend
on scale and can give different parts of an algorithm inconsistent results.

Hyperlimit makes the decision path visible:

```text
Real coordinates + retained object facts
                  │
                  ▼
 structural facts / exact reducers / certified filters
                  │
                  ▼
          bounded Real refinement
             ┌────┴────┐
             ▼         ▼
          Decided    Unknown
       value + stage  needed + stage
```

An `Unknown` outcome is not a false or zero result. Higher topology code must
propagate it, request more capability, or choose an explicitly documented
policy outside this crate.

## Primary types

| Type | Purpose |
| --- | --- |
| `PredicateOutcome<T>` | A decided value with certainty/provenance, or an unresolved result. |
| `Sign`, `SignKnowledge` | Exact sign and partial sign knowledge. |
| `Certainty`, `Escalation`, `RefinementNeed` | Describe why a result is trustworthy or what remains unresolved. |
| `PredicatePolicy` | The crate's strict bounded-refinement policy. |
| `Point2`, `Point3` | Predicate-facing re-exports of Hyperlattice points. |
| `Plane3` | Plane represented by `normal · point + offset = 0`. |
| `LineSide`, `PlaneSide`, location/relation enums | Typed classifications for geometric queries. |
| Evidence and `*Facts` types | Reusable exact structure for repeated queries. |
| Report and validation types | Replayable classifications with retained intermediate evidence. |
| `SupportDop3`, `WitnessedSupportDop3` | Directional support intervals with policy-qualified extrema and optional source witnesses. |
| `error::PredicateError`, `error::Result<T>` | Construction and validation errors. |
| `error::SimplexError` | Invalid vertex count, missing dimension or mismatched coordinate counts. |

## Quick start

Hyperlimit 0.5.0 requires Rust 1.95 or newer. Run the example from
the root of a [CSGRS source checkout](../../readme.md).

```sh
cargo run -p hyperlimit --example readme_quickstart
```

<!-- quickstart:start -->
```rust
//! Minimal integer-coordinate orientation query with a printed policy outcome.

use hyperlimit::{Certainty, Point2, PredicateOutcome, PredicatePolicy, Real, Sign, orient2};

/// Check the exact positive turn of the unit triangle and print its receipt.
/// An approximate sign or an unresolved result fails this example.
fn main() {
    let a = Point2::new(Real::from(0), Real::from(0));
    let b = Point2::new(Real::from(1), Real::from(0));
    let c = Point2::new(Real::from(0), Real::from(1));

    let orientation = orient2(&a, &b, &c, PredicatePolicy::STRICT);
    assert!(matches!(
        orientation,
        PredicateOutcome::Decided {
            value: Sign::Positive,
            certainty: Certainty::Exact,
            ..
        }
    ));
    println!("{orientation:?}");
}
```
<!-- quickstart:end -->

The same source is checked in as
[`examples/readme_quickstart.rs`](examples/readme_quickstart.rs), compiled by
the test suite, and compared with this README block.

## Reading predicate outcomes

`PredicateOutcome::Decided` contains `value`, `certainty`, and `stage`.
`PredicateOutcome::Unknown` contains the `RefinementNeed` and the stage where
evaluation stopped. Ring area products and even-odd reports can return
`RefinementNeed::StorageUnavailable` if their buffers cannot be reserved.
This gives no bound on other allocations or scalar work.

Calling `value()` discards the certainty, stage and reason for an
unresolved result. Match the outcome when a later step needs that
information. For example, a caller that requires a certified sign
can send the other outcomes back for review.

```rust
use hyperlimit::{Certainty, Escalation, PredicateOutcome, Sign};

fn certified_turn(
    outcome: PredicateOutcome<Sign>,
) -> Result<(Sign, Certainty, Escalation), PredicateOutcome<Sign>> {
    match outcome {
        PredicateOutcome::Decided {
            value,
            certainty: certainty @ (Certainty::Exact | Certainty::Filtered),
            stage,
        } => Ok((value, certainty, stage)),
        other => Err(other),
    }
}
```

## API guide

### Signs, order, and intervals

| Task | API |
| --- | --- |
| Classify one scalar | `classify_real_sign`, `RealPredicateExt` |
| Compare scalars | `compare_reals`, `real_le`, `real_ge`, `real_min`, `real_max`, `real_clamp` |
| Compare points | `compare_point2_lexicographic`, `compare_point3_lexicographic`, `point2_equal`, `point3_equal` |
| Classify a closed interval | `classify_real_closed_interval`, `real_in_closed_interval` |
| Intersect intervals | `classify_closed_interval_intersection`, `closed_intervals_intersect` |
| Test for one sign across an enclosure | `classify_ball_sign`, `classify_interval_sign` |

Both enclosure filters return a decision about the endpoint signs.
`Some(sign)` means they agree and `None` means they differ. Check the
certainty in either case. An unresolved comparison returns `Unknown`.
Ball classification also requires a certified nonnegative radius.
A proved negative radius returns `PredicateError::NegativeRadius`.

`real_min` and `real_max` borrow the left operand on a tie. An approximate
tie can conceal a difference, so that reference alone cannot certify a
bound. For projection onto an ordered interval, `real_clamp` returns a
`PredicateOutcome<RealClamp>`. Match `Clamped(value)` for a projection
with verified bound order, `ReversedBounds` for an inverted interval, or
`UnverifiedBounds(value)` for a candidate conditional on bound order.
Keep the receipt even when the scalar expression is exact. An unresolved
comparison returns `Unknown`.

Point equality can use any certified unequal coordinate as a complete witness,
even when another coordinate is undecided. It checks certified coordinate
evidence before an approximate terminal; equality still requires every coordinate.
Lexicographic ordering keeps its ordered-coordinate contract and may remain
undecided for the same pair of points.

### Orientation and lifted predicates

| Task | API |
| --- | --- |
| 2D/3D orientation | `orient2`, `orient3` |
| Point against a directed line | `classify_point_line` |
| Retain a line orientation | `line2_orientation`, `line2_orientation_query`, `classify_point_line_with_orientation` |
| In-circle | `incircle2`, `incircle2_evidence`, `incircle2_with_evidence` |
| In-sphere | `insphere3`, `insphere3_evidence`, `insphere3_with_evidence` |
| D-dimensional predicates | `orient_d`, `insphere_d`, `affine_independent_d` |

For repeated tests, prepare the defining sites in order. Call
`incircle2_with_evidence(&circle, &query, policy)` or
`insphere3_with_evidence(&sphere, &query, policy)`. The evidence borrows
the sites. Use `Incircle2Evidence::from([a, b, c])` or
`Insphere3Evidence::from([a, b, c, d])` to transfer ownership.

For `incircle2` and `insphere3`, an interior point has the same determinant sign as the ordered sites
under `orient2` or `orient3`. Swapping two sites reverses that sign.
This interpretation requires a noncollinear triple or a noncoplanar
quadruple. Degenerate sites still give a determinant, which can be
nonzero even when there is no circle or sphere through them.

For `orient_d`, `affine_independent_d` and `insphere_d`, supply exactly
`d + 1` vertices of the same positive dimension. Match `Err(SimplexError)`
before consuming the predicate outcome. A sphere query also needs `d`
coordinates. The origin followed by the ordered basis gives positive
`orient_d` in every dimension, the opposite convention to `orient3` in 3D.
Given a nonzero orientation, the raw `insphere_d` sign for an interior
query agrees with `orient_d` in even dimensions and reverses in odd
dimensions. Keep the certainty of both decisions.

```rust
use hyperlimit::{
    Certainty, Point2, PredicateOutcome, PredicatePolicy, Sign,
    incircle2_evidence, incircle2_with_evidence,
};

let a = Point2::new(0.into(), 0.into());
let b = Point2::new(2.into(), 0.into());
let c = Point2::new(0.into(), 2.into());
let circle = incircle2_evidence(&a, &b, &c);
let center = Point2::new(1.into(), 1.into());
for (point, expected) in [(&center, Sign::Positive), (&a, Sign::Zero)] {
    let outcome = incircle2_with_evidence(&circle, point, PredicatePolicy::STRICT);
    assert!(matches!(outcome, PredicateOutcome::Decided {
        value, certainty: Certainty::Exact, ..
    } if value == expected));
}
```

### Segments, rings, and planar regions

| Task | API |
| --- | --- |
| Point on segment | `classify_point_segment`, `classify_point_segment3`, `point_on_segment`, `point_on_segment3` |
| Segment intersection | `classify_segment_intersection`, `classify_segment3_intersection`, `intersect_supporting_lines2` (unique point and denominator receipt) |
| Reuse 2D facts | `point2_displacement_facts`, `segment2_facts`, `triangle2_facts`, `classify_point_segment_with_facts`, `classify_segment_intersection_with_facts` |
| Borrow a walk | `RingView::direct` or `RingView::indexed` |
| Signed area, local turns and edge counts | `view.area_sign(policy)`, `view.turns(policy)`, `view.report(policy)` |
| Point in ring | `view.locate_even_odd(point, policy)`, `view.contains_even_odd(point, policy)` |
| Retain crossing decisions | `view.even_odd_report(point, policy)` |
| Convex containment | `classify_point_convex_polygon2`, `classify_point_convex_planes3` |

Both segment intersection classifiers compare closed segments. Reversing
one segment preserves identity. Two copies of the same point also pass
`is_collinear_overlap_or_identical()`. For `Identical`, check for distinct
endpoints before inferring positive length. For other collinear pairs, one
distinct shared endpoint means a touch and two mean positive-length
overlap. An endpoint can lie inside the other segment. The classifiers
keep up to four endpoint references inline and propagate unresolved
comparisons. Scalar arithmetic can still allocate.

Planar segment predicates treat `Segment2Facts` as hints. A collapse
shortcut checks the current endpoints before reducing a segment to a
point. An endpoint hit can require another equality decision to distinguish
a touch from two identical points.

A retained line binds both endpoints. A retained query borrows its
point, keeping its fixed-width filter and exact fallback together.
Supply a previously decided sign only for its original ordered tuple.

```rust
use hyperlimit::{
    Certainty, LineSide, Point2, PredicateOutcome, PredicatePolicy,
    classify_point_line_with_orientation_and_query, line2_orientation, line2_orientation_query,
};

let a = Point2::new(0.into(), 0.into());
let b = Point2::new(2.into(), 0.into());
let p = Point2::new(1.into(), 1.into());
let line = line2_orientation(&a, &b);
let query = line2_orientation_query(&p);
let side = classify_point_line_with_orientation_and_query(
    &line, &query, PredicatePolicy::STRICT,
);
assert!(matches!(side, PredicateOutcome::Decided {
    value: LineSide::Left,
    certainty: Certainty::Exact,
    ..
}));
```

Borrow vertices in slice order with `RingView::direct(&points)` or supply
an index sequence with `RingView::indexed(&points, &indices)`. The latter
returns `error::RingIndexError` for the first invalid reference, including
its position, the offending index and the table length. Reuse the checked
view for all queries. Repeated vertices count as separate positions.

Use `view.turns(policy)` to check local turn consistency. Use
`view.report(policy)` when you also need structural edge counts and
signed area. Inspect `signed_area` and `convexity` separately. An exact
area can accompany a turn that needs refinement. A refused area buffer
can accompany certified turns. Local consistency alone cannot establish
that a ring is simple.

Signed area counts winding multiplicity. Walking around a square twice
in the same direction doubles its signed area, yet an interior point of
the square is outside under the even-odd rule. Use `locate_even_odd` to
distinguish boundary contact or `contains_even_odd` to include it. Walks
with fewer than three positions always classify as outside.

To check an even-odd report, call `report.replay(view, point, policy)`
with the original traversal. Inspect the outer `PredicateOutcome` for
uncertainty or a fresh decision receipt. The inner `Result` distinguishes
a match from an invalid record or a source mismatch. A boundary result
covers only the visited prefix. Keep the original classification receipt
separately, even when strict replay succeeds.

### AABBs, distances, circles and closed balls

| Task | API |
| --- | --- |
| Point/AABB | `classify_point_aabb2`, `classify_point_aabb3`, `point_in_aabb2`, `point_in_aabb3` |
| AABB/AABB | `classify_aabb2_intersection`, `classify_aabb3_intersection`, `aabb2s_intersect`, `aabb3s_intersect` |
| Ordered AABBs | `ordered_aabb2s_intersect_coordinates`, `point_in_ordered_aabb2_coordinates`, `ordered_aabb3_contains`, `ordered_aabb3s_intersect`, `point_in_ordered_aabb3_relative_interior` |
| Box structure and triangle bounds | `aabb2_facts`, `point_in_triangle2_aabb` |
| Compare squared distances | `compare_point2_distance_squared`, `compare_point3_distance_squared`, `compare_point_segment2_distance_squared`, `compare_point_line3_distance_squared`, `compare_point_segment3_distance_squared`, `compare_point_triangle3_distance_squared`, `compare_point_plane_distance_squared` |
| Circle relations | `classify_circle_line2`, `classify_circle_segment2` |
| Compare with a squared threshold | `compare_point3_distance_squared_to_threshold`, `compare_point_aabb3_distance_squared` |
| Intersect closed balls | `classify_ball3_intersection` |

For 2D boxes, pass the four current corners and a policy to
`classify_aabb2_intersection`. Either corner order works. The classifier
orders x first and stops at the first separation or unresolved comparison.
A point or segment strictly inside another box counts as `Touching`. Only
a certified `Overlapping` result proves positive intersection area.
Use `aabb2_facts` separately to inspect the structural extent of one box.

When endpoint order is approximate, closed intervals test the original
endpoints before excluding a point or another interval. Triangle bounds
likewise check the original coordinates on each affected axis. The
result keeps its approximate qualification. In an already ordered 2D
box, a strict gap on either axis can settle exclusion even if a different
comparison is unresolved.

For directional bounds, `SupportDop3::from_points` can retain a minimum
or maximum as an exact expression even when no single source index can
be certified. Check each optional witness and keep the build receipt.
Point queries describe the supplied slabs. They cannot recover the
certainty of their construction.

For a plane query, match the decided `PlaneDistanceComparison` inside
`compare_point_plane_distance_squared`. Only `Distance(order)` compares
a squared Euclidean distance with your threshold. A zero normal selects
`ZeroNormalResidual(order)`, the squared equation value compared with
the unscaled threshold. Even an exact residual can describe an empty
zero set. Check the receipt since the normal test itself can be approximate.

For two closed balls, pass the centers and ordinary radii to
`classify_ball3_intersection`. A negative radius identifies the invalid
operand. An unresolved sign remains an unknown predicate. Strict
overlap includes a smaller ball wholly inside a larger one, even
when their boundary spheres never meet.

For a point or a box, compare squared distance from the center with
a nonnegative squared radius. Less or equal establishes closed-ball
incidence on a certified result. For a box, this comparison uses its
nearest point. If opposite corners tie only at the approximate terminal,
the calculation retains exact minimum and maximum expressions on that
axis. The result still carries the approximate label. A nearest-point
test leaves full containment open.

Pass a squared radius to `classify_circle_line2` and
`classify_circle_segment2`. Both check its sign before testing the
endpoints. A negative value returns
`Err(error::PredicateError::NegativeRadiusSquared)`. An unresolved
sign gives `Ok(PredicateOutcome::Unknown { .. })`. Under
`APPROXIMATE_512`, a terminal zero can mask a tiny negative value.
Check the receipt before treating the circle as valid.

A zero radius describes the center alone. A line through it gives
`Tangent`. A segment through it with two outside endpoints gives
`InteriorTouch`. The segment relation treats both traversals alike and uses the
minimum distance when both are outside. For example, from (1,0) on
the unit circle, both (2,0) and (−2,0) give `BoundaryToOutside` as
the other endpoint. Only the second segment meets the circle again.
Use `compare_point_segment2_distance_squared` when you need the
minimum distance compared with a threshold.

Inspect the certainty on distance and contact results. A direction
or projection test can require approximation even when the final
scalar comparison is exact.

### Planes and exact constructions

Construct `Plane3` with its public `normal: Point3` and `offset: Real` fields.

| Task | API |
| --- | --- |
| Point/plane | `classify_point_plane`, `classify_point_oriented_plane` |
| Plane/segment or triangle | `classify_plane_segment`, `classify_plane_triangle`, `classify_triangle_against_oriented_plane` |
| Plane/AABB | `classify_plane_aabb3`, `classify_plane_aabb3_report` |
| Retain evidence | `plane3_evidence`, `oriented_plane3_evidence`, corresponding `classify_*_with_evidence` functions |
| Homogeneous intersections | `intersect_two_planes`, `intersect_three_planes`, `intersect_homogeneous_line_plane` |
| Homogeneous incidence | `classify_homogeneous_point_plane` |
| Segment/plane construction | `intersect_segment_with_plane`, `intersect_segment_with_oriented_plane`, `intersect_segment_with_plane_values` |
| Interpolate and evaluate | `interpolate_plane_root`, `interpolate_point3`, `point_plane_value`, `segment_parameter_from_axis` |
| Project a crossing | `projected_segment_parameter3`, `projected_line_parameter3`, `point_at_projected_line_crossing3` |

These projected helpers, `segment_parameter_from_axis` and `reciprocal_real`
return `PredicateOutcome<Result<T, hyperreal::Problem>>`. Match the outer
decision first. An unresolved sign carries a refinement request. A decided
sign qualifies the value or error. In particular, an approximate
`DivideByZero` can occur for a small positive denominator.

The segment parameter uses one projected coordinate. Check collinearity
and bounds separately. The line parameter and point use the projected
intersection of two supporting lines. The point lies on the first spatial
support and may lie outside its segment or off the second spatial line.

For a closed segment, supply a plane, an ordered point triple, or
the plane expression evaluated at each endpoint. The value form
decides both sides itself. Inspect `event.relation` before taking
the point. A proper crossing retains `d0 / (d0 - d1)`. With two positive
values the root can lie outside the segment. Use `interpolate_plane_root`
only when you want that unrestricted line construction.

```rust
use hyperlimit::{
    Certainty, Point3, PredicateOutcome, PredicatePolicy, SegmentPlaneRelation,
    intersect_segment_with_plane_values,
};

let p = Point3::new(0.into(), 0.into(), 1.into());
let q = Point3::new(0.into(), 0.into(), 2.into());
// The plane is z = 0. Its supporting-line root is at t = -1.
let event = intersect_segment_with_plane_values(&p.z, &q.z, &p, &q, PredicatePolicy::STRICT);
assert!(matches!(event.relation, PredicateOutcome::Decided {
    value: Ok(SegmentPlaneRelation::Disjoint),
    certainty: Certainty::Exact | Certainty::Filtered, ..
}));
assert!(event.point.is_none());
```

Prepare a fixed plane with `let evidence = plane3_evidence(&plane)` and
query it with `classify_point_plane_with_evidence(&point, &evidence, policy)`.
The evidence borrows that plane. Prepare it again after an edit.

A plane/box report gives exact minimum and maximum expressions.
`support_points` contains the two corners only when all three product
orders were proved. Keep the classification receipt even when the
extrema are exact. Validation and replay return their own predicate
outcomes. For a triangle against an oriented plane, inspect the
`relation` outcome and each entry of `vertex_sides` for certainty
or refinement needs.

Reports expose `validate` and `validate_against_sources`/`*_triangles` methods
so retained decisions can be checked against their source geometry.

### Triangles and tetrahedra

| Task | API |
| --- | --- |
| Point/triangle | `classify_point_triangle`, `classify_point_triangle3`, facts/orientation reuse variants |
| Triangle orientation and degeneracy | `triangle2_orientation`, `triangle3_orientation`, `triangle3_winding_normal_sign`, `classify_triangle3_degeneracy` |
| Segment or ray/triangle | `classify_segment_triangle3_intersection`, `classify_ray_triangle3_intersection` and report variants |
| Triangle/triangle | `classify_triangle_triangle3`, `classify_triangle_triangle3_points` |
| Point/tetrahedron | `classify_point_tetrahedron` |
| Coplanar triangles | `classify_coplanar_triangles`, `classify_coplanar_triangle_points`, `derive_coplanar_triangle_relation` |
| Coplanar projection | `choose_coplanar_projection`, `project_point3`, `project_triangle3`, `projected_vector3` |
| Projected area | `projected_polygon_area2_value`, `projected_polygon_area2_sign` |
| Planar angular order | `compare_ccw_turns2` |

For `classify_segment_triangle3_intersection_report`, inspect the
predicate outcome, then handle any scalar error. A segment can cross
the plane outside the triangle. In that case the report retains the
point and its `Outside` location even though the triangle relation is
`Disjoint`. A coplanar report leaves planar overlap open.

Both segment reports return predicate outcomes from `validate` and
`validate_against_sources`. Local checks include the stored receipts.
Source replay recomputes from the ordered triangle and segment, then
compares decisions and structural expressions. Cached proofs can take
a different path. Both receipts qualify the result. Keep the original
outcome too.
A strict check cannot upgrade a terminal contact to a certified hit.

For a ray, pass its origin and a direction vector. The direction
magnitude sets the parameter scale. A ray starting on the triangle
and leaving its plane touches at zero. A parallel ray in the plane
requires a separate overlap test. The example below crosses the
supporting plane beyond the end of an edge.

```rust
use hyperlimit::{
    Certainty, Point3, PredicateOutcome, PredicatePolicy, RayTriangleIntersection,
    classify_ray_triangle3_intersection_report,
};

let p = |x: i32, y: i32, z: i32| Point3::new(x.into(), y.into(), z.into());
let (a, b, c) = (p(0, 0, 0), p(6, 0, 0), p(0, 6, 0));
let (origin, direction) = (p(7, 0, -1), p(0, 0, 1));
let policy = PredicatePolicy::STRICT;
let hit = classify_ray_triangle3_intersection_report(&origin, &direction, &a, &b, &c, policy);
let PredicateOutcome::Decided {
    value: report, certainty: Certainty::Exact | Certainty::Filtered, ..
} = hit else {
    panic!("integer fixture must certify");
};
assert_eq!(report.relation, RayTriangleIntersection::Disjoint);
assert_eq!(report.point, Some(p(7, 0, 0)));
assert!(matches!(
    report.validate_against_sources(&origin, &direction, &a, &b, &c, policy),
    PredicateOutcome::Decided {
        value: Ok(()), certainty: Certainty::Exact | Certainty::Filtered, ..
    }
));
```

Ray reports retain the origin side, direction sign and optional
candidate location as individual decisions. Both validation methods
return a predicate outcome. Check its certainty before relying on
either success or a reported inconsistency.

For repeated containment queries, borrow the vertices in winding order.
`triangle2_orientation` records a turn and `triangle3_orientation` records
a normal and its component signs. Rebuild after editing a vertex or
changing the order. Each query applies its own policy. A strict query
cannot use an approximate turn as proof.

```rust
use hyperlimit::{
    Certainty, Point2, PredicateOutcome, PredicatePolicy, TriangleLocation,
    classify_point_triangle_with_orientation, triangle2_orientation,
};

let a = Point2::new(0.into(), 0.into());
let b = Point2::new(4.into(), 0.into());
let c = Point2::new(0.into(), 4.into());
let p = Point2::new(1.into(), 1.into());
let policy = PredicatePolicy::STRICT;
let triangle = triangle2_orientation(&a, &b, &c, policy);
for (point, expected) in [(&p, TriangleLocation::Inside), (&b, TriangleLocation::OnVertex)] {
    let hit = classify_point_triangle_with_orientation(&triangle, point, policy);
    assert!(matches!(hit, PredicateOutcome::Decided {
        value, certainty: Certainty::Exact, ..
    } if value == expected));
}
```

Use `classify_point_triangle3_with_orientation(&triangle, &point, policy)`
for a spatial triangle. A `Triangle2Facts` snapshot can only suggest
a collapse check. The classifier verifies the zero products on the
current vertices before returning a structural degeneracy.

For two triangles known to share a plane, call
`classify_coplanar_triangle_points` or use `classify_coplanar_triangles`
with checked indices. Match the indexed result before using the report.
Keep `certainty` and `stage` with its facts. A shared edge counts as
`Overlapping` even when the interiors lie on opposite sides. For two
nondegenerate triangles, two distinct boundary points imply a common
segment by convexity. This includes an inscribed triangle with all
three vertices on edges. A lone common vertex counts once and gives
`Touching`.
`CollinearLeft` means the left triangle supplied only zero orientations.
`Unknown(request)` identifies a blocked predicate. Any retained edge
prefix in that case is incomplete evidence for contact.

`choose_coplanar_projection` returns a predicate outcome. A decided
`Some(plane)` supplies a usable projection under its receipt. Only a
certified `None` proves collinearity. Use the spatial triangle classifier
when the common plane is in question.

In a spatial triangle pair, an edge can lie in the opposite plane
without meeting the triangle. `TriangleEdgeContact::CoplanarDisjoint`
and `TriangleEdgeContact::CoplanarContact` preserve the finite test.
For standalone segment or ray queries, `may_intersect()` retains
`Coplanar` even when the segment or forward ray misses the triangle.
Resolve contact in the plane. Spatial pair reports keep the combined
certainty and stage with the ordered vertex sides. For example, to
check a triangle inscribed at the three edge midpoints, use

```rust
use hyperlimit::{
    Certainty, PlaneSide, Point3, PredicateOutcome, PredicatePolicy,
    TriangleTriangleIntersection, classify_triangle_triangle3_points,
};
let p = |x: i32, y: i32| Point3::new(x.into(), y.into(), 0.into());
let outer = [p(0, 0), p(6, 0), p(0, 6)];
let inner = [p(3, 0), p(3, 3), p(0, 3)];
let (l, r) = (outer.each_ref(), inner.each_ref());
let policy = PredicatePolicy::STRICT;
let PredicateOutcome::Decided {
    value: report, certainty: Certainty::Exact | Certainty::Filtered, ..
} = classify_triangle_triangle3_points(l, r, policy) else {
    panic!("expected certified midpoint contact")
};
assert_eq!(report.relation, TriangleTriangleIntersection::CoplanarOverlapping);
assert_eq!(report.right_vertex_sides, Some([PlaneSide::On; 3]));
assert!(matches!(
    report.validate_against_triangles(l, r, policy),
    PredicateOutcome::Decided {
        value: Ok(()), certainty: Certainty::Exact | Certainty::Filtered, ..
    }
));
```

Spatial replay checks the supplied triangles against the retained facts.
Different sources can yield the same facts. Inspect the replay outcome
for unresolved decisions and the combined qualification. The projected
report's indexed replay instead checks the complete record, including
any partial prefix, refusal and stage.

For the exact magnitude of twice the signed projected area, use
`projected_polygon_area2_value(points, projection).abs()`. Oppositely
wound lobes can cancel. Use the sign predicate when orientation matters.

`compare_ccw_turns2(base, left, right, policy)` compares planar vectors
counterclockwise from the base ray. A certified `Some(Ordering::Equal)`
means the candidates point in the same direction. A certified `None`
means at least one vector is zero. Check for `PredicateOutcome::Unknown`
and keep approximate decisions out of exact sorting.

### Support DOPs and halfspaces

| Task | API |
| --- | --- |
| Build a support DOP | `SupportDop3::from_points`, `support_dop3_from_points` |
| Retain witnesses | `WitnessedSupportDop3::build` |
| Inspect or update | `slabs`, `replay`, `refresh`, `to_support_dop3` |
| Classify | `classify_point`, `classify_aabb3`, `classify_plane3` and report variants |
| Work with slabs/axes | `SupportDopAxis3`, `SupportSlab3::new`, `project_point` |
| Test convex feasibility | `classify_halfspace_feasibility3`, `HalfspaceFeasibilityReport`, `HalfspaceInfeasibilityCertificate` |

For a convex polygon, supply the boundary in cyclic order in either
direction. The classifier assumes convexity. A repeated vertex cannot
establish a boundary contact by itself. In 3D orient each plane so the
included side satisfies `n · x + d <= 0`. A zero normal gives a constant
constraint. Even equality then contributes no boundary. With no planes,
`classify_point_convex_planes3` reports `Degenerate`, while
`classify_halfspace_feasibility3` accepts the origin in all of space.

Feasibility tests the origin, projections onto single planes and pairs,
then finite triple intersections. Keep the outcome with the report.
It includes the decisions spent rejecting earlier candidates and checking
a contradiction. Use `report.validate_against_planes(&planes, policy)`
to check the witness and its active equalities or the Farkas certificate.
Without a certificate, replay of infeasibility repeats the search. Replay
has its own receipt and can require less refinement. A required unresolved
decision can stop either operation. The subset search has no total work cap.

A witnessed build takes source points, integer axes, optional expansion metadata
and a predicate policy. Build, refresh and replay return a predicate outcome.
Inspect its certainty on success or mismatch, and its refinement need on an
undecided check. A failed refresh retains the previous slabs. Replaying current
witnesses checks their source projections and retained bounds. Carry the original
outcome separately when later operations depend on how those witnesses were selected.

After a terminal tie, `slab.min` and `slab.max` identify candidates.
Read the enclosing interval from `slab.to_support_slab3()`. Each bound
can lack a proved source index. Replay can reject an old candidate
after further refinement. Rebuild from the points when this happens.

Use `slab.expanded_bounds(&dop.expansion, policy)` for the lower and
upper projections with the declared margin applied. The margin needs
a certified nonnegative sign even when metadata replay allowed an
approximate tie. Check separately that the margin covers adapter loss.

If a slab, enclosure, undo log, box report or plane buffer cannot be reserved, the
predicate returns `Unknown` with `RefinementNeed::StorageUnavailable`.
Increasing precision cannot recover that storage. Use
`witnessed.to_support_dop3()?` to copy raw bounds and witness indices into
a general carrier. This conversion returns a reservation error directly.
It drops point copies and margin metadata without expanding the bounds.

### Batch evaluation

Sequential batch front doors are `orient2_batch`, `orient3_batch`,
`incircle2_batch`, `insphere3_batch`, `classify_point_line_batch`,
`classify_point_plane_batch`, `classify_point_oriented_plane_batch`,
`classify_segment3_intersection_batch`,
`classify_segment_triangle3_intersection_batch`,
`classify_ray_triangle3_intersection_batch`,
`classify_circle_line2_batch`, and `classify_circle_segment2_batch`.

With `parallel`, the same names gain a `_parallel` suffix and use Rayon.
Associated `*Case` aliases document each batch tuple shape. The two
circle batches return a separate `Result` at each input index. A
negative squared radius leaves the other entries available.

## Features

| Feature | Default | Effect |
| --- | --- | --- |
| `std` | yes | Standard-library support used by the current crate build. |
| `parallel` | no | Enables Rayon-backed parallel batch variants; implies `std`. |
| `dispatch-trace` | no | Enables lower-stack predicate/scalar dispatch instrumentation. |
| `serde` | no | Serializes the shared exact `Point2` carrier and the capability and stage of a `PredicateRefinement`. |

## Validation and profiling

The repository keeps correctness, coverage, fuzz, timing, and allocation
checks independently reproducible:

```sh
cargo test --all-targets --all-features
cargo test --all-targets --no-default-features
cargo bench --all-features --bench predicates
cargo run --release --all-features --example allocation_profile
scripts/representation_coverage.sh

rustup component add llvm-tools-preview
scripts/coverage.sh                 # also requires jq

cargo check --manifest-path fuzz/Cargo.toml --bins
cargo +nightly fuzz run predicate_invariants --fuzz-dir fuzz -- -max_total_time=30
cargo +nightly fuzz run hyperreal_representations --fuzz-dir fuzz -- -max_total_time=30
```

The coverage command runs all-feature tests and prints two views of mapped
`src/` lines. Its HTML includes inline tests. The final table uses the
ordinary library source inventory and excludes recognized test definitions.
See the [measurement rules and output paths](../../scripts/coverage-lines/README.md).

The allocation example warms each query before counting. Its peak and signed
end balance measure changes in requested live bytes across the row. It also
counts every predicate receipt, including the individual outcomes in each
batch. Competitive benchmark
rows are intentionally labeled by representation: Hyperlimit accepts exact
`Real` inputs and returns policy/provenance-bearing outcomes, whereas the
binary64 comparison crates return determinant values or signs.

Coverage is measured on two axes. LLVM reports executable source coverage;
`tests/real_representations.rs` independently enforces scalar representation
coverage across all eight public Hyperreal structural kinds, all twenty-two
optimized class certificates, every rational storage class and primitive range
status, primitive-float imports, every optional primitive-cache feature
combination, cache and abort state, JSON/CBOR forms, and unresolved opaque
policy behavior. Serde drift probes additionally enumerate all 70 private
computable node tags and all 18 shared constants. Each representative is
evaluated, round-tripped, embedded in an opaque `Real`, and crossed through
predicate families. A new finite representation cannot silently escape the
matrix. Opaque computable expression topology is unbounded, so variable-depth
shared graphs and metamorphic fuzzing cover composition rather than claiming a
finite list of every possible tree.

## Guarantees and boundaries

New predicates and certificates follow the stack-wide
[admission protocol](../../docs/admission.md), including explicit policy,
certainty receipts, bounded work, and cold/warm equivalence.

- A decided result comes from structural, filtered, exact, or bounded-refined
  evidence recorded in the outcome.
- Primitive floats are never an undocumented fallback for predicate decisions.
- An unresolved predicate remains `Unknown`.
- Retained facts and evidence can reduce repeated-query cost but do not change
  predicate semantics.
- Approximate metadata, including intentionally lossy DOP expansion adapters,
  is labeled and is not proof-producing.
- Hyperlimit owns predicates and small predicate-supporting constructions.
  Curves, rings as topology, triangulations, meshes, and CSG remain higher-layer
  responsibilities.

## Ecosystem and further documentation

- [Hyperreal](https://github.com/timschmidt/csgrs/tree/main/crates/hyperreal) supplies exact-aware
  scalars, structural facts, and bounded refinement.
- [Hyperlattice](https://github.com/timschmidt/csgrs/tree/main/crates/hyperlattice) owns points,
  homogeneous carriers, and linear algebra.
- [Hypercurve](https://github.com/timschmidt/csgrs/tree/main/crates/hypercurve),
  [Hypertri](https://github.com/timschmidt/csgrs/tree/main/crates/hypertri), and
  [Hypermesh](https://github.com/timschmidt/csgrs/tree/main/crates/hypermesh) consume these predicates.

[`PERFORMANCE.md`](PERFORMANCE.md) records benchmark methodology and retained
optimization evidence. [`benchmarks.md`](benchmarks.md) contains generated
results. Generate complete type fields and signatures with `cargo doc --open`.

## References

- Guigue, Philippe, and Olivier Devillers. “Fast and Robust
  Triangle-Triangle Overlap Test Using Orientation Predicates.” *Journal of
  Graphics Tools*, vol. 8, no. 1, 2003, pp. 39–52.
  [doi:10.1080/10867651.2003.10487580](https://doi.org/10.1080/10867651.2003.10487580).
- Hormann, Kai, and Alexander Agathos. “The Point in Polygon Problem for
  Arbitrary Polygons.” *Computational Geometry*, vol. 20, no. 3, 2001,
  pp. 131–144.
  [doi:10.1016/S0925-7721(01)00012-8](https://doi.org/10.1016/S0925-7721(01)00012-8).
- Klosowski, James T., et al. “Efficient Collision Detection Using Bounding
  Volume Hierarchies of k-DOPs.” *IEEE Transactions on Visualization and
  Computer Graphics*, vol. 4, no. 1, 1998, pp. 21–36.
  [doi:10.1109/2945.675649](https://doi.org/10.1109/2945.675649).
- Moore, Ramon E. *Interval Analysis*. Prentice-Hall, 1966.
- Seidel, Raimund. “Small-Dimensional Linear Programming and Convex Hulls Made
  Easy.” *Discrete & Computational Geometry*, vol. 6, 1991, pp. 423–434.
  [doi:10.1007/BF02574699](https://doi.org/10.1007/BF02574699).
- Shewchuk, Jonathan Richard. “Adaptive Precision Floating-Point Arithmetic
  and Fast Robust Geometric Predicates.” *Discrete & Computational Geometry*,
  vol. 18, 1997, pp. 305–363.
  [doi:10.1007/PL00009321](https://doi.org/10.1007/PL00009321).
- Yap, Chee K. “Towards Exact Geometric Computation.” *Computational
  Geometry*, vol. 7, 1997, pp. 3–23.
  [doi:10.1016/0925-7721(95)00040-2](https://doi.org/10.1016/0925-7721(95)00040-2).

Shewchuk and Yap motivate exact escalation; Guigue and Devillers cover the
orientation-based triangle overlap route; Hormann and Agathos cover even-odd
point/ring classification; Klosowski et al. cover k-DOP bounds; Moore and
Seidel underpin certified bounds and small-dimensional feasibility.

## Acknowledgements

Hyperlimit is developed by Timothy Schmidt as the predicate layer of the Hyper
ecosystem. It builds on the exact-real work and contributors acknowledged by
Hyperreal and on Hyperlattice's object carriers.

## License and contributing

Hyperlimit is available under either the [MIT License](LICENSE) or the
[Apache License 2.0](LICENSE-APACHE), as declared in [`Cargo.toml`](Cargo.toml).

Changes should preserve explicit uncertainty and keep topology ownership out of
the predicate layer. Before submitting a change, run:

```sh
cargo fmt --all -- --check
cargo test --all-targets --all-features
cargo test --all-targets --no-default-features
cargo clippy --all-targets --all-features -- -D warnings
RUSTDOCFLAGS="-D warnings" cargo doc --no-deps --all-features
```

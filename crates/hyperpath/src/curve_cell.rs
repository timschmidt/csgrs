//! Assemble half-edge walks from exact source fragments and replay their
//! signed areas and nesting. Callers supply the splits at all required
//! intersections. A graph does not certify that these splits were complete.
//! The conic and mixed builders retain unresolved walks separately. A
//! missing area decision blocks containment depth for positive-area faces.

mod departure;

use std::cmp::Ordering;

use hyperlimit::{
    Escalation, Point2, PredicateOutcome, PredicatePolicy, RefinementNeed, Sign, compare_reals,
    orient2, point2_equal,
};
use hyperreal::Real;
use hypersolve::{
    AlgebraicRootPolynomialImageReport, AlgebraicRootPolynomialImageStatus,
    AlgebraicRootRepresentation, AlgebraicRootRepresentationStatus, Constraint, Expr,
    ProblemAnalysis, RootIsolationConfig, represent_univariate_algebraic_roots,
    transform_algebraic_root_polynomial_image,
};

use crate::arc::{
    ArcDirection, ExplicitArcPointClassification, ExplicitArcSweepClass, ExplicitCircularArc,
};
use crate::arrangement::direction_upper_half;
use crate::arrangement::{ExplicitArcArrangementFragment, LineArrangementFragment};
use crate::bezier_arrangement::{
    CubicBezierArrangementFragment, HomogeneousPoint2, QuadraticBezierArrangementFragment,
    RationalQuadraticBezierArrangementFragment, conic_image_misses_segment,
    cubic_hodograph_controls, cubic_same_support, cubic_turns_on_side, eval_quadratic_at_real,
    solve_linear_root, solve_quadratic_roots,
};
use crate::mixed_bezier_arrangement::{
    MixedLineArrangementFragment, QuadraticBezierRealBreakpoint, QuadraticBezierRealFragment,
};
use crate::mixed_conic_arrangement::{
    MixedConicLineArrangementFragment, RationalQuadraticBezierRealFragment,
};
use crate::mixed_cubic_arrangement::{
    CubicBezierRealBreakpoint, CubicBezierRealFragment, MixedCubicLineArrangementFragment,
};
use crate::segment::Axis;
use crate::tangent::components_are_zero;

/// Errors that prevent retained curve cell scheduling from producing trusted topology.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveArrangementCellError {
    /// The same geometric endpoint could not be de-duplicated exactly.
    UndecidablePointEquality,
    /// Exact tangent ordering around a retained cell vertex was undecidable.
    UndecidableCellOrder {
        /// Vertex whose local order or closed walk could not be certified.
        vertex: usize,
    },
    /// A required Green integral or its sign could not be established.
    UndecidableCellArea {
        /// Starting edge of the walk whose signed area could not be classified.
        edge: usize,
    },
    /// A required subdivision, fragment conversion, incidence, walk or role buffer
    /// exceeded the host layout limit or could not be reserved.
    StorageUnavailable,
}

/// Exact vertex in a retained mixed curve cell graph.
///
/// Vertices are de-duplicated by exact point equality over fragment endpoints.
/// No spatial hash, tolerance bucket, or snap-rounding step is used.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveArrangementCellVertex {
    /// Exact vertex coordinate.
    pub point: Point2,
    /// Outgoing half-edge indices in angular order from the positive
    /// x axis counterclockwise. A line can use the fragment’s certified
    /// endpoint orders to distinguish the upper and lower half-planes.
    /// Shared tangents use
    /// local branch order. Tied branches sort by destination index. For
    /// coincident spans between distinct vertices, edge order at the lower
    /// vertex index reverses at the other end.
    pub outgoing_half_edges: Vec<usize>,
}

/// Source curve family for a retained mixed cell edge.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveArrangementCellEdgeKind {
    /// Straight line fragment edge.
    Line,
    /// Explicit circular-arc fragment edge.
    ExplicitArc,
    /// Polynomial quadratic Bezier fragment edge.
    QuadraticBezier,
    /// Polynomial cubic Bezier fragment edge.
    CubicBezier,
    /// Homogeneous rational quadratic Bezier conic fragment edge.
    RationalQuadraticBezier,
}

/// Exact edge in a retained mixed curve cell graph.
///
/// The edge keeps the source fragment indices that realize the geometry. A
/// line edge indexes the corresponding report's line-fragment array, an
/// explicit-arc edge indexes the arc-fragment array, and a quadratic-Bezier
/// edge indexes
/// [`crate::mixed_bezier_arrangement::LineQuadraticBezierArrangementReport::bezier_fragments`],
/// and a cubic-Bezier edge indexes
/// [`crate::mixed_cubic_arrangement::LineCubicBezierArrangementReport::cubic_fragments`].
/// A rational-quadratic edge indexes
/// [`crate::mixed_conic_arrangement::LineRationalQuadraticBezierArrangementReport::conic_fragments`].
/// For curved edges, `start` and `end` follow the first retained fragment.
/// Equal or reversed native spans from different sources can share an edge.
/// Each edge admits at most one fragment per curved source, so a split
/// retracing contributes a separate edge for each visit.
/// A full circle or a closed cubic with noncollinear controls has the same
/// vertex at both ends and still contributes two directed half-edges.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CurveArrangementCellEdge {
    /// Source curve family.
    pub kind: CurveArrangementCellEdgeKind,
    /// Start vertex index.
    pub start: usize,
    /// End vertex index.
    pub end: usize,
    /// Fragment indices in the corresponding report fragment array.
    pub fragments: Vec<usize>,
}

/// Directed half-edge for mixed curve face walks.
///
/// Departures are ordered by outgoing tangent, then by the side and
/// magnitude of each branch’s departure from that tangent.
/// For circular arcs, the exact radial vector is rotated into a
/// tangent, matching the local-order predicates used by exact circular-arc
/// arrangement kernels such as CGAL Arrangement_on_surface_2; for quadratic
/// Beziers, the endpoint hodograph is used as Farouki's polynomial-curve
/// model prescribes. Rational quadratic conics use the homogeneous endpoint
/// quotient derivative `W_i P'_i - W'_i P_i`, so the tangent order is certified
/// before affine division. For line fragments the chord vector is the tangent.
/// At a stationary Bézier endpoint the first nonzero control difference
/// in traversal order gives the limiting direction. Either component
/// can exclude zero. Ordering the directions still needs its own proof.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CurveArrangementHalfEdge {
    /// Undirected cell edge index.
    pub edge: usize,
    /// Origin vertex index.
    pub from: usize,
    /// Destination vertex index.
    pub to: usize,
    /// Opposite half-edge index.
    pub twin: usize,
    /// Successor in the face walk. Unresolved cubic or conic contacts
    /// leave this unset throughout the graph, including for open edges.
    pub next: Option<usize>,
}

/// Classification for a retained mixed curve face walk.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveArrangementCellFaceClass {
    /// A positive-area bounded face.
    Bounded,
    /// A negative-area exterior walk.
    Exterior,
}

/// Exact containment role for a retained native curve face.
///
/// For simple bounded walks with disjoint or nested interiors, a strict
/// container must have greater area and contain the interior witness.
/// The area comparison excludes children that also contain that witness.
/// Callers must supply all required intersections before using these roles.
/// A single positive-area walk has depth zero only when every other
/// walk has a certified area sign or cancels.
///
/// A rightward ray counts odd interior crossings and endpoint branches
/// approaching the ray from below. An even interior contact or a horizontal
/// span contributes zero, but the witness must still miss the entire span,
/// including any reversal. A witness on a potential container or a missing
/// proof of incidence or crossing parity leaves the role
/// [`Uncertain`](Self::Uncertain).
/// Explicit arcs use retained circle/sweep predicates in the style of exact
/// circular-arc arrangements such as CGAL `Arrangement_on_surface_2`;
/// polynomial Bezier ray equations use the Bernstein hodograph model
/// described by Farouki, *Pythagorean Hodograph Curves* (2008). Genuinely
/// cubic ray equations are isolated by the Sturm/Collins-Loos represented-root
/// model already used in `hypersolve`; rational quadratics use the homogeneous
/// equation `Y(t) - y W(t) = 0` before affine division.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveArrangementLoopRoleClass {
    /// Positive-area loop at even containment depth.
    Material,
    /// Positive-area loop at odd containment depth.
    Hole,
    /// Negative-area exterior walk.
    Exterior,
    /// A required area, interior witness or containment decision is unavailable.
    Uncertain,
}

/// Why a native loop role or its representative could not be certified.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveArrangementLoopRoleBlocker {
    /// Another walk lacks an area decision and could affect nesting parity.
    Area,
    /// No representative point was certified strictly inside the face.
    Representative,
    /// The witness lies on a potential container or in an equal-area
    /// walk whose boundary cannot be distinguished by strict nesting.
    BoundaryContact,
    /// The tested derivatives all vanished at an isolated ray root,
    /// so they could not establish its crossing multiplicity.
    TangentContact,
    /// The representative or a cubic ray proof could not reserve its
    /// working storage. A proved role can survive a missing optional point.
    StorageUnavailable,
    /// The solver refused isolation, image or comparison work on a cubic ray.
    /// Consult the active work receipt for the limit or cancellation.
    BudgetExhausted,
    /// A genuinely cubic ray equation could not certify represented-root replay.
    UnsupportedCubicRay,
    /// Exact comparison or division failed during ray replay.
    UndecidablePredicate,
}

/// Native retained loop role evidence for one cell face.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveArrangementLoopRoleReport {
    /// Face index in [`CurveArrangementCellGraph::faces`].
    pub face: usize,
    /// Certified role or explicit uncertainty.
    pub class: CurveArrangementLoopRoleClass,
    /// Point proved strictly inside this walk, when available. Probes
    /// use edge witnesses, the vertex average and finally arc centers.
    /// The point need not avoid a smaller loop nested in this walk.
    pub representative: Option<Point2>,
    /// Number of strictly enclosing bounded walks when the role is decided.
    pub containment_depth: Option<usize>,
    /// Enclosing face indices. On uncertainty, only the containers proved
    /// before the first blocker are present. A smaller child can contain
    /// the representative without containing this face.
    pub containers: Vec<usize>,
    /// Reason for an uncertain role. For a lone bounded face, a storage or
    /// work refusal can prevent the optional representative while leaving
    /// the material role and depth zero proved independently.
    pub blocker: Option<CurveArrangementLoopRoleBlocker>,
}

/// Nonzero-area face walk in a retained mixed curve cell graph.
///
/// The signed doubled area is the exact Green-integral
/// `integral(x dy - y dx)` over the walked boundary. Line edges contribute the
/// ordinary shoelace term. Explicit circular arcs contribute the exact center
/// translation term plus the signed retained circular sweep `r^2 theta`,
/// represented as `radius * certified_sweep_length()`. Polynomial quadratic
/// Beziers contribute the exact Bernstein Green integral
/// `(2 cross(P0,P1) + cross(P0,P2) + 2 cross(P1,P2)) / 3`. Cubic Beziers are
/// integrated exactly after Bernstein-to-power-basis conversion. These are
/// exact curved-arrangement area formulas, kept inside Yap's retained-object
/// model.
///
/// Rational quadratic conic walks contribute the exact quotient integral
/// `integral((X dY - Y dX) / W^2)` over homogeneous Bernstein controls when
/// the weight polynomial has a certified nonzero sign on the fragment. The
/// implemented antiderivative reduces the quadratic numerator over `W^2` into
/// a rational derivative plus an exact `integral(1/W)` branch for polynomial,
/// linear, negative-discriminant quadratic, and positive-discriminant
/// logarithmic denominators. The log branch evaluates the antiderivative as a
/// difference of `ln|L(t)-sqrt(D)|` and `ln|L(t)+sqrt(D)|`, so exact-real sign
/// certification never has to invert a nested square-root ratio. If the
/// projective denominator sign or branch cannot be certified, the face is
/// unavailable. The reduction also declines a nonconstant quadratic weight
/// with a repeated root, even outside the fragment.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveArrangementCellFace {
    /// Half-edges traversed in order.
    pub half_edges: Vec<usize>,
    /// Exact doubled signed area of the curve walk.
    pub signed_area_twice: Real,
    /// Whether the walk is bounded or exterior.
    pub class: CurveArrangementCellFaceClass,
}

/// Closed walk whose doubled signed area could not be classified.
///
/// Follow [`CurveArrangementHalfEdge::next`] from the recorded half-edge
/// back to itself to recover the walk, including bridge traversals. Each
/// direction has its own record when both are unresolved.
#[derive(Clone, Debug, PartialEq)]
pub enum CurveArrangementUnresolvedWalk {
    /// At least one edge contribution was unavailable.
    Integral {
        /// First directed edge whose Green integral could not be constructed.
        half_edge: usize,
    },
    /// The full integral is available, but its sign is undecided.
    Sign {
        /// Initial directed edge of the sum in traversal order.
        half_edge: usize,
        /// Exact sum of edge integrals after canceling opposite traversals.
        signed_area_twice: Real,
        /// Additional capability requested by the comparison with zero.
        needed: RefinementNeed,
        /// Stage where the comparison stopped.
        stage: Escalation,
    },
}

/// Retained exact cell graph for line, explicit circular-arc, polynomial
/// Bezier, and homogeneous rational-quadratic conic fragments.
///
/// This graph schedules topology for downstream CAM/PCB consumers in both
/// mixed line/arc and arc-only arrangements. It does not decide fill rules,
/// boolean ownership, or materialization. Those stages must replay the
/// retained vertices, edge provenance, tangent ordering, and exact face-area
/// evidence before accepting output. Failed reservations for required
/// topology stop graph construction. Storage refusal during an interior
/// probe can instead appear on an individual loop role.
#[derive(Clone, Debug, PartialEq)]
pub struct CurveArrangementCellGraph {
    /// Exact graph vertices.
    pub vertices: Vec<CurveArrangementCellVertex>,
    /// Retained curve edges.
    pub edges: Vec<CurveArrangementCellEdge>,
    /// Directed half-edges, two per retained edge.
    pub half_edges: Vec<CurveArrangementHalfEdge>,
    /// Walks with certified nonzero area. Check [`Self::unresolved_walks`]
    /// and successor availability before treating this list as complete.
    pub faces: Vec<CurveArrangementCellFace>,
    /// Linked walks without a certified area decision, in discovery order.
    /// Incidence-only graphs have no successors and leave both lists empty.
    pub unresolved_walks: Vec<CurveArrangementUnresolvedWalk>,
    /// One report per retained face. Unresolved walks block bounded roles
    /// with [`CurveArrangementLoopRoleBlocker::Area`] unless a more specific
    /// failure already prevents classification.
    pub loop_roles: Vec<CurveArrangementLoopRoleReport>,
}

impl CurveArrangementCellGraph {
    /// Construct a graph with no incidence or walks. Both an empty
    /// arrangement and a report withholding unresolved connectivity can
    /// carry this graph. Inspect the enclosing report to distinguish them.
    pub const fn empty() -> Self {
        Self {
            vertices: Vec::new(),
            edges: Vec::new(),
            half_edges: Vec::new(),
            faces: Vec::new(),
            unresolved_walks: Vec::new(),
            loop_roles: Vec::new(),
        }
    }
}

/// Reserve a known number of subdivision or graph entries before
/// constructing them. A byte layout overflow and an allocator refusal
/// both prevent publication. Allocations inside each entry are separate.
pub(crate) fn arrangement_buffer<T>(count: usize) -> Result<Vec<T>, CurveArrangementCellError> {
    let mut values = Vec::new();
    values
        .try_reserve_exact(count)
        .map_err(|_| CurveArrangementCellError::StorageUnavailable)?;
    Ok(values)
}

/// Keep two endpoint visits per source, even for a closed curve. Reserve
/// the row before evaluating the endpoints in traversal order.
pub(crate) fn endpoint_rows<S, T>(
    sources: &[S],
    endpoints: impl Fn(usize, &S) -> [T; 2],
) -> Result<Vec<Vec<T>>, CurveArrangementCellError> {
    let mut rows = arrangement_buffer(sources.len())?;
    for (index, source) in sources.iter().enumerate() {
        let mut row = arrangement_buffer(2)?;
        row.extend(endpoints(index, source));
        rows.push(row);
    }
    Ok(rows)
}

/// Reserve one restriction per adjacent pair of visits. Check the sum
/// across all sources and the resulting byte layout. Equal images at
/// distinct parameters can still delimit a nonconstant restriction.
pub(crate) fn fragment_buffer<T, B>(rows: &[Vec<B>]) -> Result<Vec<T>, CurveArrangementCellError> {
    let count = rows
        .iter()
        .try_fold(0usize, |n, row| n.checked_add(row.windows(2).len()))
        .ok_or(CurveArrangementCellError::StorageUnavailable)?;
    arrangement_buffer(count)
}

/// Every inverse root becomes a visit, including excluded candidates.
/// Check the sum across boundary equations and reserve the batch before
/// cloning any roots. Preserve the existing entries if reservation fails.
pub(crate) fn reserve_inverse_visits<T>(
    visits: &mut Vec<T>,
    mut counts: impl Iterator<Item = usize>,
) -> Result<(), CurveArrangementCellError> {
    let count = counts
        .try_fold(0usize, usize::checked_add)
        .ok_or(CurveArrangementCellError::StorageUnavailable)?;
    visits
        .try_reserve(count)
        .map_err(|_| CurveArrangementCellError::StorageUnavailable)
}

/// Group selected visits first by curve, then by line, in input index order.
/// Sort integer keys only. The original visit index breaks ties and remains
/// the reference into the full report, including any excluded candidates.
/// A refused index row or sequence aborts the schedule before publication.
pub(crate) fn source_sequences<B, S, T>(
    visits: &[B],
    owners: impl Fn(&B) -> Option<(usize, usize)>,
    curve: fn(usize) -> S,
    line: fn(usize) -> S,
    mut build: impl FnMut(S, Vec<usize>) -> Result<T, CurveArrangementCellError>,
) -> Result<Vec<T>, CurveArrangementCellError> {
    let mut entries = Vec::new();
    for (index, visit) in visits.iter().enumerate() {
        if let Some((curve, line)) = owners(visit) {
            push_arrangement_entry(&mut entries, ([curve, line], index))?;
        }
    }
    let mut sequences = Vec::new();
    for (slot, source) in [curve, line].into_iter().enumerate() {
        entries.sort_unstable_by_key(|&(owners, index)| (owners[slot], index));
        for group in entries.chunk_by(|a, b| a.0[slot] == b.0[slot]) {
            let mut indices = arrangement_buffer(group.len())?;
            indices.extend(group.iter().map(|entry| entry.1));
            let sequence = build(source(group[0].0[slot]), indices)?;
            push_arrangement_entry(&mut sequences, sequence)?;
        }
    }
    Ok(sequences)
}

/// Look up a pair without repeating geometric comparisons. The order
/// builders emit at most one record per pair in lexicographic order with
/// left < right, even when they omit unrelated or excluded pairs. The
/// caller must reverse the stored relation for a descending query.
pub(crate) fn recorded_pair<T>(
    orders: &[T],
    left: usize,
    right: usize,
    key: impl Fn(&T) -> (usize, usize),
) -> Option<&T> {
    let pair = (left.min(right), left.max(right));
    let index = orders.binary_search_by_key(&pair, key).ok()?;
    Some(&orders[index])
}

/// Reserve one more span than visits for each ordered source. Include
/// endpoint visits even if the adjacent parameter interval has zero width.
/// A count or layout overflow has the same outcome as a refused allocation.
pub(crate) fn span_buffer<T>(
    mut counts: impl Iterator<Item = usize>,
) -> Result<Vec<T>, CurveArrangementCellError> {
    let count = counts
        .try_fold(0usize, |total, n| total.checked_add(n)?.checked_add(1))
        .ok_or(CurveArrangementCellError::StorageUnavailable)?;
    arrangement_buffer(count)
}

/// Yield adjacent boundaries from source start to end without copying
/// the visit list. Each visit serves as the right then the left boundary.
pub(crate) fn span_boundaries<B: Copy>(
    visits: &[usize],
    start: B,
    visit: fn(usize) -> B,
    end: B,
) -> impl Iterator<Item = (B, B)> {
    visits
        .iter()
        .copied()
        .map(visit)
        .chain([end])
        .scan(start, |left, right| {
            Some((std::mem::replace(left, right), right))
        })
}

/// Compact sorted visits in place, keeping the first witness of each
/// run. Compare the last survivor with the next visit in that order.
/// The caller discards the private row on the first undecided comparison.
pub(crate) fn dedup_visits<T, E>(
    row: &mut Vec<T>,
    same: impl Fn(&T, &T) -> Result<bool, E>,
) -> Result<(), E> {
    let mut kept = 0;
    for index in 0..row.len() {
        if kept > 0 && same(&row[kept - 1], &row[index])? {
            continue;
        }
        if kept != index {
            row.swap(kept, index);
        }
        kept += 1;
    }
    row.truncate(kept);
    Ok(())
}

/// Tied visits retain their earliest witness. An undecided comparison
/// after a tie must stop before the following pair is examined.
#[test]
fn dedup_visit_order() {
    let mut row = vec![(1, 'a'), (1, 'b'), (2, 'c'), (2, 'd'), (3, 'e')];
    let mut failed = row.clone();
    dedup_visits(&mut row, |a, b| Ok::<_, ()>(a.0 == b.0)).unwrap();
    assert_eq!(row, [(1, 'a'), (2, 'c'), (3, 'e')]);
    let result = dedup_visits(&mut failed, |a, b| match (a.1, b.1) {
        ('a', 'b') => Ok(true),
        ('a', 'c') => Ok(false),
        ('c', 'd') => Err(2),
        pair => panic!("unexpected comparison {pair:?}"),
    });
    assert_eq!(result, Err(2));
}

/// An overflow across equations or at the last source endpoint must
/// fail before allocation and leave previously admitted visits intact.
#[test]
fn algebraic_table_counts() {
    let mut row = vec![7usize];
    assert_eq!(
        reserve_inverse_visits(&mut row, [usize::MAX, 1].into_iter()),
        Err(CurveArrangementCellError::StorageUnavailable)
    );
    assert_eq!(row, [7]);
    assert_eq!(
        span_buffer::<usize>([usize::MAX].into_iter()),
        Err(CurveArrangementCellError::StorageUnavailable)
    );
    assert_eq!(
        span_buffer::<usize>([usize::MAX - 2, 1].into_iter()),
        Err(CurveArrangementCellError::StorageUnavailable)
    );
}

/// Sparse order records omit unrelated pairs. Both query orientations
/// must find the same row without scanning all preceding visit pairs.
#[test]
fn sparse_pair_lookup() {
    let pairs: Vec<_> = (0..1024).map(|i| (i, i + 2)).collect();
    for (left, right, expected) in [
        (1023, 1025, pairs.last()),
        (1025, 1023, pairs.last()),
        (1024, 1023, None),
    ] {
        let reads = std::cell::Cell::new(0);
        let result = recorded_pair(&pairs, left, right, |pair| {
            reads.set(reads.get() + 1);
            *pair
        });
        assert_eq!(result, expected);
        assert!(reads.get() <= 12);
    }
}

/// Even a representable entry count can overflow the byte layout.
/// No allocation is needed to reject it or to reserve an empty list.
#[test]
fn arrangement_buffer_layout() {
    assert_eq!(
        arrangement_buffer::<CurveArrangementHalfEdge>(usize::MAX),
        Err(CurveArrangementCellError::StorageUnavailable)
    );
    assert_eq!(
        arrangement_buffer::<CurveArrangementHalfEdge>(0)
            .unwrap()
            .capacity(),
        0
    );
}

/// Retain source order for replay after reserving the entire list.
/// Each source still owns any allocations made inside its clone.
pub(crate) fn retain_sources<T: Clone>(sources: &[T]) -> Result<Vec<T>, CurveArrangementCellError> {
    let mut retained = arrangement_buffer(sources.len())?;
    retained.extend_from_slice(sources);
    Ok(retained)
}

/// Grow an arrangement list only when an additional entry survives
/// classification. Return the refusal before publishing the graph.
pub(crate) fn push_arrangement_entry<T>(
    values: &mut Vec<T>,
    value: T,
) -> Result<(), CurveArrangementCellError> {
    values
        .try_reserve(1)
        .map_err(|_| CurveArrangementCellError::StorageUnavailable)?;
    values.push(value);
    Ok(())
}

/// Start a new edge with exactly one contributing fragment. Duplicate
/// images can add further source visits during the same sweep.
fn push_curve_edge(
    edges: &mut Vec<CurveArrangementCellEdge>,
    kind: CurveArrangementCellEdgeKind,
    start: usize,
    end: usize,
    fragment: usize,
) -> Result<(), CurveArrangementCellError> {
    let mut fragments = arrangement_buffer(1)?;
    fragments.push(fragment);
    push_arrangement_entry(
        edges,
        CurveArrangementCellEdge {
            kind,
            start,
            end,
            fragments,
        },
    )
}

/// Schedule already split lines and arcs and require every nontrivial walk's integral.
pub(crate) fn build_line_arc_cell_graph(
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    build_curve_cell_graph(line_fragments, arc_fragments, &[], policy)
}

/// Carry line projections into the common graph alongside real-parameter quadratic
/// restrictions.
pub(crate) fn build_line_quadratic_cell_graph(
    line_fragments: &[MixedLineArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_lines = arrangement_buffer(line_fragments.len())?;
    for fragment in line_fragments {
        converted_lines.push(LineArrangementFragment {
            source_segment: fragment.source_line,
            start: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.start.line,
                point: fragment.start.point.clone(),
                parameter_numerator: fragment.start.parameter_numerator.clone(),
                parameter_denominator: fragment.start.parameter_denominator.clone(),
            },
            end: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.end.line,
                point: fragment.end.point.clone(),
                parameter_numerator: fragment.end.parameter_numerator.clone(),
                parameter_denominator: fragment.end.parameter_denominator.clone(),
            },
            segment: fragment.segment.clone(),
        });
    }
    build_curve_cell_graph(&converted_lines, &[], bezier_fragments, policy)
}

/// Lift rational parameter endpoints to exact reals without changing the restricted
/// controls or source indices.
pub(crate) fn build_quadratic_cell_graph(
    bezier_fragments: &[QuadraticBezierArrangementFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_beziers = arrangement_buffer(bezier_fragments.len())?;
    for fragment in bezier_fragments {
        converted_beziers.push(QuadraticBezierRealFragment {
            source_curve: fragment.source,
            start: QuadraticBezierRealBreakpoint {
                curve: fragment.source,
                parameter: fragment.start.parameter.to_real(),
                point: fragment.curve.start().clone(),
            },
            end: QuadraticBezierRealBreakpoint {
                curve: fragment.source,
                parameter: fragment.end.parameter.to_real(),
                point: fragment.curve.end().clone(),
            },
            curve: fragment.curve.clone(),
        });
    }
    build_curve_cell_graph(&[], &[], &converted_beziers, policy)
}

/// Convert line witnesses for joint ordering with cubic fragments. When
/// all required visits have splits, require signed areas for face walks.
pub(crate) fn build_line_cubic_cell_graph(
    line_fragments: &[MixedCubicLineArrangementFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    walk_mode: WalkMode,
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_lines = arrangement_buffer(line_fragments.len())?;
    for fragment in line_fragments {
        converted_lines.push(LineArrangementFragment {
            source_segment: fragment.source_line,
            start: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.start.line,
                point: fragment.start.point.clone(),
                parameter_numerator: fragment.start.parameter_numerator.clone(),
                parameter_denominator: fragment.start.parameter_denominator.clone(),
            },
            end: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.end.line,
                point: fragment.end.point.clone(),
                parameter_numerator: fragment.end.parameter_numerator.clone(),
                parameter_denominator: fragment.end.parameter_denominator.clone(),
            },
            segment: fragment.segment.clone(),
        });
    }
    build_curve_cell_graph_full(
        &converted_lines,
        &[],
        &[],
        cubic_fragments,
        &[],
        walk_mode,
        policy,
    )
}

/// Preserve line, arc and polynomial fragments and homogeneous conic controls in one
/// graph. The caller can withhold walks or retain unresolved area decisions.
pub(crate) fn build_line_mixed_bezier_cell_graph(
    line_fragments: &[MixedLineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticBezierRealFragment],
    walk_mode: WalkMode,
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_lines = arrangement_buffer(line_fragments.len())?;
    for fragment in line_fragments {
        converted_lines.push(LineArrangementFragment {
            source_segment: fragment.source_line,
            start: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.start.line,
                point: fragment.start.point.clone(),
                parameter_numerator: fragment.start.parameter_numerator.clone(),
                parameter_denominator: fragment.start.parameter_denominator.clone(),
            },
            end: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.end.line,
                point: fragment.end.point.clone(),
                parameter_numerator: fragment.end.parameter_numerator.clone(),
                parameter_denominator: fragment.end.parameter_denominator.clone(),
            },
            segment: fragment.segment.clone(),
        });
    }
    let mut converted_conics = arrangement_buffer(conic_fragments.len())?;
    for fragment in conic_fragments {
        converted_conics.push(RationalQuadraticCellFragment {
            source_curve: fragment.source_curve,
            start_point: fragment.start.point.clone(),
            end_point: fragment.end.point.clone(),
            start_control: fragment.start_control.clone(),
            control: fragment.control.clone(),
            end_control: fragment.end_control.clone(),
        });
    }
    build_curve_cell_graph_full(
        &converted_lines,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        &converted_conics,
        walk_mode,
        policy,
    )
}

/// Lift rational breakpoints and retain each restricted cubic for exact endpoint
/// ordering and integration.
pub(crate) fn build_cubic_cell_graph(
    cubic_fragments: &[CubicBezierArrangementFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_cubics = arrangement_buffer(cubic_fragments.len())?;
    for fragment in cubic_fragments {
        converted_cubics.push(CubicBezierRealFragment {
            source_curve: fragment.source,
            start: CubicBezierRealBreakpoint {
                curve: fragment.source,
                parameter: fragment.start.parameter.to_real(),
                point: fragment.curve.start().clone(),
            },
            end: CubicBezierRealBreakpoint {
                curve: fragment.source,
                parameter: fragment.end.parameter.to_real(),
                point: fragment.curve.end().clone(),
            },
            curve: fragment.curve.clone(),
        });
    }
    build_curve_cell_graph_with_cubics(&[], &[], &[], &converted_cubics, policy)
}

/// Adapt projected line visits and restricted conics using their already certified
/// affine endpoints. The caller selects whether to link half-edges.
pub(crate) fn build_line_rational_quadratic_cell_graph(
    line_fragments: &[MixedConicLineArrangementFragment],
    conic_fragments: &[RationalQuadraticBezierRealFragment],
    walk_mode: WalkMode,
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_lines = arrangement_buffer(line_fragments.len())?;
    for fragment in line_fragments {
        converted_lines.push(LineArrangementFragment {
            source_segment: fragment.source_line,
            start: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.start.line,
                point: fragment.start.point.clone(),
                parameter_numerator: fragment.start.parameter_numerator.clone(),
                parameter_denominator: fragment.start.parameter_denominator.clone(),
            },
            end: crate::arrangement::LineArrangementBreakpoint {
                segment: fragment.end.line,
                point: fragment.end.point.clone(),
                parameter_numerator: fragment.end.parameter_numerator.clone(),
                parameter_denominator: fragment.end.parameter_denominator.clone(),
            },
            segment: fragment.segment.clone(),
        });
    }
    let mut converted_conics = arrangement_buffer(conic_fragments.len())?;
    for fragment in conic_fragments {
        converted_conics.push(RationalQuadraticCellFragment {
            source_curve: fragment.source_curve,
            start_point: fragment.start.point.clone(),
            end_point: fragment.end.point.clone(),
            start_control: fragment.start_control.clone(),
            control: fragment.control.clone(),
            end_control: fragment.end_control.clone(),
        });
    }
    build_curve_cell_graph_full(
        &converted_lines,
        &[],
        &[],
        &[],
        &converted_conics,
        walk_mode,
        policy,
    )
}

/// Project both endpoints of each homogeneous restriction before vertex matching.
/// Refuse a failed projection but allow unavailable face areas.
pub(crate) fn build_rational_quadratic_cell_graph(
    conic_fragments: &[RationalQuadraticBezierArrangementFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut converted_conics = arrangement_buffer(conic_fragments.len())?;
    for fragment in conic_fragments {
        converted_conics.push(rational_quadratic_cell_fragment_from_arrangement(
            fragment, policy,
        )?);
    }
    build_curve_cell_graph_full(
        &[],
        &[],
        &[],
        &[],
        &converted_conics,
        WalkMode::RetainUnresolved,
        policy,
    )
}

/// Send retained circular fragments, including complete turns, to the required-area
/// path.
pub(crate) fn build_explicit_arc_cell_graph(
    arc_fragments: &[ExplicitArcArrangementFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    build_curve_cell_graph(&[], arc_fragments, &[], policy)
}

/// Assemble lines, arcs and quadratic fragments with no cubic or conic sources.
fn build_curve_cell_graph(
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    build_curve_cell_graph_with_cubics(line_fragments, arc_fragments, bezier_fragments, &[], policy)
}

/// Require a signed-area decision for walks over lines, arcs and polynomial fragments.
fn build_curve_cell_graph_with_cubics(
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    build_curve_cell_graph_full(
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        &[],
        WalkMode::RequireAvailable,
        policy,
    )
}

/// Whether split evidence permits walks and how to handle missing areas.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub(crate) enum WalkMode {
    /// Retain endpoint incidence and local order while contacts await splits.
    IncidenceOnly,
    /// Propagate unavailable integrals or signs as graph construction errors.
    RequireAvailable,
    /// Keep connectivity and report unresolved walks separately from faces.
    RetainUnresolved,
}

/// Retain affine endpoints for incidence and the restricted homogeneous polynomial for
/// ray, tangent and area queries.
#[derive(Clone, Debug, PartialEq)]
struct RationalQuadraticCellFragment {
    /// Original conic index used to distinguish sibling fragments.
    source_curve: usize,
    /// Affine start for vertex matching.
    start_point: Point2,
    /// Affine end for vertex matching.
    end_point: Point2,
    /// Initial weighted coordinates and denominator after restriction.
    start_control: HomogeneousPoint2,
    /// Middle homogeneous coefficient, which can have zero weight.
    control: HomogeneousPoint2,
    /// Final weighted coordinates and denominator after restriction.
    end_control: HomogeneousPoint2,
}

/// Match endpoints, group duplicate native edges, order outgoing twins, then trace and
/// classify walks. Each family must supply all fragments of each source together.
/// Preserve fragment indices even for a shared edge. Vertex and
/// duplicate searches can take quadratic work. The predicate policy supplies no
/// aggregate storage limit. Check required topology buffers before
/// publishing the graph. An optional interior proof can instead leave
/// a resource blocker on its own loop report.
fn build_curve_cell_graph_full(
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    walk_mode: WalkMode,
    policy: PredicatePolicy,
) -> Result<CurveArrangementCellGraph, CurveArrangementCellError> {
    let mut vertices = Vec::new();
    let mut edges = Vec::new();

    for (fragment_index, fragment) in line_fragments.iter().enumerate() {
        let start = curve_vertex_index(&mut vertices, fragment.segment.start(), policy)?;
        let end = curve_vertex_index(&mut vertices, fragment.segment.end(), policy)?;
        if start == end {
            continue;
        }
        if let Some(edge) = edges
            .iter_mut()
            .find(|edge: &&mut CurveArrangementCellEdge| {
                edge.kind == CurveArrangementCellEdgeKind::Line
                    && ((edge.start == start && edge.end == end)
                        || (edge.start == end && edge.end == start))
            })
        {
            push_arrangement_entry(&mut edge.fragments, fragment_index)?;
        } else {
            push_curve_edge(
                &mut edges,
                CurveArrangementCellEdgeKind::Line,
                start,
                end,
                fragment_index,
            )?;
        }
    }

    for (fragment_index, fragment) in arc_fragments.iter().enumerate() {
        let start = curve_vertex_index(&mut vertices, fragment.arc.start(), policy)?;
        let end = curve_vertex_index(&mut vertices, fragment.arc.end(), policy)?;
        if let Some(edge) = find_duplicate_curve_edge(
            &mut edges,
            CurveArrangementCellEdgeKind::ExplicitArc,
            start,
            end,
            fragment.source_arc,
            |i| arc_fragments[i].source_arc,
            |first| explicit_arc_fragments_same_image(&arc_fragments[first], fragment, policy),
        ) {
            push_arrangement_entry(&mut edge.fragments, fragment_index)?;
        } else {
            push_curve_edge(
                &mut edges,
                CurveArrangementCellEdgeKind::ExplicitArc,
                start,
                end,
                fragment_index,
            )?;
        }
    }

    for (fragment_index, fragment) in bezier_fragments.iter().enumerate() {
        let start = curve_vertex_index(&mut vertices, fragment.curve.start(), policy)?;
        let end = curve_vertex_index(&mut vertices, fragment.curve.end(), policy)?;
        if start == end {
            continue;
        }
        if let Some(edge) = find_duplicate_curve_edge(
            &mut edges,
            CurveArrangementCellEdgeKind::QuadraticBezier,
            start,
            end,
            fragment.source_curve,
            |i| bezier_fragments[i].source_curve,
            |first| quadratic_fragments_same_image(&bezier_fragments[first], fragment, policy),
        ) {
            push_arrangement_entry(&mut edge.fragments, fragment_index)?;
        } else {
            push_curve_edge(
                &mut edges,
                CurveArrangementCellEdgeKind::QuadraticBezier,
                start,
                end,
                fragment_index,
            )?;
        }
    }

    for (fragment_index, fragment) in cubic_fragments.iter().enumerate() {
        let start = curve_vertex_index(&mut vertices, fragment.curve.start(), policy)?;
        let end = curve_vertex_index(&mut vertices, fragment.curve.end(), policy)?;
        if start == end {
            // A closed cubic based at P has doubled area
            // 3 cross(C0 - P, C1 - P) / 10. Only collinear controls
            // retrace a line. Otherwise both directions of this loop
            // belong in the same vertex's outgoing list.
            match orient2(
                fragment.curve.start(),
                fragment.curve.control0(),
                fragment.curve.control1(),
                policy,
            )
            .value()
            {
                Some(Sign::Zero) => continue,
                Some(Sign::Positive | Sign::Negative) => {}
                None => {
                    return Err(CurveArrangementCellError::UndecidableCellOrder { vertex: start });
                }
            }
        }
        if let Some(edge) = find_duplicate_curve_edge(
            &mut edges,
            CurveArrangementCellEdgeKind::CubicBezier,
            start,
            end,
            fragment.source_curve,
            |i| cubic_fragments[i].source_curve,
            |first| cubic_fragments_same_image(&cubic_fragments[first], fragment, policy),
        ) {
            push_arrangement_entry(&mut edge.fragments, fragment_index)?;
        } else {
            push_curve_edge(
                &mut edges,
                CurveArrangementCellEdgeKind::CubicBezier,
                start,
                end,
                fragment_index,
            )?;
        }
    }

    for (fragment_index, fragment) in conic_fragments.iter().enumerate() {
        let start = curve_vertex_index(&mut vertices, &fragment.start_point, policy)?;
        let end = curve_vertex_index(&mut vertices, &fragment.end_point, policy)?;
        if start == end {
            continue;
        }
        if let Some(edge) = find_duplicate_curve_edge(
            &mut edges,
            CurveArrangementCellEdgeKind::RationalQuadraticBezier,
            start,
            end,
            fragment.source_curve,
            |i| conic_fragments[i].source_curve,
            |first| conic_fragments_same_image(&conic_fragments[first], fragment, policy),
        ) {
            push_arrangement_entry(&mut edge.fragments, fragment_index)?;
        } else {
            push_curve_edge(
                &mut edges,
                CurveArrangementCellEdgeKind::RationalQuadraticBezier,
                start,
                end,
                fragment_index,
            )?;
        }
    }

    let twins = edges
        .len()
        .checked_mul(2)
        .ok_or(CurveArrangementCellError::StorageUnavailable)?;
    let mut half_edges = arrangement_buffer(twins)?;
    for (edge_index, edge) in edges.iter().enumerate() {
        let forward = half_edges.len();
        let reverse = forward + 1;
        half_edges.push(CurveArrangementHalfEdge {
            edge: edge_index,
            from: edge.start,
            to: edge.end,
            twin: reverse,
            next: None,
        });
        half_edges.push(CurveArrangementHalfEdge {
            edge: edge_index,
            from: edge.end,
            to: edge.start,
            twin: forward,
            next: None,
        });
        push_arrangement_entry(&mut vertices[edge.start].outgoing_half_edges, forward)?;
        push_arrangement_entry(&mut vertices[edge.end].outgoing_half_edges, reverse)?;
    }

    for vertex in 0..vertices.len() {
        sort_curve_outgoing_half_edges(
            vertex,
            &mut vertices,
            &edges,
            &half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        )?;
    }
    if walk_mode == WalkMode::IncidenceOnly {
        return Ok(CurveArrangementCellGraph {
            vertices,
            edges,
            half_edges,
            ..CurveArrangementCellGraph::empty()
        });
    }
    assign_curve_half_edge_successors(&vertices, &mut half_edges);
    let (faces, unresolved_walks) = curve_cell_faces(
        &vertices,
        &edges,
        &half_edges,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
        walk_mode,
        policy,
    )?;
    let loop_roles = curve_loop_role_reports(
        &vertices,
        &edges,
        &half_edges,
        &faces,
        &unresolved_walks,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
        policy,
    )?;

    Ok(CurveArrangementCellGraph {
        vertices,
        edges,
        half_edges,
        faces,
        unresolved_walks,
        loop_roles,
    })
}

/// Reuse the first equal endpoint or append a new vertex. Refuse an unresolved
/// comparison before choosing connectivity.
fn curve_vertex_index(
    vertices: &mut Vec<CurveArrangementCellVertex>,
    point: &Point2,
    policy: PredicatePolicy,
) -> Result<usize, CurveArrangementCellError> {
    for (index, vertex) in vertices.iter().enumerate() {
        match point2_equal(&vertex.point, point, policy).value() {
            Some(true) => return Ok(index),
            Some(false) => {}
            None => return Err(CurveArrangementCellError::UndecidablePointEquality),
        }
    }
    let index = vertices.len();
    push_arrangement_entry(
        vertices,
        CurveArrangementCellVertex {
            point: point.clone(),
            outgoing_half_edges: Vec::new(),
        },
    )?;
    Ok(index)
}

/// Match equal or reversed native spans across sources, keeping one visit
/// per source on each edge. Builders emit fragments grouped by source, so
/// only the last contributor can belong to the incoming source. Compare the
/// geometry against the first contributor, which defines the edge traversal.
/// A common support or matching endpoints alone do not establish equality.
fn find_duplicate_curve_edge(
    edges: &mut [CurveArrangementCellEdge],
    kind: CurveArrangementCellEdgeKind,
    start: usize,
    end: usize,
    source: usize,
    source_of: impl Fn(usize) -> usize,
    mut same_image: impl FnMut(usize) -> bool,
) -> Option<&mut CurveArrangementCellEdge> {
    edges.iter_mut().find(|edge| {
        edge.kind == kind
            && ((edge.start == start && edge.end == end)
                || (edge.start == end && edge.end == start))
            && edge
                .fragments
                .last()
                .is_some_and(|&last| source_of(last) != source)
            && same_image(edge.fragments[0])
    })
}

/// Accept scalar equality for duplicate recognition only on a decided tie.
fn real_equal(left: &Real, right: &Real, policy: PredicatePolicy) -> bool {
    compare_reals(left, right, policy).value() == Some(Ordering::Equal)
}

/// Require decided coordinate equality before combining two native edges.
fn point_equal(left: &Point2, right: &Point2, policy: PredicatePolicy) -> bool {
    point2_equal(left, right, policy).value() == Some(true)
}

/// Compare all three stored components. Proportional triples alone do not qualify for
/// this duplicate test.
fn homogeneous_point_equal(
    left: &HomogeneousPoint2,
    right: &HomogeneousPoint2,
    policy: PredicatePolicy,
) -> bool {
    real_equal(&left.x, &right.x, policy)
        && real_equal(&left.y, &right.y, policy)
        && real_equal(&left.w, &right.w, policy)
}

/// Match arcs by circle, endpoint order and sweep direction, including reversal.
fn explicit_arc_fragments_same_image(
    left: &ExplicitArcArrangementFragment,
    right: &ExplicitArcArrangementFragment,
    policy: PredicatePolicy,
) -> bool {
    let same_circle = point_equal(left.arc.center(), right.arc.center(), policy)
        && real_equal(left.arc.radius(), right.arc.radius(), policy);
    if !same_circle {
        return false;
    }
    let same_orientation = left.arc.direction() == right.arc.direction()
        && point_equal(left.arc.start(), right.arc.start(), policy)
        && point_equal(left.arc.end(), right.arc.end(), policy);
    let opposite_orientation = left.arc.direction() != right.arc.direction()
        && point_equal(left.arc.start(), right.arc.end(), policy)
        && point_equal(left.arc.end(), right.arc.start(), policy);
    same_orientation || opposite_orientation
}

/// Match all three quadratic controls in either traversal direction.
fn quadratic_fragments_same_image(
    left: &QuadraticBezierRealFragment,
    right: &QuadraticBezierRealFragment,
    policy: PredicatePolicy,
) -> bool {
    let same_orientation = point_equal(left.curve.start(), right.curve.start(), policy)
        && point_equal(left.curve.control(), right.curve.control(), policy)
        && point_equal(left.curve.end(), right.curve.end(), policy);
    let opposite_orientation = point_equal(left.curve.start(), right.curve.end(), policy)
        && point_equal(left.curve.control(), right.curve.control(), policy)
        && point_equal(left.curve.end(), right.curve.start(), policy);
    same_orientation || opposite_orientation
}

/// Compare all four controls, swapping the interior pair for reverse traversal.
fn cubic_fragments_same_image(
    left: &CubicBezierRealFragment,
    right: &CubicBezierRealFragment,
    policy: PredicatePolicy,
) -> bool {
    let same_orientation = point_equal(left.curve.start(), right.curve.start(), policy)
        && point_equal(left.curve.control0(), right.curve.control0(), policy)
        && point_equal(left.curve.control1(), right.curve.control1(), policy)
        && point_equal(left.curve.end(), right.curve.end(), policy);
    let opposite_orientation = point_equal(left.curve.start(), right.curve.end(), policy)
        && point_equal(left.curve.control0(), right.curve.control1(), policy)
        && point_equal(left.curve.control1(), right.curve.control0(), policy)
        && point_equal(left.curve.end(), right.curve.start(), policy);
    same_orientation || opposite_orientation
}

/// Compare restricted homogeneous triples in either traversal direction.
fn conic_fragments_same_image(
    left: &RationalQuadraticCellFragment,
    right: &RationalQuadraticCellFragment,
    policy: PredicatePolicy,
) -> bool {
    let same_orientation =
        homogeneous_point_equal(&left.start_control, &right.start_control, policy)
            && homogeneous_point_equal(&left.control, &right.control, policy)
            && homogeneous_point_equal(&left.end_control, &right.end_control, policy);
    let opposite_orientation =
        homogeneous_point_equal(&left.start_control, &right.end_control, policy)
            && homogeneous_point_equal(&left.control, &right.control, policy)
            && homogeneous_point_equal(&left.end_control, &right.start_control, policy);
    same_orientation || opposite_orientation
}

/// Accumulate ranks during the pairwise certification pass. Each comparison
/// runs once in source order. A missing decision or inconsistent rank reports
/// the incident vertex before any successor can use the order.
#[allow(clippy::too_many_arguments)]
fn sort_curve_outgoing_half_edges(
    vertex: usize,
    vertices: &mut [CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Result<(), CurveArrangementCellError> {
    let outgoing = &mut vertices[vertex].outgoing_half_edges;
    if outgoing.len() < 2 {
        return Ok(());
    }
    // Ordinary splits and two-curve contacts have at most four departures.
    let mut small = [0usize; 4];
    let mut large;
    let ranks = if outgoing.len() <= small.len() {
        &mut small[..outgoing.len()]
    } else {
        large = arrangement_buffer(outgoing.len())?;
        large.resize(outgoing.len(), 0);
        &mut large[..]
    };
    for left in 0..outgoing.len() {
        for right in (left + 1)..outgoing.len() {
            let order = compare_curve_half_edge_angle(
                outgoing[left],
                outgoing[right],
                edges,
                half_edges,
                line_fragments,
                arc_fragments,
                bezier_fragments,
                cubic_fragments,
                conic_fragments,
                policy,
            )
            .ok_or(CurveArrangementCellError::UndecidableCellOrder { vertex })?;
            let later = if order == Ordering::Greater {
                left
            } else {
                right
            };
            ranks[later] += 1;
        }
    }
    for i in 0..ranks.len() {
        while ranks[i] != i {
            let destination = ranks[i];
            if ranks[destination] == destination {
                return Err(CurveArrangementCellError::UndecidableCellOrder { vertex });
            }
            ranks.swap(i, destination);
            outgoing.swap(i, destination);
        }
    }
    Ok(())
}

/// Compare outgoing rays by half-plane and determinant. For a line,
/// a retained endpoint order can settle the half-plane even when
/// subtraction obscures the sign of a small displacement. On a common ray,
/// compare local graphs from the first coefficient where they differ.
/// An unresolved comparison prevents publication of this vertex order.
#[allow(clippy::too_many_arguments)]
fn compare_curve_half_edge_angle(
    left: usize,
    right: usize,
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Option<Ordering> {
    if left == right {
        return Some(Ordering::Equal);
    }
    let left_vector = curve_half_edge_direction(
        left,
        edges,
        half_edges,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
        policy,
    )?;
    let right_vector = curve_half_edge_direction(
        right,
        edges,
        half_edges,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
        policy,
    )?;
    let upper = |index: usize, vector: &Point2| {
        direction_upper_half(&vector.x, &vector.y, policy).or_else(|| {
            let half = &half_edges[index];
            let edge = &edges[half.edge];
            if edge.kind != CurveArrangementCellEdgeKind::Line {
                return None;
            }
            // The first fragment defines the edge's forward traversal.
            // Increasing y, then increasing x on a tie, selects the
            // upper half. The twin reverses both coordinate orders.
            let [x, y] = line_fragments[edge.fragments[0]]
                .segment
                .facts()
                .endpoint_order;
            match y.then(x) {
                Ordering::Less => Some(index < half.twin),
                Ordering::Greater => Some(index > half.twin),
                Ordering::Equal => None,
            }
        })
    };
    let left_upper = upper(left, &left_vector)?;
    let right_upper = upper(right, &right_vector)?;
    match (left_upper, right_upper) {
        (true, false) => return Some(Ordering::Less),
        (false, true) => return Some(Ordering::Greater),
        _ => {}
    }
    match compare_reals(&cross(&left_vector, &right_vector), &Real::zero(), policy).value()? {
        Ordering::Greater => Some(Ordering::Less),
        Ordering::Less => Some(Ordering::Greater),
        Ordering::Equal => {
            let branch = |index: usize| {
                let half = &half_edges[index];
                departure::Departure::new(
                    &left_vector,
                    &edges[half.edge],
                    index < half.twin,
                    arc_fragments,
                    bezier_fragments,
                    cubic_fragments,
                    conic_fragments,
                )
            };
            let order = branch(left).compare(branch(right), policy)?;
            // Coincident edges must be adjacent in opposite orders at their
            // two ends. Otherwise a walk can switch sides of the shared
            // span and cancel a genuine face against its exterior. Vertex
            // indices choose a consistent end without a new scalar decision.
            let a = &half_edges[left];
            let b = &half_edges[right];
            Some(order.then_with(|| a.to.cmp(&b.to)).then_with(|| {
                if a.from > a.to {
                    b.edge.cmp(&a.edge)
                } else {
                    a.edge.cmp(&b.edge)
                }
            }))
        }
    }
}

/// Outgoing direction of a half-edge at its source vertex.
///
/// A Bezier or conic fragment that starts at a turning point of its source
/// curve has a vanishing first derivative there. Its outgoing direction is
/// then the first nonvanishing Bernstein difference: with `P1 = P0` the
/// curve leaves along `P2 - P0` (using homogeneous differences for a
/// conic). A cubic with three coincident initial controls leaves along
/// `P3 - P0`. Apply the same rule in reverse at the opposite endpoint.
/// Decline an undecided comparison or a fully stationary fragment.
#[allow(clippy::too_many_arguments)]
fn curve_half_edge_direction(
    half_edge: usize,
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Option<Point2> {
    let tangent = curve_half_edge_tangent(
        half_edge,
        edges,
        half_edges,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
    );
    if !components_are_zero(&tangent, policy)? {
        return Some(tangent);
    }
    let half = &half_edges[half_edge];
    let edge = &edges[half.edge];
    let forward = half_edge < half.twin;
    let direction = match edge.kind {
        CurveArrangementCellEdgeKind::Line | CurveArrangementCellEdgeKind::ExplicitArc => {
            return None;
        }
        CurveArrangementCellEdgeKind::QuadraticBezier => {
            let curve = &bezier_fragments[edge.fragments[0]].curve;
            let (from, to) = if forward {
                (curve.start(), curve.end())
            } else {
                (curve.end(), curve.start())
            };
            return stationary_endpoint_direction(from, None, to, policy);
        }
        CurveArrangementCellEdgeKind::CubicBezier => {
            let curve = &cubic_fragments[edge.fragments[0]].curve;
            return if forward {
                stationary_endpoint_direction(
                    curve.start(),
                    Some(curve.control1()),
                    curve.end(),
                    policy,
                )
            } else {
                stationary_endpoint_direction(
                    curve.end(),
                    Some(curve.control0()),
                    curve.start(),
                    policy,
                )
            };
        }
        CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
            let fragment = &conic_fragments[edge.fragments[0]];
            if forward {
                homogeneous_endpoint_tangent(&fragment.start_control, &fragment.end_control)
            } else {
                homogeneous_endpoint_tangent(&fragment.end_control, &fragment.start_control)
            }
        }
    };
    if components_are_zero(&direction, policy)? {
        None
    } else {
        Some(direction)
    }
}

/// Resolve a certified zero first derivative in outgoing control order.
/// A cubic can leave along the second control difference before the chord.
/// A quadratic goes directly to the chord, as does a stationary rational
/// quadratic with positive endpoint weights in affine coordinates.
/// Decline constant pieces and unresolved zero tests.
pub(crate) fn stationary_endpoint_direction(
    from: &Point2,
    second: Option<&Point2>,
    last: &Point2,
    policy: PredicatePolicy,
) -> Option<Point2> {
    for next in second.into_iter().chain([last]) {
        let direction = Point2::new(
            next.x.clone() - from.x.clone(),
            next.y.clone() - from.y.clone(),
        );
        if !components_are_zero(&direction, policy)? {
            return Some(direction);
        }
    }
    None
}

/// Take the first fragment's endpoint derivative, reversing the terminal direction for
/// the twin. A stationary endpoint can give zero.
#[allow(clippy::too_many_arguments)]
fn curve_half_edge_tangent(
    half_edge: usize,
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
) -> Point2 {
    let half = &half_edges[half_edge];
    let edge = &edges[half.edge];
    match edge.kind {
        CurveArrangementCellEdgeKind::Line => {
            let fragment = &line_fragments[edge.fragments[0]];
            if half_edge < half.twin {
                Point2::new(
                    fragment.segment.end().x.clone() - fragment.segment.start().x.clone(),
                    fragment.segment.end().y.clone() - fragment.segment.start().y.clone(),
                )
            } else {
                Point2::new(
                    fragment.segment.start().x.clone() - fragment.segment.end().x.clone(),
                    fragment.segment.start().y.clone() - fragment.segment.end().y.clone(),
                )
            }
        }
        CurveArrangementCellEdgeKind::ExplicitArc => {
            let fragment = &arc_fragments[edge.fragments[0]];
            if half_edge < half.twin {
                fragment.arc.start_tangent()
            } else {
                let tangent = fragment.arc.end_tangent();
                Point2::new(-tangent.x, -tangent.y)
            }
        }
        CurveArrangementCellEdgeKind::QuadraticBezier => {
            let fragment = &bezier_fragments[edge.fragments[0]];
            if half_edge < half.twin {
                quadratic_start_tangent(fragment)
            } else {
                let tangent = quadratic_end_tangent(fragment);
                Point2::new(-tangent.x, -tangent.y)
            }
        }
        CurveArrangementCellEdgeKind::CubicBezier => {
            let fragment = &cubic_fragments[edge.fragments[0]];
            if half_edge < half.twin {
                cubic_start_tangent(fragment)
            } else {
                let tangent = cubic_end_tangent(fragment);
                Point2::new(-tangent.x, -tangent.y)
            }
        }
        CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
            let fragment = &conic_fragments[edge.fragments[0]];
            if half_edge < half.twin {
                rational_quadratic_start_tangent(fragment)
            } else {
                let tangent = rational_quadratic_end_tangent(fragment);
                Point2::new(-tangent.x, -tangent.y)
            }
        }
    }
}

/// At the destination take the cyclic predecessor of the arriving edge's twin. A
/// missing twin leaves the successor unset.
fn assign_curve_half_edge_successors(
    vertices: &[CurveArrangementCellVertex],
    half_edges: &mut [CurveArrangementHalfEdge],
) {
    for half_edge in half_edges.iter_mut() {
        let twin = half_edge.twin;
        let vertex = half_edge.to;
        let outgoing = &vertices[vertex].outgoing_half_edges;
        let Some(position) = outgoing.iter().position(|candidate| *candidate == twin) else {
            continue;
        };
        let next_position = if position == 0 {
            outgoing.len() - 1
        } else {
            position - 1
        };
        half_edge.next = Some(outgoing[next_position]);
    }
}

/// Walk unvisited successors. Ignore open chains, cancel bridge pairs for integration
/// and classify closed walks by the sign of doubled area.
#[allow(clippy::too_many_arguments)]
fn curve_cell_faces(
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    walk_mode: WalkMode,
    policy: PredicatePolicy,
) -> Result<
    (
        Vec<CurveArrangementCellFace>,
        Vec<CurveArrangementUnresolvedWalk>,
    ),
    CurveArrangementCellError,
> {
    let mut visited = arrangement_buffer(half_edges.len())?;
    visited.resize(half_edges.len(), false);
    let mut faces = Vec::new();
    let mut unresolved = Vec::new();
    for start in 0..half_edges.len() {
        if visited[start] {
            continue;
        }
        let mut cycle = Vec::new();
        let mut current = start;
        loop {
            if visited[current] {
                break;
            }
            visited[current] = true;
            push_arrangement_entry(&mut cycle, current)?;
            let Some(next) = half_edges[current].next else {
                break;
            };
            current = next;
            if current == start {
                break;
            }
        }
        if current != start {
            continue;
        }
        let mut area_cycle = cycle_without_canceling_twins(&cycle, half_edges).peekable();
        if area_cycle.peek().is_none() {
            continue;
        }
        let area = signed_curve_face_area_twice(
            area_cycle,
            vertices,
            edges,
            half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        );
        let area = match area {
            Ok(area) => area,
            Err(half_edge) if walk_mode == WalkMode::RetainUnresolved => {
                push_arrangement_entry(
                    &mut unresolved,
                    CurveArrangementUnresolvedWalk::Integral { half_edge },
                )?;
                continue;
            }
            Err(_) => {
                return Err(CurveArrangementCellError::UndecidableCellArea {
                    edge: half_edges[start].edge,
                });
            }
        };
        let class = match compare_reals(&area, &Real::zero(), policy) {
            PredicateOutcome::Decided { value, .. } => match value {
                Ordering::Equal => continue,
                Ordering::Greater => CurveArrangementCellFaceClass::Bounded,
                Ordering::Less => CurveArrangementCellFaceClass::Exterior,
            },
            PredicateOutcome::Unknown { needed, stage }
                if walk_mode == WalkMode::RetainUnresolved =>
            {
                push_arrangement_entry(
                    &mut unresolved,
                    CurveArrangementUnresolvedWalk::Sign {
                        half_edge: start,
                        signed_area_twice: area,
                        needed,
                        stage,
                    },
                )?;
                continue;
            }
            PredicateOutcome::Unknown { .. } => {
                return Err(CurveArrangementCellError::UndecidableCellArea {
                    edge: half_edges[start].edge,
                });
            }
        };
        push_arrangement_entry(
            &mut faces,
            CurveArrangementCellFace {
                half_edges: cycle,
                signed_area_twice: area,
                class,
            },
        )?;
    }
    Ok((faces, unresolved))
}

/// Classify simple nested or disjoint walks by the parity of strictly enclosing loops.
/// Unresolved walks may be containers. Only a complete walk inventory can
/// establish depth zero for a lone bounded face without a representative.
/// Report and container storage is required even when a role is uncertain.
#[allow(clippy::too_many_arguments)]
fn curve_loop_role_reports(
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    faces: &[CurveArrangementCellFace],
    unresolved_walks: &[CurveArrangementUnresolvedWalk],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Result<Vec<CurveArrangementLoopRoleReport>, CurveArrangementCellError> {
    let mut reports = arrangement_buffer(faces.len())?;
    let bounded_face_count = faces
        .iter()
        .filter(|face| face.class == CurveArrangementCellFaceClass::Bounded)
        .count();
    for (face_index, face) in faces.iter().enumerate() {
        if face.class == CurveArrangementCellFaceClass::Exterior {
            reports.push(CurveArrangementLoopRoleReport {
                face: face_index,
                class: CurveArrangementLoopRoleClass::Exterior,
                representative: None,
                containment_depth: None,
                containers: Vec::new(),
                blocker: None,
            });
            continue;
        }

        let representative = native_face_representative(
            face,
            vertices,
            edges,
            half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        );
        if bounded_face_count == 1 && unresolved_walks.is_empty() {
            // An isolated nonzero native face has containment depth zero
            // without needing a ray against any other loop. This is still
            // Yap's exact-object boundary: the face already exists only after
            // exact half-edge ordering and exact Green-area replay. When a
            // representative is available it is retained for later point
            // location diagnostics, but it is not needed to prove depth zero.
            let (representative, blocker) = match representative {
                Ok(point) => (Some(point), None),
                Err(CurveArrangementLoopRoleBlocker::Representative) => (None, None),
                Err(reason) => (None, Some(reason)),
            };
            reports.push(CurveArrangementLoopRoleReport {
                face: face_index,
                class: CurveArrangementLoopRoleClass::Material,
                representative,
                containment_depth: Some(0),
                containers: Vec::new(),
                blocker,
            });
            continue;
        }

        let representative = match representative {
            Ok(point) => point,
            Err(reason) => {
                reports.push(uncertain_loop_role(face_index, reason));
                continue;
            }
        };

        let mut containers = Vec::new();
        // Preserve proved containers even when another walk could change
        // the final parity. A local failure retains its own diagnostic.
        let mut blocker =
            (!unresolved_walks.is_empty()).then_some(CurveArrangementLoopRoleBlocker::Area);
        for (other_index, other_face) in faces.iter().enumerate() {
            if other_index == face_index
                || other_face.class == CurveArrangementCellFaceClass::Exterior
            {
                continue;
            }
            match classify_point_against_native_face(
                &representative,
                other_face,
                vertices,
                edges,
                half_edges,
                line_fragments,
                arc_fragments,
                bezier_fragments,
                cubic_fragments,
                conic_fragments,
                policy,
            ) {
                contact @ (NativePointFaceClassification::Inside
                | NativePointFaceClassification::Boundary) => {
                    // The witness is inside this walk, but it can also fall
                    // inside a nested child or on that child's boundary.
                    match compare_reals(
                        &other_face.signed_area_twice,
                        &face.signed_area_twice,
                        policy,
                    )
                    .value()
                    {
                        Some(Ordering::Less) => continue,
                        Some(Ordering::Greater)
                            if contact == NativePointFaceClassification::Inside =>
                        {
                            push_arrangement_entry(&mut containers, other_index)?
                        }
                        Some(Ordering::Equal | Ordering::Greater) => {
                            blocker = Some(CurveArrangementLoopRoleBlocker::BoundaryContact);
                            break;
                        }
                        None => {
                            blocker = Some(CurveArrangementLoopRoleBlocker::UndecidablePredicate);
                            break;
                        }
                    }
                }
                NativePointFaceClassification::Outside => {}
                NativePointFaceClassification::Unknown(reason) => {
                    blocker = Some(reason);
                    break;
                }
            }
        }

        if let Some(blocker) = blocker {
            reports.push(CurveArrangementLoopRoleReport {
                face: face_index,
                class: CurveArrangementLoopRoleClass::Uncertain,
                representative: Some(representative),
                containment_depth: None,
                containers,
                blocker: Some(blocker),
            });
            continue;
        }

        let depth = containers.len();
        reports.push(CurveArrangementLoopRoleReport {
            face: face_index,
            class: if depth % 2 == 0 {
                CurveArrangementLoopRoleClass::Material
            } else {
                CurveArrangementLoopRoleClass::Hole
            },
            representative: Some(representative),
            containment_depth: Some(depth),
            containers,
            blocker: None,
        });
    }
    Ok(reports)
}

/// Record a blocker before a representative or containment depth has been established.
fn uncertain_loop_role(
    face: usize,
    blocker: CurveArrangementLoopRoleBlocker,
) -> CurveArrangementLoopRoleReport {
    CurveArrangementLoopRoleReport {
        face,
        class: CurveArrangementLoopRoleClass::Uncertain,
        representative: None,
        containment_depth: None,
        containers: Vec::new(),
        blocker: Some(blocker),
    }
}

/// Try points halfway from the vertex average to available edge witnesses,
/// then the average itself. As a last resort test the supporting centers
/// of surviving arcs. A center may lie outside a circular segment, so
/// every candidate needs the same strict interior proof. Skip unavailable
/// midpoints. A storage or solver budget refusal ends the search.
#[allow(clippy::too_many_arguments)]
fn native_face_representative(
    face: &CurveArrangementCellFace,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Result<Point2, CurveArrangementLoopRoleBlocker> {
    use CurveArrangementLoopRoleBlocker::{BudgetExhausted, Representative, StorageUnavailable};
    let area_cycle = cycle_without_canceling_twins(&face.half_edges, half_edges);
    let vertex_average = average_cycle_vertices(area_cycle.clone(), vertices, half_edges)?;
    let inside = |candidate: &Point2| match classify_point_against_native_face(
        candidate,
        face,
        vertices,
        edges,
        half_edges,
        line_fragments,
        arc_fragments,
        bezier_fragments,
        cubic_fragments,
        conic_fragments,
        policy,
    ) {
        NativePointFaceClassification::Inside => Ok(true),
        NativePointFaceClassification::Unknown(reason @ (StorageUnavailable | BudgetExhausted)) => {
            Err(reason)
        }
        _ => Ok(false),
    };
    for half_edge in area_cycle.clone() {
        let Some(midpoint) = half_edge_midpoint(
            half_edge,
            vertices,
            edges,
            half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        ) else {
            continue;
        };
        let Some(candidate) = midpoint_between(&vertex_average, &midpoint) else {
            continue;
        };
        if inside(&candidate)? {
            return Ok(candidate);
        }
    }
    // The vertex average is an exact constructed point, not a sampled
    // approximation. It is intentionally only a fallback after edge-midpoint
    // interior probes, because a parent loop's vertex average can lie inside a
    // nested child loop. For symmetric conic lens loops it supplies a stable
    // representative when edge-midpoint rays hit both branches of the same
    // conic. It is still accepted only after the same exact boundary-first ray
    // replay, keeping the representative step inside Yap's exact
    // construction/predicate split.
    if inside(&vertex_average)? {
        return Ok(vertex_average);
    }
    // Near a half turn both the radial sum and the vertex average
    // can be hard to separate from zero. The center needs neither.
    for half_edge in area_cycle {
        let edge = &edges[half_edges[half_edge].edge];
        if edge.kind == CurveArrangementCellEdgeKind::ExplicitArc {
            let center = arc_fragments[edge.fragments[0]].arc.center();
            if inside(center)? {
                return Ok(center.clone());
            }
        }
    }
    Err(Representative)
}

/// Average unique origin vertices exactly. Repeated visits carry no extra weight. An
/// empty walk has no candidate. Preserve a refusal to store the distinct
/// vertex indices as a resource blocker for this probe.
fn average_cycle_vertices(
    cycle: impl Iterator<Item = usize>,
    vertices: &[CurveArrangementCellVertex],
    half_edges: &[CurveArrangementHalfEdge],
) -> Result<Point2, CurveArrangementLoopRoleBlocker> {
    use CurveArrangementLoopRoleBlocker::{Representative, StorageUnavailable};
    let mut unique = Vec::<usize>::new();
    for half_edge in cycle {
        let vertex = half_edges[half_edge].from;
        if !unique.contains(&vertex) {
            unique.try_reserve(1).map_err(|_| StorageUnavailable)?;
            unique.push(vertex);
        }
    }
    if unique.is_empty() {
        return Err(Representative);
    }
    let mut x = Real::zero();
    let mut y = Real::zero();
    for vertex in &unique {
        x += vertices[*vertex].point.x.clone();
        y += vertices[*vertex].point.y.clone();
    }
    let denominator = Real::from(unique.len() as i64);
    Ok(Point2::new(
        div_real(x, denominator.clone()).ok_or(Representative)?,
        div_real(y, denominator).ok_or(Representative)?,
    ))
}

/// Average each coordinate independently for a line or interior probe.
fn midpoint_between(left: &Point2, right: &Point2) -> Option<Point2> {
    Some(Point2::new(
        div_real(left.x.clone() + right.x.clone(), Real::from(2))?,
        div_real(left.y.clone() + right.y.clone(), Real::from(2))?,
    ))
}

/// Construct an exact interior witness for an explicit circular-arc fragment.
///
/// Resolve any missing radial sign before selecting a bisector. An
/// unresolved sweep gives no witness. Half-turns use an exact radial
/// quarter-turn. Minor and major arcs use the
/// symbolic radial bisector `r * (u + v) / |u + v|`, with major arcs taking the
/// antipodal bisector of the complementary minor sweep. The candidate is still
/// accepted only after [`ExplicitCircularArc::classify_point`] replays the
/// retained circle/sweep predicates, matching Yap's exact-object boundary and
/// CGAL-style circular-arc arrangement traits.
fn arc_midpoint_candidate(
    fragment: &ExplicitArcArrangementFragment,
    policy: PredicatePolicy,
) -> Option<Point2> {
    let arc = &fragment.arc;
    let sweep = arc.resolved_sweep_class(policy);
    match sweep {
        ExplicitArcSweepClass::FullCircle => {}
        ExplicitArcSweepClass::HalfTurn => {
            let radial_x = arc.start().x.clone() - arc.center().x.clone();
            let radial_y = arc.start().y.clone() - arc.center().y.clone();
            let candidate = match arc.direction() {
                ArcDirection::Ccw => Point2::new(
                    arc.center().x.clone() - radial_y,
                    arc.center().y.clone() + radial_x,
                ),
                ArcDirection::Cw => Point2::new(
                    arc.center().x.clone() + radial_y,
                    arc.center().y.clone() - radial_x,
                ),
            };
            if arc.classify_point(&candidate, policy) == ExplicitArcPointClassification::OnArc {
                return Some(candidate);
            }
            return None;
        }
        ExplicitArcSweepClass::LessThanHalfTurn | ExplicitArcSweepClass::GreaterThanHalfTurn => {
            // The exact radial bisector is Yap-style retained-object evidence:
            // construct `r * (u + v) / |u + v|` symbolically and then replay the
            // arc sweep predicate. For major arcs the interior midpoint is the
            // antipodal point of the complementary minor-arc bisector.
            let start_x = arc.start().x.clone() - arc.center().x.clone();
            let start_y = arc.start().y.clone() - arc.center().y.clone();
            let end_x = arc.end().x.clone() - arc.center().x.clone();
            let end_y = arc.end().y.clone() - arc.center().y.clone();
            let sum_x = start_x + end_x;
            let sum_y = start_y + end_y;
            let norm_squared = sum_x.clone() * sum_x.clone() + sum_y.clone() * sum_y.clone();
            let norm = norm_squared.sqrt().ok()?;
            let scale = (arc.radius().clone() / norm).ok()?;
            let sign = match sweep {
                ExplicitArcSweepClass::LessThanHalfTurn => Real::one(),
                ExplicitArcSweepClass::GreaterThanHalfTurn => -Real::one(),
                ExplicitArcSweepClass::FullCircle
                | ExplicitArcSweepClass::HalfTurn
                | ExplicitArcSweepClass::Unknown => unreachable!(),
            };
            let candidate = Point2::new(
                arc.center().x.clone() + sign.clone() * scale.clone() * sum_x,
                arc.center().y.clone() + sign * scale * sum_y,
            );
            if arc.classify_point(&candidate, policy) == ExplicitArcPointClassification::OnArc {
                return Some(candidate);
            }
            return None;
        }
        ExplicitArcSweepClass::Unknown => return None,
    }

    let center = arc.center();
    let radius = arc.radius();
    let candidates = [
        Point2::new(center.x.clone(), center.y.clone() + radius.clone()),
        Point2::new(center.x.clone() + radius.clone(), center.y.clone()),
        Point2::new(center.x.clone(), center.y.clone() - radius.clone()),
        Point2::new(center.x.clone() - radius.clone(), center.y.clone()),
    ];
    for candidate in candidates {
        match arc.classify_point(&candidate, policy) {
            ExplicitArcPointClassification::OnArc => {
                if point2_equal(&candidate, arc.start(), policy).value()? {
                    continue;
                }
                if point2_equal(&candidate, arc.end(), policy).value()? {
                    continue;
                }
                return Some(candidate);
            }
            ExplicitArcPointClassification::OnCircleOutsideSweep
            | ExplicitArcPointClassification::OffCircle => {}
            ExplicitArcPointClassification::Unknown => return None,
        }
    }
    None
}

/// Choose an exact edge witness using a line midpoint, a circular sweep witness or the
/// local Bézier parameter one half. A failed projection gives no candidate.
#[allow(clippy::too_many_arguments)]
fn half_edge_midpoint(
    half_edge: usize,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    _line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Option<Point2> {
    let half = &half_edges[half_edge];
    let edge = &edges[half.edge];
    let midpoint = match edge.kind {
        CurveArrangementCellEdgeKind::Line => {
            midpoint_between(&vertices[half.from].point, &vertices[half.to].point)?
        }
        CurveArrangementCellEdgeKind::ExplicitArc => {
            let fragment = &arc_fragments[edge.fragments[0]];
            arc_midpoint_candidate(fragment, policy)?
        }
        CurveArrangementCellEdgeKind::QuadraticBezier => {
            let fragment = &bezier_fragments[edge.fragments[0]];
            eval_quadratic_fragment_half(fragment)
        }
        CurveArrangementCellEdgeKind::CubicBezier => {
            let fragment = &cubic_fragments[edge.fragments[0]];
            eval_cubic_fragment_half(fragment)
        }
        CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
            let fragment = &conic_fragments[edge.fragments[0]];
            eval_conic_fragment_half(fragment, policy)?
        }
    };
    Some(midpoint)
}

/// Horizontal-ray result for a face after removal of canceling bridge traversals.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum NativePointFaceClassification {
    /// An odd number of rightward crossings.
    Inside,
    /// An even number of rightward crossings.
    Outside,
    /// The query lies on an edge of the reduced walk.
    Boundary,
    /// At least one edge prevented a parity decision.
    Unknown(
        /// The first unresolved incidence or crossing.
        CurveArrangementLoopRoleBlocker,
    ),
}

/// Add crossings after removing bridges. Boundary or unresolved incidence ends the
/// query before the parity test.
#[allow(clippy::too_many_arguments)]
fn classify_point_against_native_face(
    point: &Point2,
    face: &CurveArrangementCellFace,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> NativePointFaceClassification {
    let area_cycle = cycle_without_canceling_twins(&face.half_edges, half_edges);
    let mut crossings = 0usize;
    for half_edge in area_cycle {
        match horizontal_ray_crossings(
            point,
            half_edge,
            vertices,
            edges,
            half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        ) {
            RayCrossingResult::Crossings(count) => crossings += count,
            RayCrossingResult::Boundary => return NativePointFaceClassification::Boundary,
            RayCrossingResult::Unknown(reason) => {
                return NativePointFaceClassification::Unknown(reason);
            }
        }
    }
    if crossings % 2 == 1 {
        NativePointFaceClassification::Inside
    } else {
        NativePointFaceClassification::Outside
    }
}

/// Contribution of one oriented edge to a rightward ray query.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum RayCrossingResult {
    /// The edge supplies a finite parity contribution.
    Crossings(
        /// Number of admitted crossings strictly to the right.
        usize,
    ),
    /// The query lies on the edge.
    Boundary,
    /// The edge cannot supply certified parity.
    Unknown(
        /// The predicate or representation blocking this edge.
        CurveArrangementLoopRoleBlocker,
    ),
}

/// Follow the chosen twin for lines. For curves use the first retained
/// fragment in source order. Reversal exchanges the parameter endpoints
/// and preserves which local branches lie below the ray.
#[allow(clippy::too_many_arguments)]
fn horizontal_ray_crossings(
    point: &Point2,
    half_edge: usize,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    _line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let half = &half_edges[half_edge];
    let edge = &edges[half.edge];
    match edge.kind {
        CurveArrangementCellEdgeKind::Line => line_ray_crossing(
            point,
            &vertices[half.from].point,
            &vertices[half.to].point,
            policy,
        ),
        CurveArrangementCellEdgeKind::ExplicitArc => {
            let fragment = &arc_fragments[edge.fragments[0]];
            explicit_arc_ray_crossing(point, fragment, policy)
        }
        CurveArrangementCellEdgeKind::QuadraticBezier => {
            let fragment = &bezier_fragments[edge.fragments[0]];
            quadratic_ray_crossing(point, fragment, policy)
        }
        CurveArrangementCellEdgeKind::CubicBezier => {
            let fragment = &cubic_fragments[edge.fragments[0]];
            cubic_ray_crossing(point, fragment, policy)
        }
        CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
            let fragment = &conic_fragments[edge.fragments[0]];
            conic_ray_crossing(point, fragment, policy)
        }
    }
}

/// Remove opposite traversals of a bridge from the integration or ray query. The stored
/// face still includes both. Scan the original cycle for each twin
/// without allocating a second walk. Cloning restarts at the same position.
fn cycle_without_canceling_twins<'a>(
    cycle: &'a [usize],
    half_edges: &'a [CurveArrangementHalfEdge],
) -> impl Iterator<Item = usize> + Clone + 'a {
    // Bridge spikes in a planar half-edge walk appear as an edge and its twin
    // in the same cycle. They are retained in the face walk for topology
    // replay, but their Green-integral contributions cancel exactly, so area
    // certification evaluates only the non-canceling boundary.
    cycle
        .iter()
        .copied()
        .filter(move |half_edge| !cycle.contains(&half_edges[*half_edge].twin))
}

/// Sum oriented Green integrals in walk order. On failure return the first
/// directed edge whose contribution was unavailable.
#[allow(clippy::too_many_arguments)]
fn signed_curve_face_area_twice(
    cycle: impl Iterator<Item = usize>,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Result<Real, usize> {
    let mut area = Real::zero();
    for half_edge in cycle {
        area += signed_curve_half_edge_area_twice(
            half_edge,
            vertices,
            edges,
            half_edges,
            line_fragments,
            arc_fragments,
            bezier_fragments,
            cubic_fragments,
            conic_fragments,
            policy,
        )
        .ok_or(half_edge)?;
    }
    Ok(area)
}

/// Check boundary membership before counting a line crossing. A nonhorizontal segment
/// owns the upper endpoint ordinate and excludes the lower.
fn line_ray_crossing(
    point: &Point2,
    start: &Point2,
    end: &Point2,
    policy: PredicatePolicy,
) -> RayCrossingResult {
    match point_on_segment(point, start, end, policy) {
        Some(true) => return RayCrossingResult::Boundary,
        Some(false) => {}
        None => {
            return RayCrossingResult::Unknown(
                CurveArrangementLoopRoleBlocker::UndecidablePredicate,
            );
        }
    }
    let start_above = match compare_reals(&start.y, &point.y, policy).value() {
        Some(order) => matches!(order, Ordering::Greater | Ordering::Equal),
        None => {
            return RayCrossingResult::Unknown(
                CurveArrangementLoopRoleBlocker::UndecidablePredicate,
            );
        }
    };
    let end_above = match compare_reals(&end.y, &point.y, policy).value() {
        Some(order) => matches!(order, Ordering::Greater | Ordering::Equal),
        None => {
            return RayCrossingResult::Unknown(
                CurveArrangementLoopRoleBlocker::UndecidablePredicate,
            );
        }
    };
    if start_above == end_above {
        return RayCrossingResult::Crossings(0);
    }
    let dy = end.y.clone() - start.y.clone();
    let numerator = (point.y.clone() - start.y.clone()) * (end.x.clone() - start.x.clone());
    let Some(x) = div_real(start.x.clone() * dy.clone() + numerator, dy) else {
        return RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate);
    };
    ray_x_crossing(point, &x, policy)
}

/// Require a zero determinant and both closed coordinate bounds. Propagate unresolved
/// incidence.
fn point_on_segment(
    point: &Point2,
    start: &Point2,
    end: &Point2,
    policy: PredicatePolicy,
) -> Option<bool> {
    let cross_value = (end.x.clone() - start.x.clone()) * (point.y.clone() - start.y.clone())
        - (end.y.clone() - start.y.clone()) * (point.x.clone() - start.x.clone());
    if compare_reals(&cross_value, &Real::zero(), policy).value()? != Ordering::Equal {
        return Some(false);
    }
    Some(
        real_between_closed(&point.x, &start.x, &end.x, policy)?
            && real_between_closed(&point.y, &start.y, &end.y, policy)?,
    )
}

/// Test boundary incidence first, then intersect the horizontal ray with the
/// support circle and keep only candidates in the selected sweep. An interior
/// extremum touches the ray. At an endpoint only the incident side is present.
fn explicit_arc_ray_crossing(
    point: &Point2,
    fragment: &ExplicitArcArrangementFragment,
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let unknown = RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate);
    let arc = &fragment.arc;
    match arc.classify_point(point, policy) {
        ExplicitArcPointClassification::OnArc => return RayCrossingResult::Boundary,
        ExplicitArcPointClassification::OnCircleOutsideSweep
        | ExplicitArcPointClassification::OffCircle => {}
        ExplicitArcPointClassification::Unknown => return unknown,
    }
    let dy = point.y.clone() - arc.center().y.clone();
    let radicand = arc.radius().clone() * arc.radius().clone() - dy.clone() * dy;
    let (first, second) = match compare_reals(&radicand, &Real::zero(), policy).value() {
        Some(Ordering::Less) => return RayCrossingResult::Crossings(0),
        Some(Ordering::Equal) => (arc.center().x.clone(), None),
        Some(Ordering::Greater) => {
            let Ok(root) = radicand.sqrt() else {
                return unknown;
            };
            (
                arc.center().x.clone() - root.clone(),
                Some(arc.center().x.clone() + root),
            )
        }
        None => return unknown,
    };
    let transverse = second.is_some();
    let mut crossings = 0;
    for x in std::iter::once(first).chain(second) {
        let candidate = Point2::new(x, point.y.clone());
        match arc.classify_point(&candidate, policy) {
            ExplicitArcPointClassification::OnArc => {}
            ExplicitArcPointClassification::OnCircleOutsideSweep
            | ExplicitArcPointClassification::OffCircle => continue,
            ExplicitArcPointClassification::Unknown => return unknown,
        }
        match ray_x_crossing(point, &candidate.x, policy) {
            RayCrossingResult::Crossings(0) => continue,
            RayCrossingResult::Crossings(_) => {}
            other => return other,
        }
        let Some(count) = arc_ray_contribution(arc, &candidate, transverse, policy) else {
            return unknown;
        };
        crossings += count;
    }
    RayCrossingResult::Crossings(crossings)
}

/// A full circle includes both sides of the seam. For a proper arc, test the
/// tangent in source order or, at a pole, the second derivative toward the center.
fn arc_ray_contribution(
    arc: &ExplicitCircularArc,
    candidate: &Point2,
    transverse: bool,
    policy: PredicatePolicy,
) -> Option<usize> {
    if arc.facts().sweep_class == ExplicitArcSweepClass::FullCircle {
        return Some(usize::from(transverse));
    }
    let parameter = if point2_equal(candidate, arc.start(), policy).value()? {
        RayParameter::Start
    } else if point2_equal(candidate, arc.end(), policy).value()? {
        RayParameter::End
    } else {
        return Some(usize::from(transverse));
    };
    let sign = if transverse {
        let tangent = if parameter == RayParameter::Start {
            arc.start_tangent()
        } else {
            arc.end_tangent()
        };
        compare_reals(&tangent.y, &Real::zero(), policy).value()?
    } else {
        compare_reals(&arc.center().y, &candidate.y, policy).value()?
    };
    (sign != Ordering::Equal).then(|| parameter.crossings(sign, transverse))
}

/// A horizontal edge on the ray contributes no crossings. Its incident
/// branches own the endpoint counts. Still check whether the query lies
/// on the edge, including any excursion beyond the endpoint interval.
fn horizontal_ray_result(misses: Option<bool>) -> RayCrossingResult {
    match misses {
        Some(true) => RayCrossingResult::Crossings(0),
        Some(false) => RayCrossingResult::Boundary,
        None => RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate),
    }
}

/// First require all three ordinate residuals to vanish. Test whether
/// the quadratic Bernstein polynomial X − xW misses zero. Its controls
/// already include the weights, so the scalar range test takes unit
/// weight even for a restricted conic. Admitted conics have W > 0.
fn horizontal_quadratic_ray(residuals: [Point2; 3], policy: PredicatePolicy) -> RayCrossingResult {
    let policy = policy.certified_only();
    if residuals
        .iter()
        .any(|p| compare_reals(&p.y, &Real::zero(), policy).value() != Some(Ordering::Equal))
    {
        return horizontal_ray_result(None);
    }
    let zero = Real::zero();
    horizontal_ray_result(conic_image_misses_segment(
        &residuals.map(|p| p.x),
        &Real::one(),
        &zero,
        &zero,
        policy,
    ))
}

/// Prove horizontal coincidence before testing the abscissa. Opposite
/// endpoint sides force a boundary hit. If both lie strictly on one
/// side, the control hull or all stationary values must prove the gap.
fn horizontal_cubic_misses_point(
    point: &Point2,
    curve: &crate::CubicBezier,
    policy: PredicatePolicy,
) -> Option<bool> {
    let policy = policy.certified_only();
    if !cubic_same_support(curve, Axis::X, &point.y, policy)? {
        return None;
    }
    let start = compare_reals(&curve.start().x, &point.x, policy).value()?;
    if start == Ordering::Equal || compare_reals(&curve.end().x, &point.x, policy).value()? != start
    {
        return Some(false);
    }
    if [curve.control0(), curve.control1()]
        .iter()
        .all(|p| compare_reals(&p.x, &point.x, policy).value() == Some(start))
    {
        return Some(true);
    }
    let controls = cubic_hodograph_controls(curve, Axis::X);
    cubic_turns_on_side(curve, Axis::X, &controls, &point.x, start, policy)
}

/// Solve the quadratic ordinate equation and replay each finite root against the
/// directed fragment. An identity has no finite root list.
fn quadratic_ray_crossing(
    point: &Point2,
    fragment: &QuadraticBezierRealFragment,
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let roots = match solve_quadratic_or_linear_real(
        fragment.curve.start().y.clone() - Real::from(2) * fragment.curve.control().y.clone()
            + fragment.curve.end().y.clone(),
        Real::from(2) * (fragment.curve.control().y.clone() - fragment.curve.start().y.clone()),
        fragment.curve.start().y.clone() - point.y.clone(),
        policy,
    ) {
        Some(roots) => roots,
        None => {
            let q = &fragment.curve;
            return horizontal_quadratic_ray(
                [q.start(), q.control(), q.end()]
                    .map(|p| Point2::new(&p.x - &point.x, &p.y - &point.y)),
                policy,
            );
        }
    };
    ray_crossings_from_roots(
        point,
        roots,
        |t| eval_quadratic_cell_fragment(fragment, t),
        |t| quadratic_y_derivative(fragment, t),
        |t| quadratic_y_second_derivative(fragment, t),
        policy,
    )
}

/// Classify horizontal-ray intersections using certified degree, root and multiplicity decisions.
fn cubic_ray_crossing(
    point: &Point2,
    fragment: &CubicBezierRealFragment,
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let policy = policy.certified_only();
    let p0 = fragment.curve.start().y.clone() - point.y.clone();
    let p1 = fragment.curve.control0().y.clone() - point.y.clone();
    let p2 = fragment.curve.control1().y.clone() - point.y.clone();
    let p3 = fragment.curve.end().y.clone() - point.y.clone();
    let cubic = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    if compare_reals(&cubic, &Real::zero(), policy).value() != Some(Ordering::Equal) {
        return algebraic_cubic_ray_crossing(
            point,
            fragment,
            (
                p0.clone(),
                Real::from(3) * p0.clone() - Real::from(6) * p1.clone()
                    + Real::from(3) * p2.clone(),
                Real::from(3) * (p1.clone() - p0.clone()),
                cubic,
            ),
            policy,
        );
    }
    let quadratic = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let linear = Real::from(3) * (p1 - p0);
    let roots = match solve_quadratic_or_linear_real(
        quadratic,
        linear,
        fragment.curve.start().y.clone() - point.y.clone(),
        policy,
    ) {
        Some(roots) => roots,
        None => {
            return horizontal_ray_result(horizontal_cubic_misses_point(
                point,
                &fragment.curve,
                policy,
            ));
        }
    };
    ray_crossings_from_roots(
        point,
        roots,
        |t| eval_cubic_cell_fragment(fragment, t),
        |t| cubic_y_derivative(fragment, t),
        |t| cubic_y_second_derivative(fragment, t),
        policy,
    )
}

/// Replay a genuinely cubic horizontal-ray equation with represented roots.
///
/// Degree-lowered cubics already return ordinary [`Real`] roots. This path is
/// the exact-algebraic fallback for the remaining cubic support equation
/// `Y(t)-y = 0`: it isolates represented roots with the Sturm theorem
/// (Sturm, 1835) in the Collins-Loos real-root model, builds polynomial
/// images for `X(t)` and `Y'(t)` using `hypersolve`'s resultant-backed image
/// construction, and checks the closed parameter domain and the abscissa.
/// The first nonzero derivative determines multiplicity and which side of
/// the ray the branch occupies at an endpoint. Overlapping isolators without
/// decisive evidence leave containment unresolved. A refused image stops
/// the count and preserves the storage or work blocker from the solver.
fn algebraic_cubic_ray_crossing(
    point: &Point2,
    fragment: &CubicBezierRealFragment,
    polynomial: (Real, Real, Real, Real),
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let triple_root = cubic_triple_root(&polynomial, policy);
    let roots = match isolate_cubic_ray_roots(polynomial, policy) {
        Ok(roots) => roots,
        Err(reason) => return RayCrossingResult::Unknown(reason),
    };
    let x_coefficients = cubic_coordinate_image_coefficients(
        fragment.curve.start().x.clone(),
        fragment.curve.control0().x.clone(),
        fragment.curve.control1().x.clone(),
        fragment.curve.end().x.clone(),
    );
    let dy_coefficients = cubic_y_derivative_image_coefficients(fragment);
    let ddy_coefficients = cubic_y_second_derivative_image_coefficients(fragment);
    let d3y = cubic_y_third_derivative(fragment);
    let mut crossings = 0usize;
    for root in roots {
        let parameter = match algebraic_ray_parameter(&root, policy) {
            Ok(parameter) => parameter,
            Err(reason) => return RayCrossingResult::Unknown(reason),
        };
        if parameter == RayParameter::Outside {
            continue;
        }

        match compare_algebraic_root_polynomial_to_real(&root, &x_coefficients, &point.x, policy) {
            Ok(Ordering::Less) => continue,
            Ok(Ordering::Equal) => return RayCrossingResult::Boundary,
            Ok(Ordering::Greater) => {}
            Err(reason) => return RayCrossingResult::Unknown(reason),
        }

        if let Some(triple_root) = &triple_root {
            match algebraic_root_interval_contains_real(&root, triple_root, policy) {
                Some(true) => match compare_reals(&d3y, &Real::zero(), policy).value() {
                    Some(sign @ (Ordering::Less | Ordering::Greater)) => {
                        crossings += parameter.crossings(sign, true);
                        continue;
                    }
                    Some(Ordering::Equal) => {
                        return RayCrossingResult::Unknown(
                            CurveArrangementLoopRoleBlocker::TangentContact,
                        );
                    }
                    None => {
                        return RayCrossingResult::Unknown(
                            CurveArrangementLoopRoleBlocker::UnsupportedCubicRay,
                        );
                    }
                },
                Some(false) => {}
                None => {
                    return RayCrossingResult::Unknown(
                        CurveArrangementLoopRoleBlocker::UnsupportedCubicRay,
                    );
                }
            }
        }

        match compare_algebraic_root_polynomial_to_real(
            &root,
            &dy_coefficients,
            &Real::zero(),
            policy,
        ) {
            Ok(Ordering::Equal) => {
                match compare_algebraic_root_polynomial_to_real(
                    &root,
                    &ddy_coefficients,
                    &Real::zero(),
                    policy,
                ) {
                    Ok(sign @ (Ordering::Less | Ordering::Greater)) => {
                        crossings += parameter.crossings(sign, false)
                    }
                    Ok(Ordering::Equal) => {
                        match compare_reals(&d3y, &Real::zero(), policy).value() {
                            Some(sign @ (Ordering::Less | Ordering::Greater)) => {
                                crossings += parameter.crossings(sign, true)
                            }
                            Some(Ordering::Equal) => {
                                return RayCrossingResult::Unknown(
                                    CurveArrangementLoopRoleBlocker::TangentContact,
                                );
                            }
                            None => {
                                return RayCrossingResult::Unknown(
                                    CurveArrangementLoopRoleBlocker::UnsupportedCubicRay,
                                );
                            }
                        }
                    }
                    Err(reason) => return RayCrossingResult::Unknown(reason),
                }
            }
            Ok(sign @ (Ordering::Less | Ordering::Greater)) => {
                crossings += parameter.crossings(sign, true)
            }
            Err(reason) => return RayCrossingResult::Unknown(reason),
        }
    }
    RayCrossingResult::Crossings(crossings)
}

/// Collect isolated parameters of the ray equation. Coincidence and unresolved isolation
/// cannot supply a finite crossing list. A nonzero constant supplies an empty
/// list. A solver denial can leave an incomplete isolation report.
/// A refused equation or analysis table blocks the optional ray proof.
/// Check the active work receipt before using any roots.
fn isolate_cubic_ray_roots(
    polynomial: (Real, Real, Real, Real),
    policy: PredicatePolicy,
) -> Result<Vec<AlgebraicRootRepresentation>, CurveArrangementLoopRoleBlocker> {
    use CurveArrangementLoopRoleBlocker::{StorageUnavailable, UnsupportedCubicRay};
    let (d, b, c, a) = polynomial;
    let mut problem =
        crate::bezier_arrangement::contact_problem().map_err(|_| StorageUnavailable)?;
    let parameter = problem.add_variable("cubic_ray_parameter", Real::zero());
    let t = Expr::symbol(parameter.into(), "cubic_ray_parameter");
    let residual = Expr::real(d)
        + Expr::real(c) * t.clone()
        + Expr::real(b) * t.clone().powi(2)
        + Expr::real(a) * t.powi(3);
    problem.add_constraint(Constraint::equality("cubic ray root", residual));
    let analysis = ProblemAnalysis::try_from(&problem).map_err(|_| StorageUnavailable)?;
    let reports = represent_univariate_algebraic_roots(
        &analysis,
        RootIsolationConfig {
            policy,
            max_interval_width: Some(
                (Real::one() / Real::from(4096)).map_err(|_| UnsupportedCubicRay)?,
            ),
            max_refinement_steps: 96,
        },
    );
    if hypersolve::work_budget::exhaustion().is_some() {
        return Err(CurveArrangementLoopRoleBlocker::BudgetExhausted);
    }
    // The problem above has exactly one active equality. Move its roots
    // directly so publication cannot require a second vector.
    let [report] = reports.try_into().map_err(|_| UnsupportedCubicRay)?;
    match report.status {
        AlgebraicRootRepresentationStatus::Represented
            if report.roots.iter().all(|root| root.is_valid()) =>
        {
            Ok(report.roots)
        }
        AlgebraicRootRepresentationStatus::NoRealRoots => Ok(Vec::new()),
        AlgebraicRootRepresentationStatus::BudgetExhausted => {
            Err(CurveArrangementLoopRoleBlocker::BudgetExhausted)
        }
        AlgebraicRootRepresentationStatus::StorageUnavailable => Err(StorageUnavailable),
        AlgebraicRootRepresentationStatus::Represented
        | AlgebraicRootRepresentationStatus::IdenticallyZero
        | AlgebraicRootRepresentationStatus::UnsupportedIsolationStatus
        | AlgebraicRootRepresentationStatus::MissingSymbol
        | AlgebraicRootRepresentationStatus::MissingPolynomial
        | AlgebraicRootRepresentationStatus::InvalidEvidence => Err(UnsupportedCubicRay),
    }
}

/// Certify that a cubic ray polynomial has exactly one root of multiplicity three.
///
/// For `P(t) = a t^3 + b t^2 + c t + d`, a triple root exists exactly when
/// `b^2 = 3ac` and `b^3 = 27a^2d`, with root `-b/(3a)`. This coefficient
/// certificate avoids asking an interval image of `P'` to be monotone at the
/// multiple root, where it cannot be. The retained cubic equation itself
/// certifies the crossing multiplicity, and undecidable evidence still remains
/// explicit uncertainty.
fn cubic_triple_root(
    polynomial: &(Real, Real, Real, Real),
    policy: PredicatePolicy,
) -> Option<Real> {
    let policy = policy.certified_only();
    let (d, b, c, a) = polynomial;
    if compare_reals(a, &Real::zero(), policy).value()? == Ordering::Equal {
        return None;
    }
    let first_identity = b.clone() * b.clone() - Real::from(3) * a.clone() * c.clone();
    if compare_reals(&first_identity, &Real::zero(), policy).value()? != Ordering::Equal {
        return None;
    }
    let second_identity =
        b.clone() * b.clone() * b.clone() - Real::from(27) * a.clone() * a.clone() * d.clone();
    if compare_reals(&second_identity, &Real::zero(), policy).value()? != Ordering::Equal {
        return None;
    }
    (-b.clone() / (Real::from(3) * a.clone())).ok()
}

/// Match a proved triple root by its exact witness or inclusion in the closed isolating
/// interval.
fn algebraic_root_interval_contains_real(
    root: &AlgebraicRootRepresentation,
    value: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    if let Some(witness) = root.exact_point_witness() {
        return Some(compare_reals(witness, value, policy).value()? == Ordering::Equal);
    }
    let lower = compare_reals(&root.interval.lower, value, policy).value()?;
    let upper = compare_reals(&root.interval.upper, value, policy).value()?;
    Some(lower != Ordering::Greater && upper != Ordering::Less)
}

/// Compare a selected parameter or image with an exact scalar when
/// the enclosure alone cannot decide order or equality. Preserve a
/// refused proof separately from an unsupported comparison.
fn compare_ray_root_to_real(
    root: &AlgebraicRootRepresentation,
    value: &Real,
    policy: PredicatePolicy,
) -> Result<Ordering, CurveArrangementLoopRoleBlocker> {
    use crate::bezier_arrangement::{BezierContactFailure, compare_contact_roots};
    use CurveArrangementLoopRoleBlocker::{
        BudgetExhausted, StorageUnavailable, UnsupportedCubicRay,
    };
    match compare_contact_roots(
        root,
        &AlgebraicRootRepresentation::from_exact_value(value).map_err(|_| StorageUnavailable)?,
        policy,
    ) {
        Ok(order) => order.ok_or(UnsupportedCubicRay),
        Err(BezierContactFailure::StorageUnavailable) => Err(StorageUnavailable),
        Err(BezierContactFailure::WorkDenied) => Err(BudgetExhausted),
    }
}

/// Clip a selected parameter to the closed unit domain. A root at
/// either endpoint needs a one-sided crossing test. Compare the
/// selected root itself at any bound its isolator touches or straddles.
fn algebraic_ray_parameter(
    root: &AlgebraicRootRepresentation,
    policy: PredicatePolicy,
) -> Result<RayParameter, CurveArrangementLoopRoleBlocker> {
    if let Some(witness) = root.exact_point_witness() {
        return ray_parameter(witness, policy)
            .ok_or(CurveArrangementLoopRoleBlocker::UnsupportedCubicRay);
    }
    let lower_zero = compare_reals(&root.interval.lower, &Real::zero(), policy).value();
    let upper_one = compare_reals(&root.interval.upper, &Real::one(), policy).value();
    if lower_zero == Some(Ordering::Greater) && upper_one == Some(Ordering::Less) {
        return Ok(RayParameter::Interior);
    }
    let upper_zero = compare_reals(&root.interval.upper, &Real::zero(), policy).value();
    let lower_one = compare_reals(&root.interval.lower, &Real::one(), policy).value();
    if upper_zero == Some(Ordering::Less) || lower_one == Some(Ordering::Greater) {
        return Ok(RayParameter::Outside);
    }
    if lower_zero != Some(Ordering::Greater) {
        match compare_ray_root_to_real(root, &Real::zero(), policy)? {
            Ordering::Less => return Ok(RayParameter::Outside),
            Ordering::Equal => return Ok(RayParameter::Start),
            Ordering::Greater => {}
        }
    }
    if upper_one == Some(Ordering::Less) {
        return Ok(RayParameter::Interior);
    }
    let upper = compare_ray_root_to_real(root, &Real::one(), policy)?;
    Ok(match upper {
        Ordering::Less => RayParameter::Interior,
        Ordering::Equal => RayParameter::End,
        Ordering::Greater => RayParameter::Outside,
    })
}

/// Prefer an exact transformed witness or strict interval separation.
/// Resolve overlap by selected-root comparison. Equality can certify
/// a boundary hit or require a higher derivative for multiplicity.
fn compare_algebraic_image_to_real(
    image: &AlgebraicRootPolynomialImageReport,
    value: &Real,
    policy: PredicatePolicy,
) -> Result<Ordering, CurveArrangementLoopRoleBlocker> {
    use CurveArrangementLoopRoleBlocker::{
        BudgetExhausted, StorageUnavailable, UnsupportedCubicRay,
    };
    match image.status {
        AlgebraicRootPolynomialImageStatus::Transformed => {}
        AlgebraicRootPolynomialImageStatus::StorageUnavailable => return Err(StorageUnavailable),
        AlgebraicRootPolynomialImageStatus::BudgetExhausted => return Err(BudgetExhausted),
        _ => return Err(UnsupportedCubicRay),
    }
    let representation = image.representation.as_ref().ok_or(UnsupportedCubicRay)?;
    if let Some(exact) = representation.exact_point_witness() {
        return compare_reals(exact, value, policy)
            .value()
            .ok_or(UnsupportedCubicRay);
    }
    if compare_reals(&representation.interval.upper, value, policy).value() == Some(Ordering::Less)
    {
        return Ok(Ordering::Less);
    }
    if compare_reals(&representation.interval.lower, value, policy).value()
        == Some(Ordering::Greater)
    {
        return Ok(Ordering::Greater);
    }
    compare_ray_root_to_real(representation, value, policy)
}

/// Compare a polynomial image at a represented algebraic root with a real value.
///
/// Multiple roots are exactly where interval images are least useful: the image
/// of `Y'` or `Y''` can straddle zero at every practical refinement even though
/// the represented root carries an exact scalar witness. Yap's EGC model permits using
/// the exact constructed witness directly when available; otherwise this falls
/// back to `hypersolve`'s algebraic-root polynomial image transform, matching
/// the Collins-Loos represented-root discipline used for the root itself.
/// Forward image resource failures even when the ray has earlier crossings.
fn compare_algebraic_root_polynomial_to_real(
    root: &AlgebraicRootRepresentation,
    coefficients: &[Real],
    value: &Real,
    policy: PredicatePolicy,
) -> Result<Ordering, CurveArrangementLoopRoleBlocker> {
    if let Some(witness) = root.exact_point_witness() {
        let image = eval_power_polynomial(coefficients, witness);
        return compare_reals(&image, value, policy)
            .value()
            .ok_or(CurveArrangementLoopRoleBlocker::UnsupportedCubicRay);
    }
    let image = transform_algebraic_root_polynomial_image(root, coefficients, policy);
    compare_algebraic_image_to_real(&image, value, policy)
}

/// Apply Horner evaluation to coefficients stored in ascending degree.
fn eval_power_polynomial(coefficients: &[Real], parameter: &Real) -> Real {
    let mut image = Real::zero();
    for coefficient in coefficients.iter().rev() {
        image = image * parameter.clone() + coefficient.clone();
    }
    image
}

/// Convert one cubic Bernstein coordinate to ascending powers for the root-image
/// solver.
fn cubic_coordinate_image_coefficients(p0: Real, p1: Real, p2: Real, p3: Real) -> Vec<Real> {
    let a = -p0.clone() + Real::from(3) * p1.clone() - Real::from(3) * p2.clone() + p3;
    let b = Real::from(3) * p0.clone() - Real::from(6) * p1.clone() + Real::from(3) * p2;
    let c = Real::from(3) * (p1 - p0.clone());
    vec![p0, c, b, a]
}

/// Differentiate the power-basis ordinate for simple-root detection at a represented
/// parameter.
fn cubic_y_derivative_image_coefficients(fragment: &CubicBezierRealFragment) -> Vec<Real> {
    let coefficients = cubic_coordinate_image_coefficients(
        fragment.curve.start().y.clone(),
        fragment.curve.control0().y.clone(),
        fragment.curve.control1().y.clone(),
        fragment.curve.end().y.clone(),
    );
    vec![
        coefficients[1].clone(),
        Real::from(2) * coefficients[2].clone(),
        Real::from(3) * coefficients[3].clone(),
    ]
}

/// Form the linear second derivative used to distinguish a double root from a triple
/// root.
fn cubic_y_second_derivative_image_coefficients(fragment: &CubicBezierRealFragment) -> Vec<Real> {
    let coefficients = cubic_coordinate_image_coefficients(
        fragment.curve.start().y.clone(),
        fragment.curve.control0().y.clone(),
        fragment.curve.control1().y.clone(),
        fragment.curve.end().y.clone(),
    );
    vec![
        Real::from(2) * coefficients[2].clone(),
        Real::from(6) * coefficients[3].clone(),
    ]
}

/// Multiply the leading ordinate coefficient by six to certify a triple crossing.
fn cubic_y_third_derivative(fragment: &CubicBezierRealFragment) -> Real {
    let coefficients = cubic_coordinate_image_coefficients(
        fragment.curve.start().y.clone(),
        fragment.curve.control0().y.clone(),
        fragment.curve.control1().y.clone(),
        fragment.curve.end().y.clone(),
    );
    Real::from(6) * coefficients[3].clone()
}

/// Solve Y − yW in homogeneous coordinates. Project each admitted root and use
/// numerator derivatives for multiplicity.
fn conic_ray_crossing(
    point: &Point2,
    fragment: &RationalQuadraticCellFragment,
    policy: PredicatePolicy,
) -> RayCrossingResult {
    let y0 = fragment.start_control.y.clone() - point.y.clone() * fragment.start_control.w.clone();
    let y1 = fragment.control.y.clone() - point.y.clone() * fragment.control.w.clone();
    let y2 = fragment.end_control.y.clone() - point.y.clone() * fragment.end_control.w.clone();
    let roots = match solve_quadratic_or_linear_real(
        y0.clone() - Real::from(2) * y1.clone() + y2,
        Real::from(2) * (y1 - y0.clone()),
        y0,
        policy,
    ) {
        Some(roots) => roots,
        None => {
            return horizontal_quadratic_ray(
                [
                    &fragment.start_control,
                    &fragment.control,
                    &fragment.end_control,
                ]
                .map(|h| Point2::new(&h.x - &point.x * &h.w, &h.y - &point.y * &h.w)),
                policy,
            );
        }
    };
    ray_crossings_from_roots(
        point,
        roots,
        |t| eval_conic_cell_fragment(fragment, t, policy),
        |t| conic_y_derivative_numerator(fragment, t, point),
        |t| conic_y_second_derivative_numerator(fragment, t, point),
        policy,
    )
}

/// Replay finite roots of a degree-at-most-two ordinate equation. Check
/// boundary incidence even at an endpoint whose branch lies above the ray.
/// Unresolved multiplicity or derivative sign leaves the role undecided.
fn ray_crossings_from_roots<E, D, D2>(
    point: &Point2,
    roots: Vec<Real>,
    mut eval: E,
    mut y_derivative: D,
    mut y_second_derivative: D2,
    policy: PredicatePolicy,
) -> RayCrossingResult
where
    E: FnMut(&Real) -> Option<Point2>,
    D: FnMut(&Real) -> Option<Real>,
    D2: FnMut(&Real) -> Option<Real>,
{
    let mut crossings = 0usize;
    for root in roots {
        let unknown =
            RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate);
        let Some(parameter) = ray_parameter(&root, policy) else {
            return unknown;
        };
        if parameter == RayParameter::Outside {
            continue;
        }
        let Some(curve_point) = eval(&root) else {
            return unknown;
        };
        match ray_x_crossing(point, &curve_point.x, policy) {
            RayCrossingResult::Crossings(0) => continue,
            RayCrossingResult::Crossings(_) => {}
            other => return other,
        }
        let sign = |d: Real| compare_reals(&d, &Real::zero(), policy).value();
        match y_derivative(&root).and_then(sign) {
            Some(Ordering::Equal) => match y_second_derivative(&root).and_then(sign) {
                Some(Ordering::Equal) => {
                    return RayCrossingResult::Unknown(
                        CurveArrangementLoopRoleBlocker::TangentContact,
                    );
                }
                Some(second) => crossings += parameter.crossings(second, false),
                None => return unknown,
            },
            Some(first) => crossings += parameter.crossings(first, true),
            None => return unknown,
        }
    }
    RayCrossingResult::Crossings(crossings)
}

/// Count an intersection strictly right of the query. Equal x at the given ordinate
/// establishes boundary incidence.
fn ray_x_crossing(point: &Point2, x: &Real, policy: PredicatePolicy) -> RayCrossingResult {
    match compare_reals(x, &point.x, policy).value() {
        Some(Ordering::Greater) => RayCrossingResult::Crossings(1),
        Some(Ordering::Less) => RayCrossingResult::Crossings(0),
        Some(Ordering::Equal) => RayCrossingResult::Boundary,
        None => RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate),
    }
}

/// Location of a horizontal-ray root in the source fragment's parameter domain.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RayParameter {
    /// Beyond either end of the retained fragment.
    Outside,
    /// Only increasing parameters approach the adjacent branch.
    Start,
    /// Both sides are retained.
    Interior,
    /// Only decreasing parameters approach the adjacent branch.
    End,
}

impl RayParameter {
    /// Use the same upper-inclusive rule as a line segment. At a shared
    /// vertex count each incident branch lying below the ray. A crossing
    /// contributes once and an extremum contributes zero or twice. At the
    /// end, the sign of the first nonzero derivative reverses for odd orders.
    fn crossings(self, sign: Ordering, odd: bool) -> usize {
        debug_assert_ne!(sign, Ordering::Equal);
        usize::from(match self {
            Self::Outside => false,
            Self::Interior => odd,
            Self::Start => sign == Ordering::Less,
            Self::End => (sign == Ordering::Less) != odd,
        })
    }
}

/// Classify a real root on the closed unit interval before testing its abscissa.
fn ray_parameter(value: &Real, policy: PredicatePolicy) -> Option<RayParameter> {
    let lower = compare_reals(value, &Real::zero(), policy).value()?;
    let upper = compare_reals(value, &Real::one(), policy).value()?;
    Some(match (lower, upper) {
        (Ordering::Less, _) | (_, Ordering::Greater) => RayParameter::Outside,
        (Ordering::Equal, _) => RayParameter::Start,
        (_, Ordering::Equal) => RayParameter::End,
        _ => RayParameter::Interior,
    })
}

/// Integrate the first retained fragment in the traversed direction. Twin indices
/// determine orientation even for a single-vertex loop.
#[allow(clippy::too_many_arguments)]
fn signed_curve_half_edge_area_twice(
    half_edge: usize,
    vertices: &[CurveArrangementCellVertex],
    edges: &[CurveArrangementCellEdge],
    half_edges: &[CurveArrangementHalfEdge],
    _line_fragments: &[LineArrangementFragment],
    arc_fragments: &[ExplicitArcArrangementFragment],
    bezier_fragments: &[QuadraticBezierRealFragment],
    cubic_fragments: &[CubicBezierRealFragment],
    conic_fragments: &[RationalQuadraticCellFragment],
    policy: PredicatePolicy,
) -> Option<Real> {
    let half = &half_edges[half_edge];
    let edge = &edges[half.edge];
    match edge.kind {
        CurveArrangementCellEdgeKind::Line => {
            let from = &vertices[half.from].point;
            let to = &vertices[half.to].point;
            Some(from.x.clone() * to.y.clone() - from.y.clone() * to.x.clone())
        }
        CurveArrangementCellEdgeKind::ExplicitArc => {
            let fragment = &arc_fragments[edge.fragments[0]];
            let forward = half_edge < half.twin;
            let contribution = explicit_arc_area_twice(fragment, forward)?;
            Some(contribution)
        }
        CurveArrangementCellEdgeKind::QuadraticBezier => {
            let fragment = &bezier_fragments[edge.fragments[0]];
            let contribution = quadratic_bezier_area_twice(fragment);
            if half_edge < half.twin {
                Some(contribution)
            } else {
                Some(-contribution)
            }
        }
        CurveArrangementCellEdgeKind::CubicBezier => {
            let fragment = &cubic_fragments[edge.fragments[0]];
            let contribution = cubic_bezier_area_twice(fragment);
            if half_edge < half.twin {
                Some(contribution)
            } else {
                Some(-contribution)
            }
        }
        CurveArrangementCellEdgeKind::RationalQuadraticBezier => {
            let fragment = &conic_fragments[edge.fragments[0]];
            let contribution = rational_quadratic_bezier_area_twice(fragment, policy)?;
            if half_edge < half.twin {
                Some(contribution)
            } else {
                Some(-contribution)
            }
        }
    }
}

/// Add the center translation to the signed radius times certified sweep length. A
/// missing sweep length blocks integration.
fn explicit_arc_area_twice(
    fragment: &ExplicitArcArrangementFragment,
    forward: bool,
) -> Option<Real> {
    let arc = &fragment.arc;
    let start = if forward { arc.start() } else { arc.end() };
    let end = if forward { arc.end() } else { arc.start() };
    let center_term = arc.center().x.clone() * (end.y.clone() - start.y.clone())
        - arc.center().y.clone() * (end.x.clone() - start.x.clone());
    let sweep = arc.radius().clone() * arc.certified_sweep_length()?;
    let signed_sweep = match (arc.direction(), forward) {
        (ArcDirection::Ccw, true) | (ArcDirection::Cw, false) => sweep,
        (ArcDirection::Cw, true) | (ArcDirection::Ccw, false) => -sweep,
    };
    Some(center_term + signed_sweep)
}

/// Recover affine endpoints for a rational split while retaining all three original
/// homogeneous controls.
fn rational_quadratic_cell_fragment_from_arrangement(
    fragment: &RationalQuadraticBezierArrangementFragment,
    policy: PredicatePolicy,
) -> Result<RationalQuadraticCellFragment, CurveArrangementCellError> {
    Ok(RationalQuadraticCellFragment {
        source_curve: fragment.source,
        start_point: affine_point_from_homogeneous(&fragment.start_control, policy)?,
        end_point: affine_point_from_homogeneous(&fragment.end_control, policy)?,
        start_control: fragment.start_control.clone(),
        control: fragment.control.clone(),
        end_control: fragment.end_control.clone(),
    })
}

/// Divide both weighted coordinates by a certified nonzero weight. A failed decision or
/// division blocks vertex matching.
fn affine_point_from_homogeneous(
    point: &HomogeneousPoint2,
    policy: PredicatePolicy,
) -> Result<Point2, CurveArrangementCellError> {
    match compare_reals(&point.w, &Real::zero(), policy).value() {
        Some(Ordering::Equal) | None => Err(CurveArrangementCellError::UndecidablePointEquality),
        Some(Ordering::Less | Ordering::Greater) => Ok(Point2::new(
            (point.x.clone() / point.w.clone())
                .map_err(|_| CurveArrangementCellError::UndecidablePointEquality)?,
            (point.y.clone() / point.w.clone())
                .map_err(|_| CurveArrangementCellError::UndecidablePointEquality)?,
        )),
    }
}

/// Double the first control difference for the forward departure.
fn quadratic_start_tangent(fragment: &QuadraticBezierRealFragment) -> Point2 {
    Point2::new(
        Real::from(2) * (fragment.curve.control().x.clone() - fragment.curve.start().x.clone()),
        Real::from(2) * (fragment.curve.control().y.clone() - fragment.curve.start().y.clone()),
    )
}

/// Double the last control difference before reversing it for the twin.
fn quadratic_end_tangent(fragment: &QuadraticBezierRealFragment) -> Point2 {
    Point2::new(
        Real::from(2) * (fragment.curve.end().x.clone() - fragment.curve.control().x.clone()),
        Real::from(2) * (fragment.curve.end().y.clone() - fragment.curve.control().y.clone()),
    )
}

/// Integrate cross(B,B') from zero to one. The Bernstein pairs
/// (0,1), (0,2) and (1,2) have coefficients 2/3, 1/3 and 2/3.
/// Keeping the chord term gives the correct translation of an open edge.
fn quadratic_bezier_area_twice(fragment: &QuadraticBezierRealFragment) -> Real {
    let p0 = fragment.curve.start();
    let p1 = fragment.curve.control();
    let p2 = fragment.curve.end();
    ((Real::from(2) * (cross(p0, p1) + cross(p1, p2)) + cross(p0, p2)) / Real::from(3))
        .expect("nonzero Green-integral denominator")
}

/// Evaluate at local parameter one half to propose a face witness.
fn eval_quadratic_fragment_half(fragment: &QuadraticBezierRealFragment) -> Point2 {
    eval_quadratic_cell_fragment(fragment, &div_real(Real::one(), Real::from(2)).unwrap()).unwrap()
}

/// Adapt polynomial evaluation to the optional point interface used by all ray
/// families. The caller clips the parameter.
fn eval_quadratic_cell_fragment(
    fragment: &QuadraticBezierRealFragment,
    parameter: &Real,
) -> Option<Point2> {
    Some(eval_quadratic_at_real(&fragment.curve, parameter))
}

/// Interpolate the doubled vertical control differences for the ray crossing test.
fn quadratic_y_derivative(
    fragment: &QuadraticBezierRealFragment,
    parameter: &Real,
) -> Option<Real> {
    Some(
        Real::from(2)
            * ((Real::one() - parameter.clone())
                * (fragment.curve.control().y.clone() - fragment.curve.start().y.clone())
                + parameter.clone()
                    * (fragment.curve.end().y.clone() - fragment.curve.control().y.clone())),
    )
}

/// The constant second derivative distinguishes an even tangency from a coincident
/// ordinate.
fn quadratic_y_second_derivative(
    fragment: &QuadraticBezierRealFragment,
    _parameter: &Real,
) -> Option<Real> {
    Some(
        Real::from(2)
            * (fragment.curve.start().y.clone()
                - Real::from(2) * fragment.curve.control().y.clone()
                + fragment.curve.end().y.clone()),
    )
}

/// Triple the first control difference. A zero departure requires higher differences.
fn cubic_start_tangent(fragment: &CubicBezierRealFragment) -> Point2 {
    Point2::new(
        Real::from(3) * (fragment.curve.control0().x.clone() - fragment.curve.start().x.clone()),
        Real::from(3) * (fragment.curve.control0().y.clone() - fragment.curve.start().y.clone()),
    )
}

/// Triple the terminal control difference in increasing parameter order.
fn cubic_end_tangent(fragment: &CubicBezierRealFragment) -> Point2 {
    Point2::new(
        Real::from(3) * (fragment.curve.end().x.clone() - fragment.curve.control1().x.clone()),
        Real::from(3) * (fragment.curve.end().y.clone() - fragment.curve.control1().y.clone()),
    )
}

/// Construct a representative candidate on a cubic using its local midpoint parameter.
fn eval_cubic_fragment_half(fragment: &CubicBezierRealFragment) -> Point2 {
    eval_cubic_cell_fragment(fragment, &div_real(Real::one(), Real::from(2)).unwrap()).unwrap()
}

/// Evaluate both Bernstein cubics at a parameter already checked by the ray or midpoint
/// caller.
fn eval_cubic_cell_fragment(
    fragment: &CubicBezierRealFragment,
    parameter: &Real,
) -> Option<Point2> {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = one_minus_t.clone() * one_minus_t.clone() * one_minus_t.clone();
    let control0_weight =
        Real::from(3) * one_minus_t.clone() * one_minus_t.clone() * parameter.clone();
    let control1_weight = Real::from(3) * one_minus_t * parameter.clone() * parameter.clone();
    let end_weight = parameter.clone() * parameter.clone() * parameter.clone();
    Some(Point2::new(
        fragment.curve.start().x.clone() * start_weight.clone()
            + fragment.curve.control0().x.clone() * control0_weight.clone()
            + fragment.curve.control1().x.clone() * control1_weight.clone()
            + fragment.curve.end().x.clone() * end_weight.clone(),
        fragment.curve.start().y.clone() * start_weight
            + fragment.curve.control0().y.clone() * control0_weight
            + fragment.curve.control1().y.clone() * control1_weight
            + fragment.curve.end().y.clone() * end_weight,
    ))
}

/// Evaluate the quadratic vertical hodograph to test whether a root is simple.
fn cubic_y_derivative(fragment: &CubicBezierRealFragment, parameter: &Real) -> Option<Real> {
    let one_minus_t = Real::one() - parameter.clone();
    Some(
        Real::from(3)
            * (one_minus_t.clone()
                * one_minus_t
                * (fragment.curve.control0().y.clone() - fragment.curve.start().y.clone())
                + Real::from(2)
                    * (Real::one() - parameter.clone())
                    * parameter.clone()
                    * (fragment.curve.control1().y.clone() - fragment.curve.control0().y.clone())
                + parameter.clone()
                    * parameter.clone()
                    * (fragment.curve.end().y.clone() - fragment.curve.control1().y.clone())),
    )
}

/// Interpolate the two scaled second differences to test a stationary ray contact.
fn cubic_y_second_derivative(fragment: &CubicBezierRealFragment, parameter: &Real) -> Option<Real> {
    Some(
        Real::from(6)
            * ((Real::one() - parameter.clone())
                * (fragment.curve.start().y.clone()
                    - Real::from(2) * fragment.curve.control0().y.clone()
                    + fragment.curve.control1().y.clone())
                + parameter.clone()
                    * (fragment.curve.control0().y.clone()
                        - Real::from(2) * fragment.curve.control1().y.clone()
                        + fragment.curve.end().y.clone())),
    )
}

/// Use the initial homogeneous control pair to recover the forward tangent direction.
fn rational_quadratic_start_tangent(fragment: &RationalQuadraticCellFragment) -> Point2 {
    homogeneous_endpoint_tangent(&fragment.start_control, &fragment.control)
}

/// Use the final homogeneous control pair before reversing direction for the twin.
fn rational_quadratic_end_tangent(fragment: &RationalQuadraticCellFragment) -> Point2 {
    homogeneous_endpoint_tangent(&fragment.control, &fragment.end_control)
}

/// Compute the quotient derivative direction up to positive scale. A vanishing
/// numerator requires another control difference.
fn homogeneous_endpoint_tangent(from: &HomogeneousPoint2, to: &HomogeneousPoint2) -> Point2 {
    Point2::new(
        from.w.clone() * to.x.clone() - to.w.clone() * from.x.clone(),
        from.w.clone() * to.y.clone() - to.w.clone() * from.y.clone(),
    )
}

/// Project the homogeneous midpoint for an interior probe, declining an unavailable
/// denominator.
fn eval_conic_fragment_half(
    fragment: &RationalQuadraticCellFragment,
    policy: PredicatePolicy,
) -> Option<Point2> {
    eval_conic_cell_fragment(fragment, &div_real(Real::one(), Real::from(2))?, policy)
}

/// Evaluate the restricted homogeneous quadratic and divide by a certified nonzero
/// weight.
fn eval_conic_cell_fragment(
    fragment: &RationalQuadraticCellFragment,
    parameter: &Real,
    policy: PredicatePolicy,
) -> Option<Point2> {
    let one_minus_t = Real::one() - parameter.clone();
    let start_weight = one_minus_t.clone() * one_minus_t.clone();
    let control_weight = Real::from(2) * one_minus_t * parameter.clone();
    let end_weight = parameter.clone() * parameter.clone();
    let x = fragment.start_control.x.clone() * start_weight.clone()
        + fragment.control.x.clone() * control_weight.clone()
        + fragment.end_control.x.clone() * end_weight.clone();
    let y = fragment.start_control.y.clone() * start_weight.clone()
        + fragment.control.y.clone() * control_weight.clone()
        + fragment.end_control.y.clone() * end_weight.clone();
    let w = fragment.start_control.w.clone() * start_weight
        + fragment.control.w.clone() * control_weight
        + fragment.end_control.w.clone() * end_weight;
    if compare_reals(&w, &Real::zero(), policy).value()? == Ordering::Equal {
        return None;
    }
    Some(Point2::new(div_real(x, w.clone())?, div_real(y, w)?))
}

/// Differentiate the ordinate equation Y − yW at a candidate ray hit.
fn conic_y_derivative_numerator(
    fragment: &RationalQuadraticCellFragment,
    parameter: &Real,
    point: &Point2,
) -> Option<Real> {
    let y = [
        fragment.start_control.y.clone() - point.y.clone() * fragment.start_control.w.clone(),
        fragment.control.y.clone() - point.y.clone() * fragment.control.w.clone(),
        fragment.end_control.y.clone() - point.y.clone() * fragment.end_control.w.clone(),
    ];
    quadratic_y_derivative_from_controls(&y, parameter)
}

/// Test whether a stationary root of Y − yW has multiplicity two.
fn conic_y_second_derivative_numerator(
    fragment: &RationalQuadraticCellFragment,
    _parameter: &Real,
    point: &Point2,
) -> Option<Real> {
    let y = [
        fragment.start_control.y.clone() - point.y.clone() * fragment.start_control.w.clone(),
        fragment.control.y.clone() - point.y.clone() * fragment.control.w.clone(),
        fragment.end_control.y.clone() - point.y.clone() * fragment.end_control.w.clone(),
    ];
    quadratic_y_second_derivative_from_controls(&y)
}

/// Interpolate the doubled differences of three scalar Bernstein controls.
fn quadratic_y_derivative_from_controls(controls: &[Real; 3], parameter: &Real) -> Option<Real> {
    Some(
        Real::from(2)
            * ((Real::one() - parameter.clone()) * (controls[1].clone() - controls[0].clone())
                + parameter.clone() * (controls[2].clone() - controls[1].clone())),
    )
}

/// Return twice the scalar second difference, independent of the parameter.
fn quadratic_y_second_derivative_from_controls(controls: &[Real; 3]) -> Option<Real> {
    Some(
        Real::from(2)
            * (controls[0].clone() - Real::from(2) * controls[1].clone() + controls[2].clone()),
    )
}

/// Integrate the homogeneous determinant over the squared weight.
/// This already gives doubled signed area. Decline when the denominator
/// or the required antiderivative branch cannot be certified.
fn rational_quadratic_bezier_area_twice(
    fragment: &RationalQuadraticCellFragment,
    policy: PredicatePolicy,
) -> Option<Real> {
    let x = homogeneous_quadratic_power_coefficients(
        &fragment.start_control.x,
        &fragment.control.x,
        &fragment.end_control.x,
    );
    let y = homogeneous_quadratic_power_coefficients(
        &fragment.start_control.y,
        &fragment.control.y,
        &fragment.end_control.y,
    );
    let w = homogeneous_quadratic_power_coefficients(
        &fragment.start_control.w,
        &fragment.control.w,
        &fragment.end_control.w,
    );
    certify_quadratic_weight_nonzero_sign(&w, policy)?;

    // Farouki's homogeneous rational-curve model writes affine coordinates as
    // `(X/W, Y/W)`. Green replay therefore reduces to
    // `(X Y' - Y X') / W^2`; Yap (1997) requires us to keep this exact
    // quotient evidence or report unsupported, never to replace it with a
    // sampled polygonal area.
    let numerator = [
        x[0].clone() * y[1].clone() - y[0].clone() * x[1].clone(),
        Real::from(2) * (x[0].clone() * y[2].clone() - y[0].clone() * x[2].clone()),
        x[1].clone() * y[2].clone() - y[1].clone() * x[2].clone(),
    ];
    if quadratic_coefficients_are_zero(&numerator, policy)? {
        return Some(Real::zero());
    }

    integrate_quadratic_over_weight_square(&numerator, &w, policy)
}

/// Convert a weighted coordinate or denominator to constant, linear and quadratic
/// coefficients.
fn homogeneous_quadratic_power_coefficients(p0: &Real, p1: &Real, p2: &Real) -> [Real; 3] {
    [
        p0.clone(),
        Real::from(2) * (p1.clone() - p0.clone()),
        p0.clone() - Real::from(2) * p1.clone() + p2.clone(),
    ]
}

/// Require all three coefficients to be decided before using the zero-integrand
/// shortcut.
fn quadratic_coefficients_are_zero(
    coefficients: &[Real; 3],
    policy: PredicatePolicy,
) -> Option<bool> {
    Some(
        coefficients
            .iter()
            .map(|coefficient| compare_reals(coefficient, &Real::zero(), policy).value())
            .collect::<Option<Vec<_>>>()?
            .into_iter()
            .all(|order| order == Ordering::Equal),
    )
}

/// Compare the denominator at both endpoints and any interior extremum. Decline zero,
/// differing signs or undecided order.
fn certify_quadratic_weight_nonzero_sign(
    weight_power: &[Real; 3],
    policy: PredicatePolicy,
) -> Option<Ordering> {
    let mut values = vec![
        weight_power[0].clone(),
        weight_power[0].clone() + weight_power[1].clone() + weight_power[2].clone(),
    ];
    if compare_reals(&weight_power[2], &Real::zero(), policy).value()? != Ordering::Equal {
        let vertex = div_real(
            -weight_power[1].clone(),
            Real::from(2) * weight_power[2].clone(),
        )?;
        let vertex_after_start = compare_reals(&vertex, &Real::zero(), policy).value()?;
        let vertex_before_end = compare_reals(&vertex, &Real::one(), policy).value()?;
        if vertex_after_start == Ordering::Greater && vertex_before_end == Ordering::Less {
            values.push(
                weight_power[0].clone()
                    + weight_power[1].clone() * vertex.clone()
                    + weight_power[2].clone() * vertex.clone() * vertex,
            );
        }
    }
    let signs = values
        .iter()
        .map(|value| compare_reals(value, &Real::zero(), policy).value())
        .collect::<Option<Vec<_>>>()?;
    if signs.contains(&Ordering::Equal) {
        return None;
    }
    if signs.iter().all(|sign| *sign == Ordering::Greater) {
        return Some(Ordering::Greater);
    }
    if signs.iter().all(|sign| *sign == Ordering::Less) {
        return Some(Ordering::Less);
    }
    None
}

/// Reduce the integrand to a rational derivative and a multiple of 1/W. A repeated
/// quadratic weight root is unsupported here even outside the interval.
fn integrate_quadratic_over_weight_square(
    numerator: &[Real; 3],
    weight: &[Real; 3],
    policy: PredicatePolicy,
) -> Option<Real> {
    let c0 = &weight[0];
    let c1 = &weight[1];
    let c2 = &weight[2];
    let c2_order = compare_reals(c2, &Real::zero(), policy).value()?;
    if c2_order == Ordering::Equal {
        return integrate_quadratic_over_linear_weight_square(numerator, c0, c1, policy);
    }

    let discriminant = c1.clone() * c1.clone() - Real::from(4) * c2.clone() * c0.clone();
    if compare_reals(&discriminant, &Real::zero(), policy).value()? == Ordering::Equal {
        return None;
    }

    let n0 = &numerator[0];
    let n1 = &numerator[1];
    let n2 = &numerator[2];
    let lambda = div_real(
        c1.clone() * n1.clone()
            - Real::from(2) * c2.clone() * n0.clone()
            - Real::from(2) * c0.clone() * n2.clone(),
        discriminant.clone(),
    )?;
    let alpha = -div_real(n2.clone() - lambda.clone() * c2.clone(), c2.clone())?;
    let beta = -div_real(
        n1.clone() - lambda.clone() * c1.clone(),
        Real::from(2) * c2.clone(),
    )?;

    let rational_delta = rational_over_quadratic_at_one(&alpha, &beta, c0, c1, c2)?
        - rational_over_quadratic_at_zero(&beta, c0)?;
    let reciprocal_delta = integrate_reciprocal_quadratic_0_1(c1, c2, &discriminant, policy)?;
    Some(rational_delta + lambda * reciprocal_delta)
}

/// Integrate a polynomial directly for constant weight. Otherwise substitute the linear
/// weight as the integration variable.
fn integrate_quadratic_over_linear_weight_square(
    numerator: &[Real; 3],
    c0: &Real,
    c1: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    if compare_reals(c1, &Real::zero(), policy).value()? == Ordering::Equal {
        let denominator = c0.clone() * c0.clone();
        return Some(
            div_real(numerator[0].clone(), denominator.clone())?
                + div_real(numerator[1].clone(), Real::from(2) * denominator.clone())?
                + div_real(numerator[2].clone(), Real::from(3) * denominator)?,
        );
    }

    let c1_squared = c1.clone() * c1.clone();
    let transformed_c = div_real(numerator[2].clone(), c1_squared.clone())?;
    let transformed_b = div_real(numerator[1].clone(), c1.clone())?
        - div_real(
            Real::from(2) * numerator[2].clone() * c0.clone(),
            c1_squared.clone(),
        )?;
    let transformed_a = numerator[0].clone()
        - div_real(numerator[1].clone() * c0.clone(), c1.clone())?
        + div_real(numerator[2].clone() * c0.clone() * c0.clone(), c1_squared)?;

    let weight0 = c0.clone();
    let weight1 = c0.clone() + c1.clone();
    let primitive0 = linear_weight_square_primitive(
        &weight0,
        &transformed_a,
        &transformed_b,
        &transformed_c,
        policy,
    )?;
    let primitive1 = linear_weight_square_primitive(
        &weight1,
        &transformed_a,
        &transformed_b,
        &transformed_c,
        policy,
    )?;
    div_real(primitive1 - primitive0, c1.clone())
}

/// Evaluate the primitive of the inverse-square, reciprocal and constant terms in the
/// weight variable.
fn linear_weight_square_primitive(
    weight: &Real,
    transformed_a: &Real,
    transformed_b: &Real,
    transformed_c: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    let log_weight = ln_abs_real(weight.clone(), policy)?;
    Some(
        -div_real(transformed_a.clone(), weight.clone())?
            + transformed_b.clone() * log_weight
            + transformed_c.clone() * weight.clone(),
    )
}

/// Evaluate the reciprocal-weight integral with arctangent, logarithm or the repeated-
/// root primitive according to the discriminant.
fn integrate_reciprocal_quadratic_0_1(
    c1: &Real,
    c2: &Real,
    discriminant: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    match compare_reals(discriminant, &Real::zero(), policy).value()? {
        Ordering::Less => {
            let positive_discriminant = -discriminant.clone();
            let scale = positive_discriminant.sqrt().ok()?;
            let start = div_real(c1.clone(), scale.clone())?;
            let end = div_real(Real::from(2) * c2.clone() + c1.clone(), scale.clone())?;
            Some(Real::from(2) * div_real(end.atan().ok()? - start.atan().ok()?, scale)?)
        }
        Ordering::Greater => {
            let scale = discriminant.clone().sqrt().ok()?;
            let start = reciprocal_quadratic_log_abs_argument(c1, &scale, policy)?;
            let end = reciprocal_quadratic_log_abs_argument(
                &(Real::from(2) * c2.clone() + c1.clone()),
                &scale,
                policy,
            )?;
            div_real(end - start, scale)
        }
        Ordering::Equal => {
            let start = -div_real(Real::from(2), c1.clone())?;
            let end = -div_real(Real::from(2), Real::from(2) * c2.clone() + c1.clone())?;
            Some(end - start)
        }
    }
}

/// Evaluate the rational part of the reduced antiderivative at the initial weight.
fn rational_over_quadratic_at_zero(beta: &Real, c0: &Real) -> Option<Real> {
    div_real(beta.clone(), c0.clone())
}

/// Subtract two logarithms of absolute factors, avoiding a quotient of nested radicals.
fn reciprocal_quadratic_log_abs_argument(
    linear_term: &Real,
    scale: &Real,
    policy: PredicatePolicy,
) -> Option<Real> {
    Some(
        ln_abs_real(linear_term.clone() - scale.clone(), policy)?
            - ln_abs_real(linear_term.clone() + scale.clone(), policy)?,
    )
}

/// Evaluate the rational term at the terminal weight before taking the endpoint
/// difference.
fn rational_over_quadratic_at_one(
    alpha: &Real,
    beta: &Real,
    c0: &Real,
    c1: &Real,
    c2: &Real,
) -> Option<Real> {
    div_real(
        alpha.clone() + beta.clone(),
        c0.clone() + c1.clone() + c2.clone(),
    )
}

/// Select the positive magnitude by certified sign. A zero or unresolved argument gives
/// no logarithm.
fn ln_abs_real(value: Real, policy: PredicatePolicy) -> Option<Real> {
    match compare_reals(&value, &Real::zero(), policy).value()? {
        Ordering::Greater => value.ln().ok(),
        Ordering::Less => (-value).ln().ok(),
        Ordering::Equal => None,
    }
}

/// Lower degree only after proving the leading coefficient zero. Distinguish an empty
/// real root set from an identity or an unavailable decision.
fn solve_quadratic_or_linear_real(
    a: Real,
    b: Real,
    c: Real,
    policy: PredicatePolicy,
) -> Option<Vec<Real>> {
    match compare_reals(&a, &Real::zero(), policy).value()? {
        Ordering::Equal => solve_linear_root(b, c, policy),
        Ordering::Less | Ordering::Greater => solve_quadratic_roots(a, b, c, policy),
    }
}

/// Order the endpoints first and require both inclusive inequalities.
fn real_between_closed(
    value: &Real,
    left: &Real,
    right: &Real,
    policy: PredicatePolicy,
) -> Option<bool> {
    let (min, max) = match compare_reals(left, right, policy).value()? {
        Ordering::Less | Ordering::Equal => (left, right),
        Ordering::Greater => (right, left),
    };
    let lower = compare_reals(value, min, policy).value()?;
    let upper = compare_reals(value, max, policy).value()?;
    Some(
        matches!(lower, Ordering::Equal | Ordering::Greater)
            && matches!(upper, Ordering::Equal | Ordering::Less),
    )
}

/// Map a failed exact division to the caller's unavailable-witness path.
fn div_real(numerator: Real, denominator: Real) -> Option<Real> {
    (numerator / denominator).ok()
}

/// Integrate each coefficient of x y′ − y x′ over the unit interval. A degree-k
/// monomial contributes its coefficient divided by k + 1.
fn cubic_bezier_area_twice(fragment: &CubicBezierRealFragment) -> Real {
    let p0 = fragment.curve.start();
    let p1 = fragment.curve.control0();
    let p2 = fragment.curve.control1();
    let p3 = fragment.curve.end();
    let x = cubic_power_coefficients(&p0.x, &p1.x, &p2.x, &p3.x);
    let y = cubic_power_coefficients(&p0.y, &p1.y, &p2.y, &p3.y);
    let dx = [
        x[1].clone(),
        Real::from(2) * x[2].clone(),
        Real::from(3) * x[3].clone(),
    ];
    let dy = [
        y[1].clone(),
        Real::from(2) * y[2].clone(),
        Real::from(3) * y[3].clone(),
    ];
    let mut area = Real::zero();
    for i in 0..4 {
        for j in 0..3 {
            let coefficient = x[i].clone() * dy[j].clone() - y[i].clone() * dx[j].clone();
            area += (coefficient / Real::from((i + j + 1) as i64))
                .expect("positive polynomial integration denominator");
        }
    }
    area
}

/// Express a cubic Bernstein coordinate in ascending powers for integration.
fn cubic_power_coefficients(p0: &Real, p1: &Real, p2: &Real, p3: &Real) -> [Real; 4] {
    [
        p0.clone(),
        Real::from(3) * (p1.clone() - p0.clone()),
        Real::from(3) * (p2.clone() - Real::from(2) * p1.clone() + p0.clone()),
        p3.clone() - Real::from(3) * p2.clone() + Real::from(3) * p1.clone() - p0.clone(),
    ]
}

/// Return the oriented parallelogram area used in the quadratic Green integral.
fn cross(first: &Point2, second: &Point2) -> Real {
    first.x.clone() * second.y.clone() - first.y.clone() * second.x.clone()
}

/// Horizontal ray incidence, root sets and multiplicity controls.
#[cfg(test)]
mod cubic_ray_tests {
    use super::*;

    include!("../../hypersolve/tests/support/hidden_positive.rs");

    /// Keep the full unit interval and both endpoint incidences for ray tests.
    fn whole_cubic(curve: crate::CubicBezier) -> CubicBezierRealFragment {
        CubicBezierRealFragment {
            source_curve: 0,
            start: CubicBezierRealBreakpoint {
                curve: 0,
                parameter: Real::zero(),
                point: curve.start().clone(),
            },
            end: CubicBezierRealBreakpoint {
                curve: 0,
                parameter: Real::one(),
                point: curve.end().clone(),
            },
            curve,
        }
    }

    /// At y = 1 on (3t², 2t³), x³ = 27/4. The same increasing branch
    /// meets y = 2 at its upper endpoint and never reaches a greater y.
    #[test]
    fn cubic_ray_straddled_bounds() {
        let p = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
        for fragment in [
            whole_cubic(crate::CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2))),
            whole_cubic(crate::CubicBezier::new(p(3, 2), p(1, 0), p(0, 0), p(0, 0))),
        ] {
            for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
                let query = |x, y| cubic_ray_crossing(&Point2::new(x, y), &fragment, policy);
                for n in [188_988_i32, 188_989] {
                    let x = (Real::from(n) / Real::from(100_000)).unwrap();
                    let crosses = 4 * i128::from(n).pow(3) < 27 * 100_000_i128.pow(3);
                    assert_eq!(
                        query(x, Real::one()),
                        RayCrossingResult::Crossings(usize::from(crosses))
                    );
                }
                for delta in [-1, 0, 1] {
                    let y = (Real::from(20_000_000 + delta) / Real::from(10_000_000)).unwrap();
                    assert_eq!(
                        query(Real::zero(), y),
                        RayCrossingResult::Crossings(usize::from(delta <= 0))
                    );
                }
            }
        }
    }

    /// Prepare the image before denying work. Only comparison of
    /// the selected x with the interior of its enclosure can be refused.
    #[test]
    fn cubic_ray_comparison_refusal_and_retry() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let roots = isolate_cubic_ray_roots(
                (-Real::one(), Real::zero(), Real::zero(), Real::from(2)),
                policy,
            )
            .unwrap();
            let [root] = roots.as_slice() else {
                panic!("expected one real cube root")
            };
            let image = transform_algebraic_root_polynomial_image(
                root,
                &[Real::zero(), Real::zero(), Real::from(3)],
                policy,
            );
            let x = (Real::from(188_988) / Real::from(100_000)).unwrap();
            let query = || compare_algebraic_image_to_real(&image, &x, policy);
            let denied = with_budget(WorkBudget::ZERO, || {
                assert_eq!(
                    query(),
                    Err(CurveArrangementLoopRoleBlocker::BudgetExhausted)
                )
            });
            assert!(denied.result.is_err());
            assert_eq!(query(), Ok(Ordering::Greater));
        }
    }

    /// The positive root of 6t³ - 3t is √2/2. At that abscissa
    /// a ray on y = 0 starts on the curve, even without a rational t.
    #[test]
    fn cubic_ray_selected_boundary() {
        let p = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
        let fragment = whole_cubic(crate::CubicBezier::new(
            p(0, 0),
            p(1, -1),
            p(2, -2),
            p(3, 3),
        ));
        let x = (Real::from(3) * Real::from(2).sqrt().unwrap() / Real::from(2)).unwrap();
        let point = Point2::new(x, Real::zero());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            assert_eq!(
                cubic_ray_crossing(&point, &fragment, policy),
                RayCrossingResult::Boundary
            );
        }
    }

    /// The rightward ray from (0, 1) crosses (3t², 2t³) once at the
    /// cube root of one half. Both x and y′ need a quadratic image.
    #[test]
    fn cubic_ray_image_refusals_and_retry() {
        use hypersolve::work_budget::{WorkBudget, with_budget};
        let p = |x: i32, y: i32| Point2::new(Real::from(x), Real::from(y));
        let fragment = whole_cubic(crate::CubicBezier::new(p(0, 0), p(0, 0), p(1, 0), p(3, 2)));
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let query = || cubic_ray_crossing(&p(0, 1), &fragment, policy);
            assert_eq!(query(), RayCrossingResult::Crossings(1));
            for promotions in [0, 1] {
                let denied = with_budget(
                    WorkBudget {
                        refinements: usize::MAX,
                        promotions,
                    },
                    || {
                        assert_eq!(
                            query(),
                            RayCrossingResult::Unknown(
                                CurveArrangementLoopRoleBlocker::BudgetExhausted
                            )
                        );
                    },
                );
                assert_eq!(denied.usage.promotions, promotions);
                assert!(denied.result.is_err());
                assert_eq!(query(), RayCrossingResult::Crossings(1));
            }
        }
        let failed = AlgebraicRootPolynomialImageReport {
            status: AlgebraicRootPolynomialImageStatus::StorageUnavailable,
            image_coefficients: vec![Real::zero(), Real::zero(), Real::from(3)],
            representation: None,
            message: None,
        };
        let verdict =
            compare_algebraic_image_to_real(&failed, &Real::zero(), PredicatePolicy::STRICT);
        assert_eq!(
            verdict,
            Err(CurveArrangementLoopRoleBlocker::StorageUnavailable)
        );
        let unresolved = AlgebraicRootPolynomialImageReport {
            status: AlgebraicRootPolynomialImageStatus::ImageIsolationFailed,
            ..failed
        };
        assert_eq!(
            compare_algebraic_image_to_real(&unresolved, &Real::zero(), PredicatePolicy::STRICT),
            Err(CurveArrangementLoopRoleBlocker::UnsupportedCubicRay)
        );
    }

    /// A coincident ray has a continuum of parameters. A disjoint constant has none.
    #[test]
    fn finite_ray_roots_distinguish_coincidence_from_empty() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let coefficients = |d| (d, Real::zero(), Real::zero(), Real::zero());
            assert_eq!(
                isolate_cubic_ray_roots(coefficients(Real::zero()), policy),
                Err(CurveArrangementLoopRoleBlocker::UnsupportedCubicRay)
            );
            assert!(
                isolate_cubic_ray_roots(coefficients(Real::one()), policy)
                    .unwrap()
                    .is_empty()
            );
        }
    }

    /// Adding a nonzero constant to t³ destroys its triple root at the origin.
    #[test]
    fn triple_root_identity_requires_certified_zero() {
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let coefficients = |d| (d, Real::zero(), Real::zero(), Real::one());
            assert_eq!(
                cubic_triple_root(&coefficients(Real::zero()), policy),
                Some(Real::zero())
            );
            assert!(cubic_triple_root(&coefficients(hidden_positive()), policy).is_none());
        }
    }

    /// A coincident quadratic has infinitely many roots, even after two
    /// reductions of degree. A constant strictly above the ray has none.
    #[test]
    fn reduced_ray_roots_distinguish_coincidence_from_empty() {
        let roots = |c| {
            solve_quadratic_or_linear_real(Real::zero(), Real::zero(), c, PredicatePolicy::STRICT)
        };
        assert!(roots(Real::zero()).is_none());
        assert_eq!(roots(Real::one()), Some(vec![]));
        assert!(roots(hidden_positive()).is_none());
    }

    /// Failure to establish the projected x interval cannot discard an
    /// actual boundary point on a horizontal edge.
    #[test]
    fn horizontal_edge_preserves_an_unresolved_boundary() {
        let query = Point2::new(hidden_positive(), Real::zero());
        assert_eq!(
            line_ray_crossing(
                &query,
                &Point2::new(Real::zero(), Real::zero()),
                &Point2::new(Real::one(), Real::zero()),
                PredicatePolicy::STRICT
            ),
            RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate)
        );
    }

    /// The seam of a full circle has one visit per traversal. A ray
    /// from the center crosses its rightmost point in both directions.
    #[test]
    fn full_circle_seam_toggles_ray_parity() {
        let policy = PredicatePolicy::STRICT;
        let center = Point2::new(Real::zero(), Real::zero());
        let seam = Point2::new(Real::one(), Real::zero());
        for direction in [ArcDirection::Ccw, ArcDirection::Cw] {
            let arc = ExplicitCircularArc::new(
                center.clone(),
                Real::one(),
                seam.clone(),
                seam.clone(),
                direction,
                policy,
            )
            .unwrap();
            let report = crate::arrange_explicit_arcs(&[arc], policy).unwrap();
            assert_eq!(report.fragments.len(), 1);
            assert_eq!(
                explicit_arc_ray_crossing(&center, &report.fragments[0], policy),
                RayCrossingResult::Crossings(1)
            );
        }
    }

    /// Unresolved ownership and x equality must survive even if the
    /// derivative would otherwise discard an even-multiplicity root.
    #[test]
    fn undecided_tangent_boundary_is_not_a_miss() {
        let policy = PredicatePolicy::STRICT;
        assert_eq!(ray_parameter(&hidden_positive(), policy), None);
        let point = Point2::new(Real::zero(), Real::zero());
        assert_eq!(
            ray_crossings_from_roots(
                &point,
                vec![Real::zero()],
                |_| Some(Point2::new(hidden_positive(), Real::zero())),
                |_| Some(Real::zero()),
                |_| Some(Real::one()),
                policy
            ),
            RayCrossingResult::Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate)
        );
    }

    /// A horizontal return can hit the query beyond both endpoints
    /// while missing points inside the control hull. The maxima of
    /// 8t(1−t), 12t(1−t) and 27t²(1−t) are 2, 3 and 4.
    #[test]
    fn horizontal_turns_check_the_image_in_both_directions() {
        use RayCrossingResult::{Boundary, Crossings, Unknown};
        let p = |x: i32| Point2::new(x.into(), 1.into());
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            for x in -1..=5 {
                let expected = |max| {
                    if (0..=max).contains(&x) {
                        Boundary
                    } else {
                        Crossings(0)
                    }
                };
                assert_eq!(
                    horizontal_quadratic_ray(
                        [0, 4, 0].map(|v| Point2::new((v - x).into(), 0.into())),
                        policy
                    ),
                    expected(2)
                );
                for (a, b, max) in [(4, 4, 3), (0, 9, 4), (9, 0, 4)] {
                    let c = whole_cubic(crate::CubicBezier::new(p(0), p(a), p(b), p(0)));
                    assert_eq!(cubic_ray_crossing(&p(x), &c, policy), expected(max));
                }
                // At weight 2 the projected maximum is 6t(1−t)·2/(1+2t(1−t))
                // at t=1/2. Zero weight removes the middle control entirely.
                let h = |x: i32, w: i32| HomogeneousPoint2 {
                    x: x.into(),
                    y: w.into(),
                    w: w.into(),
                };
                for w in [0, 2] {
                    let f = RationalQuadraticCellFragment {
                        source_curve: 0,
                        start_point: p(0),
                        end_point: p(0),
                        start_control: h(0, 1),
                        control: h(3 * w, w),
                        end_control: h(0, 1),
                    };
                    assert_eq!(conic_ray_crossing(&p(x), &f, policy), expected(w));
                }
            }
            let unknown = Unknown(CurveArrangementLoopRoleBlocker::UndecidablePredicate);
            let residual = |x: i32| Point2::new(x.into(), 0.into());
            assert_eq!(
                horizontal_quadratic_ray(
                    [
                        residual(1),
                        Point2::new(1.into(), hidden_positive()),
                        residual(1)
                    ],
                    policy
                ),
                unknown
            );
            assert_eq!(
                horizontal_quadratic_ray(
                    [
                        Point2::new(hidden_positive(), 0.into()),
                        residual(1),
                        residual(1)
                    ],
                    policy
                ),
                unknown
            );
            let c = whole_cubic(crate::CubicBezier::new(p(0), p(1), p(2), p(3)));
            assert_eq!(
                cubic_ray_crossing(&Point2::new(hidden_positive(), 1.into()), &c, policy),
                unknown
            );
        }
    }
}

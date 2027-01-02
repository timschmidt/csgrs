//! Connect oriented split fragments into open chains and closed boundary walks.
//!
//! Two labelled endpoints use their arrangement vertex IDs. Otherwise traversal
//! can compare native coordinates or represented roots under the curve policy.
//! A branch can use a certified successor or compare outgoing derivatives,
//! including higher-order contact at a common tangent. The result refers back
//! to the supplied fragments. Missing evidence can leave traversal uncertain.
//! Refusing a retained endpoint box, coordinate equation, tangent pair,
//! adjacency row or chain index stops the walk with storage uncertainty.
//! Scalar internals and source curve clones have separate requirements.

use crate::policy::{classification_after_work, decided_after_work};
use crate::{CurvePointData2, storage};
use std::{borrow::Cow, cmp::Ordering, collections::HashMap};

use crate::bezier_tangent_order::{
    compare_algebraic_equal_curvature_third_order,
    compare_algebraic_tangent_filled_left_face_sign_only,
    compare_algebraic_tangent_turn_from_base_sign_only,
};
use crate::classify::{compare_reals, is_zero, real_sign};
use crate::{
    BezierAlgebraicEndpointImage2, BezierAlgebraicSameTangentOrderStatus,
    BezierAlgebraicTangentOrderStatus, BezierAlgebraicTangentVector2, BezierEndpoint,
    BezierParameter2, BezierSplitFragment2, BezierSubcurve2, BezierTangentTurnOrdering2,
    Classification, CurveContext, CurveError, CurveResult, Point2,
    RationalBezierAlgebraicPointImage2, RationalBezierAlgebraicTangentImage2, UncertaintyReason,
    ZeroKnowledge, compare_algebraic_same_tangent_second_order,
    compare_algebraic_same_tangent_third_order,
};
use hyperreal::{Rational, Real, RealSign};
use hypersolve::AlgebraicRootRepresentation;

/// One retained Bezier arrangement fragment with source provenance.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierArrangementFragment2 {
    /// Index of the input curve from which this span was split.
    source_curve_index: usize,
    /// Position assigned to this split piece by the source-curve producer.
    source_fragment_index: usize,
    /// Arrangement vertex at the oriented start, when supplied by topology.
    start_topology_vertex: Option<usize>,
    /// Arrangement vertex at the oriented end, when supplied by topology.
    end_topology_vertex: Option<usize>,
    /// Original geometry and parameter selection for this piece.
    fragment: BezierSplitFragment2,
}

/// Oriented split fragments with endpoint and provenance data for boundary traversal.
pub(crate) struct BezierArrangementGraph2 {
    /// Input order defines the fragment indices used in successor lists and output chains.
    fragments: Vec<BezierArrangementFragment2>,
}

/// One endpoint-connected traversal chain through retained Bezier fragments.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct BezierArrangementChain2 {
    /// Ordered positions in the graph’s fragment storage.
    fragment_indices: Vec<usize>,
    /// Closure recorded by traversal or supplied by the chain constructor.
    closed: bool,
}

/// Chains with disjoint fragment indices produced by retained boundary traversal.
#[derive(Clone, Debug, Default, PartialEq)]
pub(crate) struct BezierArrangementTraversal2 {
    /// Open or closed walks sharing no fragment index.
    chains: Vec<BezierArrangementChain2>,
}

impl BezierArrangementFragment2 {
    /// Constructs a retained fragment with source-curve and fragment provenance.
    pub const fn new(
        source_curve_index: usize,
        source_fragment_index: usize,
        fragment: BezierSplitFragment2,
    ) -> Self {
        Self {
            source_curve_index,
            source_fragment_index,
            start_topology_vertex: None,
            end_topology_vertex: None,
            fragment,
        }
    }

    /// Attach the optional vertex IDs for the current fragment orientation. Traversal trusts two
    /// supplied IDs to decide incidence.
    pub(crate) const fn with_topology_vertices(
        mut self,
        start_topology_vertex: Option<usize>,
        end_topology_vertex: Option<usize>,
    ) -> Self {
        self.start_topology_vertex = start_topology_vertex;
        self.end_topology_vertex = end_topology_vertex;
        self
    }

    /// Return the vertex ID assigned to the outgoing start, if the producer supplied one.
    pub(crate) const fn start_topology_vertex(&self) -> Option<usize> {
        self.start_topology_vertex
    }

    /// Return the vertex ID assigned to the arriving end, if supplied.
    pub(crate) const fn end_topology_vertex(&self) -> Option<usize> {
        self.end_topology_vertex
    }

    /// Returns the source curve index supplied to the graph builder.
    pub const fn source_curve_index(&self) -> usize {
        self.source_curve_index
    }

    /// Returns the fragment index within the source curve supplied to the builder.
    pub const fn source_fragment_index(&self) -> usize {
        self.source_fragment_index
    }

    /// Returns the retained split fragment.
    pub const fn fragment(&self) -> &BezierSplitFragment2 {
        &self.fragment
    }
}

impl BezierArrangementGraph2 {
    /// Keep the producer’s fragment order and topology evidence for subsequent walks.
    /// Construction performs no adjacency or degree checks.
    pub(crate) fn from_certified_fragments(fragments: Vec<BezierArrangementFragment2>) -> Self {
        Self { fragments }
    }

    /// Returns retained fragments.
    pub fn fragments(&self) -> &[BezierArrangementFragment2] {
        &self.fragments
    }

    /// Returns the number of retained fragments.
    pub fn len(&self) -> usize {
        self.fragments.len()
    }

    /// Connect retained endpoints and follow the earliest outgoing turn from each
    /// incoming tangent. Shared vertex IDs take precedence over coordinates.
    /// Within a shared outgoing direction, compare the branches’ first normal
    /// departures relative to the angular cut. Equal departures can require
    /// speed-normalized curvature and third-order comparison.
    /// A missing or unresolved branch choice leaves the traversal uncertain.
    /// A refused work scope blocks even a walk resolved entirely by topology.
    pub fn traverse_retained_with_tangent_order(
        &self,
        policy: &CurveContext,
    ) -> Classification<BezierArrangementTraversal2> {
        self.traverse_retained_with_certified_successors(&[], policy)
    }

    /// Use a supplied successor when it belongs to the current adjacency list. Resolve uncovered
    /// branches in base-relative turn order.
    pub(crate) fn traverse_retained_with_certified_successors(
        &self,
        certified_successors: &[Option<usize>],
        policy: &CurveContext,
    ) -> Classification<BezierArrangementTraversal2> {
        self.traverse_retained_with_successor_rule(certified_successors, false, policy)
    }

    /// Follow supplied successors with the filled-left face convention at uncovered branches.
    pub(crate) fn traverse_retained_filled_left_faces_with_certified_successors(
        &self,
        certified_successors: &[Option<usize>],
        policy: &CurveContext,
    ) -> Classification<BezierArrangementTraversal2> {
        self.traverse_retained_with_successor_rule(certified_successors, true, policy)
    }

    /// Build adjacency before walking chains. With successor evidence, defer tangent
    /// construction until an uncovered branch needs ordering. Walk predecessor-free starts first
    /// and then remaining cycles.
    fn traverse_retained_with_successor_rule(
        &self,
        certified_successors: &[Option<usize>],
        filled_left_faces: bool,
        policy: &CurveContext,
    ) -> Classification<BezierArrangementTraversal2> {
        crate::policy::classify_with_work(|| {
            self.walk_retained_fragments(certified_successors, filled_left_faces, policy)
        })
    }

    /// Assemble endpoint evidence and walk the graph inside the caller’s work checks.
    fn walk_retained_fragments(
        &self,
        certified_successors: &[Option<usize>],
        filled_left_faces: bool,
        policy: &CurveContext,
    ) -> Classification<BezierArrangementTraversal2> {
        let defer_tangent_order_evidence = !certified_successors.is_empty();
        let complete_topology_vertices = defer_tangent_order_evidence
            && self.fragments.iter().all(|fragment| {
                fragment.start_topology_vertex().is_some()
                    && fragment.end_topology_vertex().is_some()
            });
        let initial_endpoint_scope = if defer_tangent_order_evidence {
            RetainedEndpointScope::Connectivity
        } else {
            RetainedEndpointScope::TangentOrder
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "retained-endpoint-scope",
            if complete_topology_vertices {
                "topology-connectivity-first"
            } else if defer_tangent_order_evidence {
                "coordinate-connectivity-first"
            } else {
                "tangent-order-immediate"
            },
        );
        let mut endpoints = decided!(storage::workspace(self.fragments.len()));
        for fragment in &self.fragments {
            let endpoints_for_fragment = if complete_topology_vertices {
                retained_topology_endpoint_data(fragment)
            } else {
                match retained_endpoint_data(fragment, initial_endpoint_scope, policy) {
                    Some(Classification::Decided(endpoints)) => endpoints,
                    Some(Classification::Uncertain(reason)) => {
                        return Classification::Uncertain(reason);
                    }
                    None => return Classification::Uncertain(UncertaintyReason::Boundary),
                }
            };
            endpoints.push(endpoints_for_fragment);
        }

        let (outgoing, predecessors) = decided!(retained_tangent_adjacency(&endpoints, policy));
        if defer_tangent_order_evidence
            && outgoing.iter().enumerate().any(|(index, candidates)| {
                candidates.len() > 1
                    && !certified_successors
                        .get(index)
                        .copied()
                        .flatten()
                        .is_some_and(|successor| candidates.contains(&successor))
            })
        {
            #[cfg(feature = "dispatch-trace")]
            hyperreal::dispatch_trace::record(
                "hypercurve",
                "retained-endpoint-scope",
                "tangent-order-rebuild",
            );
            endpoints.clear();
            for fragment in &self.fragments {
                let endpoints_for_fragment = match retained_endpoint_data(
                    fragment,
                    RetainedEndpointScope::TangentOrder,
                    policy,
                ) {
                    Some(Classification::Decided(endpoints)) => endpoints,
                    Some(Classification::Uncertain(reason)) => {
                        return Classification::Uncertain(reason);
                    }
                    None => return Classification::Uncertain(UncertaintyReason::Boundary),
                };
                endpoints.push(endpoints_for_fragment);
            }
        }

        let mut used = decided!(storage::workspace(self.fragments.len()));
        used.resize(self.fragments.len(), false);
        let mut chains = Vec::new();
        for index in 0..self.fragments.len() {
            if predecessors[index] == 0 && !used[index] {
                match follow_retained_tangent_ordered_chain(
                    index,
                    &outgoing,
                    &endpoints,
                    &self.fragments,
                    certified_successors,
                    filled_left_faces,
                    &mut used,
                    policy,
                ) {
                    Classification::Decided(chain) => decided!(storage::push(&mut chains, chain)),
                    Classification::Uncertain(reason) => {
                        return Classification::Uncertain(reason);
                    }
                }
            }
        }
        for index in 0..self.fragments.len() {
            if !used[index] {
                match follow_retained_tangent_ordered_chain(
                    index,
                    &outgoing,
                    &endpoints,
                    &self.fragments,
                    certified_successors,
                    filled_left_faces,
                    &mut used,
                    policy,
                ) {
                    Classification::Decided(chain) => decided!(storage::push(&mut chains, chain)),
                    Classification::Uncertain(reason) => {
                        return Classification::Uncertain(reason);
                    }
                }
            }
        }

        decided_arrangement_traversal(chains)
    }
}

impl BezierArrangementChain2 {
    /// Record a walk with its supplied closure flag. An empty or repeated index
    /// is a topology error. The caller supplies the graph and closure evidence.
    pub fn new(fragment_indices: Vec<usize>, closed: bool) -> CurveResult<Self> {
        validate_arrangement_chain_indices(&fragment_indices)?;
        Ok(Self {
            fragment_indices,
            closed,
        })
    }

    /// Returns retained fragment indices in traversal order.
    pub fn fragment_indices(&self) -> &[usize] {
        &self.fragment_indices
    }

    /// Return the closure flag recorded for the walk.
    pub const fn is_closed(&self) -> bool {
        self.closed
    }

    /// Returns the number of fragments in the chain.
    pub fn len(&self) -> usize {
        self.fragment_indices.len()
    }
}

impl BezierArrangementTraversal2 {
    /// Collect walks after checking that each index occurs at most once across
    /// all chains. An empty collection represents a traversal with no fragments.
    /// Storage refusal while collecting indices is distinct from a repeated index.
    pub fn new(chains: Vec<BezierArrangementChain2>) -> CurveResult<Self> {
        validate_arrangement_traversal_indices(&chains)?;
        Ok(Self { chains })
    }

    /// Returns endpoint-connected chains.
    pub fn chains(&self) -> &[BezierArrangementChain2] {
        &self.chains
    }
}

/// Reject empty chains and repeated indices within a chain with a topology error. This check
/// needs no graph and cannot check endpoint incidence.
fn validate_arrangement_chain_indices(fragment_indices: &[usize]) -> CurveResult<()> {
    if fragment_indices.is_empty() {
        return Err(CurveError::Topology(
            "retained Bezier arrangement chain must carry at least one fragment index".to_owned(),
        ));
    }

    if fragment_indices.iter().enumerate().any(|(index, value)| {
        fragment_indices[index + 1..]
            .iter()
            .any(|candidate| candidate == value)
    }) {
        return Err(CurveError::Topology(
            "retained Bezier arrangement chain fragment indices must be unique".to_owned(),
        ));
    }
    Ok(())
}

/// Validate each chain and reject any shared fragment index across chains. An empty set of
/// chains is valid.
fn validate_arrangement_traversal_indices(chains: &[BezierArrangementChain2]) -> CurveResult<()> {
    let count = chains.iter().try_fold(0usize, |total, chain| {
        validate_arrangement_chain_indices(chain.fragment_indices())?;
        total
            .checked_add(chain.len())
            .ok_or(CurveError::UncertainFiniteCurveProjection {
                reason: UncertaintyReason::StorageUnavailable,
            })
    })?;
    let mut indices = crate::policy::require_projection(storage::workspace(count))?;
    for chain in chains {
        indices.extend_from_slice(chain.fragment_indices());
    }
    indices.sort_unstable();
    if indices.windows(2).any(|window| window[0] == window[1]) {
        return Err(CurveError::Topology(
            "retained Bezier arrangement traversal chains must not reuse fragment indices"
                .to_owned(),
        ));
    }
    Ok(())
}

/// Package a walk and its closure flag, mapping rejected index sequences to an unsupported
/// classification.
fn decided_arrangement_chain(
    fragment_indices: Vec<usize>,
    closed: bool,
) -> Classification<BezierArrangementChain2> {
    match BezierArrangementChain2::new(fragment_indices, closed) {
        Ok(chain) => Classification::Decided(chain),
        Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
    }
}

/// Publish only after validating index uniqueness. Preserve a refused
/// reservation separately from an unsupported chain topology.
fn decided_arrangement_traversal(
    chains: Vec<BezierArrangementChain2>,
) -> Classification<BezierArrangementTraversal2> {
    match BezierArrangementTraversal2::new(chains) {
        Ok(traversal) => Classification::Decided(traversal),
        Err(CurveError::UncertainFiniteCurveProjection { reason }) => {
            Classification::Uncertain(reason)
        }
        Err(_) => Classification::Uncertain(UncertaintyReason::Unsupported),
    }
}

#[derive(Clone, Debug)]
/// Native endpoint positions and first derivatives, with optional higher derivatives at the
/// start.
struct EndpointData {
    /// First point in the oriented span.
    start: Point2,
    /// Last point in the oriented span.
    end: Point2,
    /// Velocity at the outgoing start.
    start_tangent: TangentVector,
    /// Velocity arriving at the end.
    end_tangent: TangentVector,
    /// Acceleration for a first-order tie at the start.
    start_second_derivative: Option<TangentVector>,
    /// Jerk for a higher-order tie at the start.
    start_third_derivative: Option<TangentVector>,
}

#[derive(Clone, Debug, Eq, Hash, PartialEq)]
/// Hash key for a point whose two scalar coordinates already store rational values.
struct ExactRationalPointKey(
    /// Horizontal and vertical coordinates in that order.
    [Rational; 2],
);

impl ExactRationalPointKey {
    /// Extract stored rational coordinates for hashing. A point with either coordinate in
    /// another scalar representation has no key.
    fn from_point(point: &Point2) -> Option<Self> {
        Some(Self([
            point.x().exact_rational_ref()?.clone(),
            point.y().exact_rational_ref()?.clone(),
        ]))
    }
}

/// Minimum fragment count at which adjacency builds an index instead of scanning every start.
const EXACT_ENDPOINT_BUCKET_MIN_COUNT: usize = 16;

#[derive(Debug, Default)]
/// Candidate start indices grouped by topology identity and exact rational coordinate key.
struct RetainedEndpointStartIndex {
    /// All labelled starts grouped by arrangement vertex.
    by_vertex: HashMap<usize, Vec<usize>>,
    /// Rational-coordinate buckets for starts carrying a vertex ID.
    with_vertex_exact: HashMap<ExactRationalPointKey, Vec<usize>>,
    /// Labelled starts whose coordinates lack a rational hash key.
    with_vertex_unkeyed: Vec<usize>,
    /// Rational-coordinate buckets for starts without a vertex ID.
    without_vertex_exact: HashMap<ExactRationalPointKey, Vec<usize>>,
    /// Unlabelled starts requiring a coordinate comparison or lacking a position.
    without_vertex_unkeyed: Vec<usize>,
}

/// Append in fragment order. Only a new key can require another table slot.
/// Used for starts and ends. On refusal the caller must drop the partial index.
pub(crate) fn push_endpoint_index<K: Eq + std::hash::Hash>(
    buckets: &mut HashMap<K, Vec<usize>>,
    key: K,
    fragment: usize,
) -> Classification<()> {
    if buckets.len() == buckets.capacity() && !buckets.contains_key(&key) {
        decided!(storage::reserve(1, |count| buckets.try_reserve(count)));
    }
    storage::push(buckets.entry(key).or_default(), fragment)
}

impl RetainedEndpointStartIndex {
    /// Partition starts in fragment order, recording labelled starts in the vertex map as well.
    /// Stop on a failed table or vector reservation before any candidate search.
    fn new(endpoints: &[RetainedEndpointData]) -> Classification<Self> {
        let mut index = Self::default();
        for (endpoint_index, endpoint) in endpoints.iter().enumerate() {
            let (exact, unkeyed) = if let Some(vertex) = endpoint.start_topology_vertex {
                decided!(push_endpoint_index(
                    &mut index.by_vertex,
                    vertex,
                    endpoint_index
                ));
                (&mut index.with_vertex_exact, &mut index.with_vertex_unkeyed)
            } else {
                (
                    &mut index.without_vertex_exact,
                    &mut index.without_vertex_unkeyed,
                )
            };
            match endpoint
                .start
                .as_ref()
                .and_then(exact_retained_endpoint_key)
            {
                Some(key) => decided!(push_endpoint_index(exact, key, endpoint_index)),
                None => decided!(storage::push(unkeyed, endpoint_index)),
            }
        }
        Classification::Decided(index)
    }

    /// Visit plausible starts until the callback returns an error. Two vertex IDs decide
    /// connectivity. A coordinate-bearing end without a rational key may still match any
    /// unlabelled start.
    fn try_for_each_candidate<E>(
        &self,
        vertex: Option<usize>,
        endpoint: Option<&RetainedEndpointKey>,
        endpoint_count: usize,
        mut visit: impl FnMut(usize) -> Result<(), E>,
    ) -> Result<(), E> {
        let key = endpoint.and_then(exact_retained_endpoint_key);
        if let Some(vertex) = vertex {
            let Some(key) = key.as_ref() else {
                if !self.without_vertex_exact.is_empty() || !self.without_vertex_unkeyed.is_empty()
                {
                    // Only position can decide incidence with an unlabelled start.
                    return (0..endpoint_count).try_for_each(visit);
                }
                return self
                    .by_vertex
                    .get(&vertex)
                    .into_iter()
                    .flatten()
                    .copied()
                    .try_for_each(visit);
            };
            self.by_vertex
                .get(&vertex)
                .into_iter()
                .flatten()
                .copied()
                .try_for_each(&mut visit)?;
            return self
                .without_vertex_exact
                .get(key)
                .into_iter()
                .flatten()
                .chain(&self.without_vertex_unkeyed)
                .copied()
                .try_for_each(visit);
        }
        let Some(key) = key.as_ref() else {
            return (0..endpoint_count).try_for_each(visit);
        };
        self.with_vertex_exact
            .get(key)
            .into_iter()
            .flatten()
            .chain(self.without_vertex_exact.get(key).into_iter().flatten())
            .chain(&self.with_vertex_unkeyed)
            .chain(&self.without_vertex_unkeyed)
            .copied()
            .try_for_each(visit)
    }
}

/// Index native points with two stored rational coordinates. Represented roots take the
/// comparison path even when a point witness is available.
fn exact_retained_endpoint_key(endpoint: &RetainedEndpointKey) -> Option<ExactRationalPointKey> {
    match endpoint {
        RetainedEndpointKey::Exact(point) => ExactRationalPointKey::from_point(point),
        RetainedEndpointKey::Algebraic { .. } | RetainedEndpointKey::Deferred(_) => None,
    }
}

#[derive(Clone, Debug)]
/// Cartesian derivative components in the current traversal direction.
struct TangentVector {
    /// Horizontal component, before normalization.
    dx: Real,
    /// Vertical component in the same parameterization.
    dy: Real,
}

#[derive(Clone, Debug)]
/// Both oriented endpoints and the evidence available for a successor comparison.
struct RetainedEndpointData {
    /// Coordinate evidence for the outgoing start, including deferred source images.
    start: Option<RetainedEndpointKey>,
    /// Coordinate evidence for the arriving end, including deferred source images.
    end: Option<RetainedEndpointKey>,
    /// Identity supplied by topology for the oriented start.
    start_topology_vertex: Option<usize>,
    /// Identity supplied by topology for the oriented end.
    end_topology_vertex: Option<usize>,
    /// Outgoing first derivative, when already available.
    start_tangent: Option<RetainedTangentVector>,
    /// Arriving first derivative, when already available.
    end_tangent: Option<RetainedTangentVector>,
    /// Outgoing acceleration for comparing curvature.
    start_second_derivative: Option<RetainedTangentVector>,
    /// Outgoing jerk for resolving higher contact.
    start_third_derivative: Option<RetainedTangentVector>,
    /// Original selected source for deferred start derivatives.
    start_derivative_source: Option<RetainedAlgebraicDerivativeSource>,
    /// Original selected source for a deferred incoming tangent.
    end_derivative_source: Option<RetainedAlgebraicDerivativeSource>,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Select the evidence requested during endpoint setup.
enum RetainedEndpointScope {
    /// Request the positions or vertex IDs used to join fragments.
    Connectivity,
    /// Also request the directions used to resolve branches.
    TangentOrder,
}

#[derive(Clone, Debug, PartialEq)]
/// Cartesian position available for comparing endpoints without a pair of vertex IDs.
enum RetainedEndpointKey {
    /// A native point, possibly with nonrational exact coordinates.
    Exact(
        /// Position retained by the fragment.
        Box<Point2>,
    ),
    /// Two selected scalar roots for an algebraic image.
    Algebraic {
        /// Horizontal coordinate with its polynomial and isolator.
        x: Box<AlgebraicRootRepresentation>,
        /// Vertical coordinate with its polynomial and isolator.
        y: Box<AlgebraicRootRepresentation>,
    },
    /// A labelled endpoint whose selected source can supply its position on demand.
    Deferred(
        /// Shares the successful point projection across coordinate comparisons.
        BezierAlgebraicEndpointImage2,
    ),
}

impl RetainedEndpointKey {
    /// Keep the native point without duplicating its shared coordinate data.
    fn exact(point: Point2) -> Classification<Self> {
        crate::storage::boxed(point).map(Self::Exact)
    }

    /// Preserve each selected coordinate and its local evidence. The first
    /// copy drops if the second equation or either box cannot be retained.
    fn algebraic(
        x: &AlgebraicRootRepresentation,
        y: &AlgebraicRootRepresentation,
    ) -> Classification<Self> {
        let component = |root: &AlgebraicRootRepresentation| {
            let copy = decided!(crate::storage::coefficient_storage(
                hypersolve::copy_represented_root(root)
            ));
            crate::storage::boxed(copy)
        };
        Classification::Decided(Self::Algebraic {
            x: decided!(component(x)),
            y: decided!(component(y)),
        })
    }
}

#[derive(Clone, Debug)]
/// Direction or higher derivative used at an arrangement vertex.
enum RetainedTangentVector {
    /// Derivative available in exact scalar coordinates.
    Native(
        /// Components in the oriented fragment parameter.
        Box<TangentVector>,
    ),
    /// Derivative with represented roots or a selected parametric source.
    Algebraic(
        /// Definition used for joint scalar predicates and reversal.
        Box<BezierAlgebraicTangentVector2>,
    ),
}

impl RetainedTangentVector {
    /// Keep an oriented pair of exact scalars only if its box is available.
    fn native(vector: TangentVector) -> Classification<Self> {
        crate::storage::boxed(vector).map(Self::Native)
    }

    /// Preserve a missing derivative separately from a refused native box.
    fn optional_native(vector: Option<TangentVector>) -> Classification<Option<Self>> {
        match vector {
            Some(v) => Self::native(v).map(Some),
            None => Classification::Decided(None),
        }
    }

    /// Retain a selected derivative without projecting its coordinates.
    fn algebraic(vector: BezierAlgebraicTangentVector2) -> Classification<Self> {
        crate::storage::boxed(vector).map(Self::Algebraic)
    }
}

#[derive(Clone, Debug)]
/// Position and derivative evidence for one end before assembling an oriented fragment.
struct RetainedEndpointSideData {
    /// Stored endpoint for coordinate equality.
    point: Option<RetainedEndpointKey>,
    /// First derivative in the current orientation.
    tangent: Option<RetainedTangentVector>,
    /// Second derivative when available.
    second_derivative: Option<RetainedTangentVector>,
    /// Third derivative when available.
    third_derivative: Option<RetainedTangentVector>,
    /// Selected source for a derivative that has yet to be evaluated.
    derivative_source: Option<RetainedAlgebraicDerivativeSource>,
}

#[derive(Clone, Debug)]
/// Deferred derivative evaluation at a selected parameter on the source curve.
struct RetainedAlgebraicDerivativeSource {
    /// Exact source span for differentiation.
    curve: Box<BezierSubcurve2>,
    /// Evaluation point selected on that span.
    parameter: crate::BezierAlgebraicParameter2,
    /// Whether odd-order derivatives require a sign change.
    reversed: bool,
}

/// Copy the two vertex IDs into a connectivity record without evaluating positions or
/// derivatives.
fn retained_topology_endpoint_data(
    arrangement_fragment: &BezierArrangementFragment2,
) -> RetainedEndpointData {
    RetainedEndpointData {
        start: None,
        end: None,
        start_topology_vertex: arrangement_fragment.start_topology_vertex(),
        end_topology_vertex: arrangement_fragment.end_topology_vertex(),
        start_tangent: None,
        end_tangent: None,
        start_second_derivative: None,
        start_third_derivative: None,
        start_derivative_source: None,
        end_derivative_source: None,
    }
}

/// Collect the positions and derivatives available for an oriented split fragment. Some carriers
/// contribute only topology IDs. Propagate an unresolved endpoint classification before
/// traversal.
fn retained_endpoint_data(
    arrangement_fragment: &BezierArrangementFragment2,
    scope: RetainedEndpointScope,
    policy: &CurveContext,
) -> Option<Classification<RetainedEndpointData>> {
    let fragment = arrangement_fragment.fragment();
    match fragment {
        BezierSplitFragment2::Materialized { curve, .. }
            if scope == RetainedEndpointScope::Connectivity =>
        {
            let (start, end) = curve.endpoints();
            Some(Classification::Decided(RetainedEndpointData {
                start: Some(decided!(RetainedEndpointKey::exact(start), Some)),
                end: Some(decided!(RetainedEndpointKey::exact(end), Some)),
                start_topology_vertex: arrangement_fragment.start_topology_vertex(),
                end_topology_vertex: arrangement_fragment.end_topology_vertex(),
                start_tangent: None,
                end_tangent: None,
                start_second_derivative: None,
                start_third_derivative: None,
                start_derivative_source: None,
                end_derivative_source: None,
            }))
        }
        BezierSplitFragment2::Materialized { curve, .. } => match curve.endpoint_data(policy) {
            Classification::Decided(data) => Some(Classification::Decided(RetainedEndpointData {
                start: Some(decided!(RetainedEndpointKey::exact(data.start), Some)),
                end: Some(decided!(RetainedEndpointKey::exact(data.end), Some)),
                start_topology_vertex: arrangement_fragment.start_topology_vertex(),
                end_topology_vertex: arrangement_fragment.end_topology_vertex(),
                start_tangent: Some(decided!(
                    RetainedTangentVector::native(data.start_tangent),
                    Some
                )),
                end_tangent: Some(decided!(
                    RetainedTangentVector::native(data.end_tangent),
                    Some
                )),
                start_second_derivative: decided!(
                    RetainedTangentVector::optional_native(data.start_second_derivative),
                    Some
                ),
                start_third_derivative: decided!(
                    RetainedTangentVector::optional_native(data.start_third_derivative),
                    Some
                ),
                start_derivative_source: None,
                end_derivative_source: None,
            })),
            Classification::Uncertain(reason) => Some(Classification::Uncertain(reason)),
        },
        BezierSplitFragment2::RetainedBezier {
            reversed,
            start,
            end,
            source_curve,
            start_image,
            end_image,
        } => {
            let source_start_topology_vertex = if *reversed {
                arrangement_fragment.end_topology_vertex()
            } else {
                arrangement_fragment.start_topology_vertex()
            };
            let source_end_topology_vertex = if *reversed {
                arrangement_fragment.start_topology_vertex()
            } else {
                arrangement_fragment.end_topology_vertex()
            };
            let source_start = match retained_endpoint_side_data(
                start,
                start_image.as_ref(),
                Some(source_curve),
                source_start_topology_vertex,
                scope,
                policy,
            ) {
                Classification::Decided(data) => data,
                Classification::Uncertain(reason) => {
                    return Some(Classification::Uncertain(reason));
                }
            };
            let source_end = match retained_endpoint_side_data(
                end,
                end_image.as_ref(),
                Some(source_curve),
                source_end_topology_vertex,
                scope,
                policy,
            ) {
                Classification::Decided(data) => data,
                Classification::Uncertain(reason) => {
                    return Some(Classification::Uncertain(reason));
                }
            };
            let (start, end) = if *reversed {
                let start = decided!(
                    reverse_retained_endpoint_side_option(source_end, policy),
                    Some
                );
                let end = decided!(
                    reverse_retained_endpoint_side_option(source_start, policy),
                    Some
                );
                (start, end)
            } else {
                (source_start, source_end)
            };
            let (
                start,
                start_tangent,
                start_second_derivative,
                start_third_derivative,
                start_derivative_source,
            ) = retained_endpoint_side_parts(start);
            let (end, end_tangent, _, _, end_derivative_source) = retained_endpoint_side_parts(end);
            Some(Classification::Decided(RetainedEndpointData {
                start,
                end,
                start_topology_vertex: arrangement_fragment.start_topology_vertex(),
                end_topology_vertex: arrangement_fragment.end_topology_vertex(),
                start_tangent,
                end_tangent,
                start_second_derivative,
                start_third_derivative,
                start_derivative_source,
                end_derivative_source,
            }))
        }
        BezierSplitFragment2::AnalyticParallel(fragment) => {
            let data = match analytic_parallel_endpoint_data(fragment, policy) {
                Classification::Decided(data) => data,
                Classification::Uncertain(reason) => {
                    return Some(Classification::Uncertain(reason));
                }
            };
            Some(Classification::Decided(RetainedEndpointData {
                start: Some(decided!(RetainedEndpointKey::exact(data.start), Some)),
                end: Some(decided!(RetainedEndpointKey::exact(data.end), Some)),
                start_topology_vertex: arrangement_fragment.start_topology_vertex(),
                end_topology_vertex: arrangement_fragment.end_topology_vertex(),
                start_tangent: decided!(
                    RetainedTangentVector::optional_native(
                        (scope == RetainedEndpointScope::TangentOrder)
                            .then_some(data.start_tangent)
                    ),
                    Some
                ),
                end_tangent: decided!(
                    RetainedTangentVector::optional_native(
                        (scope == RetainedEndpointScope::TangentOrder).then_some(data.end_tangent)
                    ),
                    Some
                ),
                start_second_derivative: None,
                start_third_derivative: None,
                start_derivative_source: None,
                end_derivative_source: None,
            }))
        }
        BezierSplitFragment2::AlgebraicChord(chord) => {
            let endpoint_key = |endpoint: &crate::CurvePoint2| match endpoint {
                crate::CurvePoint2(CurvePointData2::Exact(point)) => {
                    RetainedEndpointKey::exact(point.clone()).map(Some)
                }
                crate::CurvePoint2(CurvePointData2::Algebraic(point)) => {
                    let Some((x, y)) = decided!(point.resolved(policy))
                        .and_then(retained_algebraic_coordinate_roots)
                    else {
                        return Classification::Decided(None);
                    };
                    RetainedEndpointKey::algebraic(x, y).map(Some)
                }
                crate::CurvePoint2(CurvePointData2::AlgebraicChordPair(_)) => {
                    Classification::Decided(None)
                }
                crate::CurvePoint2(CurvePointData2::AlgebraicCuspChord(_))
                | crate::CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(_))
                | crate::CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                | crate::CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | crate::CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => Classification::Decided(None),
            };
            let mut data = retained_topology_endpoint_data(arrangement_fragment);
            data.start = decided!(endpoint_key(chord.start()), Some);
            data.end = decided!(endpoint_key(chord.end()), Some);
            Some(Classification::Decided(data))
        }
        BezierSplitFragment2::AlgebraicCuspSemicircle(_) => Some(Classification::Decided(
            retained_topology_endpoint_data(arrangement_fragment),
        )),
        BezierSplitFragment2::SelectedFiber(_) | BezierSplitFragment2::Polynomial(_) => Some(
            Classification::Decided(retained_topology_endpoint_data(arrangement_fragment)),
        ),
    }
}

/// Evaluate positions and first derivatives at both scalar range endpoints. Reverse order and
/// negate velocities for backward traversal. Higher derivatives are absent.
fn analytic_parallel_endpoint_data(
    fragment: &crate::BezierParallelFragment2,
    policy: &CurveContext,
) -> Classification<EndpointData> {
    let Some((source_start, source_end)) = fragment.range().scalar_endpoints() else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let source_start_point = decided!(arrangement_projection(
        fragment
            .parallel()
            .point_at_with_policy(source_start, policy),
        UncertaintyReason::Unsupported
    ));
    let source_end_point = decided!(arrangement_projection(
        fragment.parallel().point_at_with_policy(source_end, policy),
        UncertaintyReason::Unsupported
    ));
    let source_start_tangent = decided!(arrangement_projection(
        fragment
            .parallel()
            .derivative_at_with_policy(source_start, policy),
        UncertaintyReason::Unsupported
    ));
    let source_start_tangent = TangentVector {
        dx: source_start_tangent.dx().clone(),
        dy: source_start_tangent.dy().clone(),
    };
    let source_end_tangent = decided!(arrangement_projection(
        fragment
            .parallel()
            .derivative_at_with_policy(source_end, policy),
        UncertaintyReason::Unsupported
    ));
    let source_end_tangent = TangentVector {
        dx: source_end_tangent.dx().clone(),
        dy: source_end_tangent.dy().clone(),
    };
    let (start, end, start_tangent, end_tangent) = if fragment.is_reversed() {
        (
            source_end_point,
            source_start_point,
            TangentVector {
                dx: -source_end_tangent.dx,
                dy: -source_end_tangent.dy,
            },
            TangentVector {
                dx: -source_start_tangent.dx,
                dy: -source_start_tangent.dy,
            },
        )
    } else {
        (
            source_start_point,
            source_end_point,
            source_start_tangent,
            source_end_tangent,
        )
    };
    Classification::Decided(EndpointData {
        start,
        end,
        start_tangent,
        end_tangent,
        start_second_derivative: None,
        start_third_derivative: None,
    })
}

/// Prepare one end from its image or exact source parameter. A labelled lazy image keeps
/// its point available for coordinate comparisons and its derivative source for branch ordering.
fn retained_endpoint_side_data(
    parameter: &BezierParameter2,
    image: Option<&BezierAlgebraicEndpointImage2>,
    source_curve: Option<&BezierSubcurve2>,
    topology_vertex: Option<usize>,
    scope: RetainedEndpointScope,
    policy: &CurveContext,
) -> Classification<Option<RetainedEndpointSideData>> {
    if let Some(image) = image {
        let derivative_source = if scope == RetainedEndpointScope::TangentOrder {
            decided!(retained_algebraic_derivative_source(
                source_curve,
                image.parameter()
            ))
        } else {
            None
        };
        #[cfg(feature = "dispatch-trace")]
        hyperreal::dispatch_trace::record(
            "hypercurve",
            "retained-endpoint-image",
            match (image.is_lazy_first_order(), topology_vertex.is_some()) {
                (true, true) => "lazy-topology-deferred",
                (true, false) => "lazy-unkeyed-resolved",
                (false, true) => "eager-topology-resolved",
                (false, false) => "eager-unkeyed-resolved",
            },
        );
        if topology_vertex.is_some() && image.is_lazy_first_order() && source_curve.is_some() {
            return Classification::Decided(Some(RetainedEndpointSideData {
                point: Some(RetainedEndpointKey::Deferred(image.clone())),
                tangent: None,
                second_derivative: None,
                third_derivative: None,
                derivative_source,
            }));
        }
        let point_image = decided!(arrangement_projection(
            image.point(),
            UncertaintyReason::Boundary
        ));
        let Some((x, y)) = retained_algebraic_coordinate_roots(point_image) else {
            return Classification::Uncertain(UncertaintyReason::Boundary);
        };
        let point = decided!(RetainedEndpointKey::algebraic(x, y));
        if scope == RetainedEndpointScope::Connectivity {
            return Classification::Decided(Some(RetainedEndpointSideData {
                point: Some(point),
                tangent: None,
                second_derivative: None,
                third_derivative: None,
                derivative_source: None,
            }));
        }
        let tangent_image = decided!(arrangement_projection(
            image.tangent(),
            UncertaintyReason::Boundary
        ));
        let tangent = decided!(retained_algebraic_tangent(tangent_image));
        // Retain every available exact derivative image. Ordering requests
        // missing higher derivatives only when their evidence is needed.
        let second_derivative = decided!(optional_algebraic_tangent(image.second_derivative()));
        let third_derivative = decided!(optional_algebraic_tangent(image.third_derivative()));
        return Classification::Decided(Some(RetainedEndpointSideData {
            point: Some(point),
            tangent: Some(tangent),
            second_derivative,
            third_derivative,
            derivative_source,
        }));
    }

    let (BezierParameter2::Exact(parameter), Some(source_curve)) = (parameter, source_curve) else {
        return Classification::Decided(None);
    };
    if scope == RetainedEndpointScope::Connectivity {
        let point = decided!(source_curve.point_at_affine_with_policy(parameter, policy));
        return Classification::Decided(Some(RetainedEndpointSideData {
            point: Some(decided!(RetainedEndpointKey::exact(point))),
            tangent: None,
            second_derivative: None,
            third_derivative: None,
            derivative_source: None,
        }));
    }
    // Work in the source parameter. A restriction from this cut to the unit
    // endpoint would introduce a different speed and require regularity at an
    // unrelated parameter, possibly across a pole.
    let curve = match crate::RationalBezier2::try_from_subcurve(source_curve) {
        Ok(curve) => curve,
        Err(error) => return crate::policy::projection_failure(error),
    };
    let values = decided!(curve.support_derivative_values_at(parameter, 3, policy));
    let vector = |(dx, dy)| TangentVector { dx, dy };
    let [point, tangent, acceleration, jerk] =
        values.try_into().expect("position and three derivatives");
    let tangent = vector(tangent);
    if !tangent.is_nonzero(policy) {
        return Classification::Uncertain(UncertaintyReason::RealSign);
    }
    // Keep authored endpoint coordinates and their shared identity when the cut
    // names one directly. The jet has already certified the local denominator.
    let point = match parameter.exact_rational_ref() {
        Some(t) if t.is_zero() => source_curve.start().clone(),
        Some(t) if t.is_one() => source_curve.end().clone(),
        _ => Point2::new(point.0, point.1),
    };
    Classification::Decided(Some(RetainedEndpointSideData {
        point: Some(decided!(RetainedEndpointKey::exact(point))),
        tangent: Some(decided!(RetainedTangentVector::native(tangent))),
        second_derivative: Some(decided!(RetainedTangentVector::native(vector(
            acceleration
        )))),
        third_derivative: Some(decided!(RetainedTangentVector::native(vector(jerk)))),
        derivative_source: None,
    }))
}

/// Unpack position, velocity, acceleration, jerk and deferred source. A missing side supplies
/// five absent components.
fn retained_endpoint_side_parts(
    side: Option<RetainedEndpointSideData>,
) -> (
    Option<RetainedEndpointKey>,
    Option<RetainedTangentVector>,
    Option<RetainedTangentVector>,
    Option<RetainedTangentVector>,
    Option<RetainedAlgebraicDerivativeSource>,
) {
    match side {
        Some(side) => (
            side.point,
            side.tangent,
            side.second_derivative,
            side.third_derivative,
            side.derivative_source,
        ),
        None => (None, None, None, None, None),
    }
}

/// Preserve an absent side. For a present side, reverse odd derivatives
/// before toggling the source orientation. Missing negation evidence leaves
/// the boundary uncertain and a resource refusal stops at that derivative.
fn reverse_retained_endpoint_side_option(
    side: Option<RetainedEndpointSideData>,
    policy: &CurveContext,
) -> Classification<Option<RetainedEndpointSideData>> {
    let Some(mut side) = side else {
        return Classification::Decided(None);
    };
    for slot in [&mut side.tangent, &mut side.third_derivative] {
        if let Some(tangent) = slot.take() {
            *slot = decided!(negate_retained_tangent(tangent, policy));
            if slot.is_none() {
                return Classification::Uncertain(UncertaintyReason::Boundary);
            }
        }
    }
    if let Some(source) = &mut side.derivative_source {
        source.reversed = !source.reversed;
    }
    Classification::Decided(Some(side))
}

/// Pair an available source curve with the selected parameter for later derivative evaluation,
/// initially in forward orientation. A missing source is allowed. A refused
/// source box stops setup, independently of the curve's own clone costs.
fn retained_algebraic_derivative_source(
    source_curve: Option<&BezierSubcurve2>,
    parameter: &crate::BezierAlgebraicParameter2,
) -> Classification<Option<RetainedAlgebraicDerivativeSource>> {
    let Some(source_curve) = source_curve else {
        return Classification::Decided(None);
    };
    Classification::Decided(Some(RetainedAlgebraicDerivativeSource {
        curve: decided!(crate::storage::boxed(source_curve.clone())),
        parameter: parameter.clone(),
        reversed: false,
    }))
}

/// Borrow both coordinate selections when the image supplies independent projections.
fn retained_algebraic_coordinate_roots(
    point: &RationalBezierAlgebraicPointImage2,
) -> Option<(&AlgebraicRootRepresentation, &AlgebraicRootRepresentation)> {
    Some((point.x()?.representation()?, point.y()?.representation()?))
}

/// Keep the exact tangent image with its parameter and available coordinate evidence.
fn retained_algebraic_tangent(
    tangent: &RationalBezierAlgebraicTangentImage2,
) -> Classification<RetainedTangentVector> {
    RetainedTangentVector::algebraic(BezierAlgebraicTangentVector2::from_image(tangent))
}

/// Keep the distinction between a deferred derivative and a missing box.
fn optional_algebraic_tangent(
    tangent: Option<&RationalBezierAlgebraicTangentImage2>,
) -> Classification<Option<RetainedTangentVector>> {
    match tangent {
        Some(image) => retained_algebraic_tangent(image).map(Some),
        None => Classification::Decided(None),
    }
}

/// Reverse native components directly. Preserve the distinction between a
/// missing algebraic representation and refused work during selected negation.
fn negate_retained_tangent(
    tangent: RetainedTangentVector,
    policy: &CurveContext,
) -> Classification<Option<RetainedTangentVector>> {
    match tangent {
        RetainedTangentVector::Native(mut tangent) => {
            let TangentVector { dx, dy } = *tangent;
            *tangent = TangentVector { dx: -dx, dy: -dy };
            decided_after_work(Some(RetainedTangentVector::Native(tangent)))
        }
        RetainedTangentVector::Algebraic(mut tangent) => {
            let Some(reversed) = decided!(tangent.negated(policy)) else {
                return Classification::Decided(None);
            };
            *tangent = reversed;
            decided_after_work(Some(RetainedTangentVector::Algebraic(tangent)))
        }
    }
}

/// Outgoing fragment indices for each end and the corresponding predecessor counts for starts.
type TangentAdjacency = (Vec<Vec<usize>>, Vec<usize>);

/// Match each fragment end to candidate starts and count incoming edges. A self-edge needs
/// matching explicit vertex IDs. Unresolved coordinate equality stops construction.
fn retained_tangent_adjacency(
    endpoints: &[RetainedEndpointData],
    policy: &CurveContext,
) -> Classification<TangentAdjacency> {
    let mut outgoing = decided!(storage::workspace(endpoints.len()));
    outgoing.resize_with(endpoints.len(), Vec::new);
    let mut predecessors = decided!(storage::workspace(endpoints.len()));
    predecessors.resize(endpoints.len(), 0usize);
    let start_index = if endpoints.len() >= EXACT_ENDPOINT_BUCKET_MIN_COUNT {
        Some(decided!(RetainedEndpointStartIndex::new(endpoints)))
    } else {
        None
    };
    for (left_index, left) in endpoints.iter().enumerate() {
        let mut visit = |right_index: usize| {
            if left_index == right_index
                && !matches!(
                    (left.start_topology_vertex, left.end_topology_vertex),
                    (Some(start), Some(end)) if start == end
                )
            {
                return Ok(());
            }
            let right = &endpoints[right_index];
            if retained_endpoints_equal(
                left.end_topology_vertex,
                left.end.as_ref(),
                right.start_topology_vertex,
                right.start.as_ref(),
                policy,
            )? {
                if let Classification::Uncertain(reason) =
                    storage::push(&mut outgoing[left_index], right_index)
                {
                    return Err(reason);
                }
                predecessors[right_index] += 1;
            }
            Ok(())
        };
        let result = match &start_index {
            Some(index) => index.try_for_each_candidate(
                left.end_topology_vertex,
                left.end.as_ref(),
                endpoints.len(),
                &mut visit,
            ),
            None => (0..endpoints.len()).try_for_each(visit),
        };
        if let Err(reason) = result {
            return Classification::Uncertain(reason);
        }
    }
    Classification::Decided((outgoing, predecessors))
}

mod contact_order;
mod successor;

#[cfg(test)]
mod endpoint_jet_tests;

#[cfg(test)]
mod contact_order_tests;

#[cfg(test)]
mod work_tests;

#[cfg(test)]
/// Exercise retained connectivity, derivative demand, topology provenance and traversal order.
mod endpoint_adjacency_tests {
    use super::*;

    #[test]
    /// Request derivatives above polynomial degree at an algebraic parameter and verify exact
    /// zero in both traversals.
    fn polynomial_derivative_sources_retain_exact_zero() {
        let controls = [
            point(0),
            Point2::new(Real::pi(), Real::one()),
            Point2::from_values(1, 3),
            point(4),
        ];
        let curves = [
            (
                BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                )),
                2,
            ),
            (
                BezierSubcurve2::Cubic(crate::CubicBezier2::new(
                    controls[0].clone(),
                    controls[1].clone(),
                    controls[2].clone(),
                    controls[3].clone(),
                )),
                3,
            ),
        ];
        let parameter = sqrt_half_parameter();
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (curve, degree) in &curves {
                for reversed in [false, true] {
                    let source = RetainedAlgebraicDerivativeSource {
                        curve: Box::new(curve.clone()),
                        parameter: parameter.clone(),
                        reversed,
                    };
                    for order in [degree + 1, degree + 5] {
                        let Classification::Decided(Some(RetainedTangentVector::Algebraic(zero))) =
                            retained_algebraic_derivative(None, Some(&source), order, &policy)
                        else {
                            panic!("a degree-certified zero derivative was lost");
                        };
                        let (x, y) = zero
                            .represented_coordinates()
                            .expect("represented polynomial zero");
                        for coordinate in [x, y] {
                            assert!(coordinate.exact_point_witness() == Some(&Real::zero()));
                        }
                    }
                }
            }
        }
    }

    #[test]
    /// Compare equal-curvature jets with distinct cubic coefficients across native and algebraic
    /// representations and changes in source speed.
    fn equal_curvature_graph_jets_ignore_source_acceleration() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for (first_algebraic, second_algebraic) in
                [(false, false), (false, true), (true, false), (true, true)]
            {
                let vector = |algebraic: bool, dx: Real, dy: Real| {
                    if algebraic {
                        RetainedTangentVector::Algebraic(Box::new(
                            BezierAlgebraicTangentVector2::new(
                                AlgebraicRootRepresentation::from_exact_value(&dx).unwrap(),
                                AlgebraicRootRepresentation::from_exact_value(&dy).unwrap(),
                            )
                            .unwrap(),
                        ))
                    } else {
                        RetainedTangentVector::Native(Box::new(TangentVector { dx, dy }))
                    }
                };
                for curvature in [Real::one(), -Real::one(), Real::pi(), -Real::pi()] {
                    for (first_speed, second_speed) in [(1_i32, 2_i32), (2, 1), (2, 3)] {
                        for (first_k, second_k, expected) in [
                            (-1, 1, TurnOrdering::FirstBeforeSecond),
                            (1, -1, TurnOrdering::SecondBeforeFirst),
                            (1, 1, TurnOrdering::SameDirection),
                        ] {
                            let jet = |algebraic: bool, speed: i32, acceleration: i32, k: i32| {
                                let mut data = endpoint(0);
                                // x=s*u+a*u^2, y=c*x^2+k*x^3. The graph is
                                // independent of the positive source speed
                                // and tangential acceleration a. Its common
                                // nonzero curvature fixes the angular half;
                                // the smaller k is encountered first.
                                data.start_tangent =
                                    Some(vector(algebraic, Real::from(speed), Real::zero()));
                                data.start_second_derivative = Some(vector(
                                    algebraic,
                                    Real::from(2 * acceleration),
                                    &curvature * Real::from(2 * speed.pow(2)),
                                ));
                                data.start_third_derivative = Some(vector(
                                    algebraic,
                                    Real::zero(),
                                    &curvature * Real::from(12 * speed * acceleration)
                                        + Real::from(6 * k * speed.pow(3)),
                                ));
                                data
                            };
                            assert_eq!(
                                compare_retained_same_tangent_second_order(
                                    &jet(first_algebraic, first_speed, 1, first_k),
                                    &jet(second_algebraic, second_speed, -1, second_k),
                                    &policy,
                                ),
                                Classification::Decided(expected),
                            );
                        }
                    }
                }
            }
        }
    }

    #[test]
    /// Check the effect of reflecting native branches whose first differing normal derivatives
    /// have the same sign.
    fn native_same_side_derivative_orders_reverse_under_reflection() {
        let vector = |x: i32, y: i32| TangentVector {
            dx: Real::from(x),
            dy: Real::from(y),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for order in [2, 3] {
                for sign in [1, -1] {
                    for swap in [false, true] {
                        let (first_k, second_k) = if swap { (2, 1) } else { (1, 2) };
                        let factor = if order == 2 { 2 } else { 6 };
                        let tangent = vector(1, 0);
                        let first = vector(0, sign * factor * first_k);
                        let second = vector(0, sign * factor * second_k);
                        // At x>0, reflection reverses the order of the
                        // rays (x,k*x^order). These are their exact jets.
                        let comparison = if order == 2 {
                            compare_same_tangent_second_order(
                                &tangent,
                                Some(&first),
                                None,
                                &tangent,
                                Some(&second),
                                None,
                                &policy,
                            )
                        } else {
                            compare_same_tangent_third_order(
                                &tangent,
                                Some(&first),
                                &tangent,
                                Some(&second),
                                &policy,
                            )
                        };
                        assert_eq!(
                            comparison,
                            Classification::Decided(if (sign == 1) != swap {
                                TurnOrdering::FirstBeforeSecond
                            } else {
                                TurnOrdering::SecondBeforeFirst
                            })
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// Vary source speeds while fixing the cubic graphs and verify their third-order traversal
    /// choices.
    fn native_third_order_comparison_is_invariant_under_parameter_speed() {
        let vector = |x: i32, y: i32| TangentVector {
            dx: Real::from(x),
            dy: Real::from(y),
        };
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for first_speed in [1_i32, 2, 3] {
                for second_speed in [1_i32, 2, 3] {
                    // Independent graph oracle: (s*u,k*(s*u)^3) is y=k*x^3.
                    for (first_k, second_k, expected) in [
                        (1, 1, TurnOrdering::SameDirection),
                        (1, 2, TurnOrdering::FirstBeforeSecond),
                        (2, 1, TurnOrdering::SecondBeforeFirst),
                    ] {
                        assert_eq!(
                            compare_same_tangent_third_order(
                                &vector(first_speed, 0),
                                Some(&vector(0, 6 * first_k * first_speed.pow(3))),
                                &vector(second_speed, 0),
                                Some(&vector(0, 6 * second_k * second_speed.pow(3))),
                                &policy,
                            ),
                            Classification::Decided(expected)
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// Compare zero-curvature cubics and two reparameterizations of one parabola. Only the
    /// former pair is ordered by its differing normal jerks.
    fn retained_third_order_fallback_requires_zero_curvature() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for algebraic in [false, true] {
                let vector = |x: i32, y: i32| {
                    if algebraic {
                        RetainedTangentVector::Algebraic(Box::new(
                            BezierAlgebraicTangentVector2::new(
                                AlgebraicRootRepresentation::from_exact_value(&Real::from(x))
                                    .unwrap(),
                                AlgebraicRootRepresentation::from_exact_value(&Real::from(y))
                                    .unwrap(),
                            )
                            .unwrap(),
                        ))
                    } else {
                        RetainedTangentVector::Native(Box::new(TangentVector {
                            dx: Real::from(x),
                            dy: Real::from(y),
                        }))
                    }
                };
                for second_y in [0, 2] {
                    let mut first = endpoint(0);
                    let mut second = endpoint(1);
                    first.start_tangent = Some(vector(1, 0));
                    second.start_tangent = Some(vector(1, 0));
                    first.start_second_derivative = Some(vector(2, second_y));
                    second.start_second_derivative = Some(vector(4, second_y));
                    first.start_third_derivative = Some(vector(0, 12));
                    second.start_third_derivative = Some(vector(0, 24));
                    // For second_y=2 these are the jets of
                    // C_a(u)=(u+a*u^2,(u+a*u^2)^2), a=1,2: one parabola.
                    // Their unequal third derivatives must not order them.
                    // With second_y=0, the normal cubic coefficients are 2
                    // and 4, so the zero-curvature fallback must still order.
                    assert_eq!(
                        compare_retained_same_tangent_second_order(&first, &second, &policy),
                        Classification::Decided(if second_y == 0 {
                            TurnOrdering::FirstBeforeSecond
                        } else {
                            TurnOrdering::SameDirection
                        })
                    );
                }
            }
        }
    }

    #[test]
    /// Verify that negating a represented π yields a witnessed negative π.
    fn represented_tangent_negation_accepts_an_exact_real_result() {
        let value = AlgebraicRootRepresentation::from_exact_value(&Real::pi()).unwrap();
        let negated = crate::test_support::decided(
            crate::bezier_tangent_order::negate_algebraic_root(&value, &CurveContext::STRICT),
        )
        .expect("exact Real negation remains represented");

        assert_eq!(negated.exact_point_witness(), Some(&-Real::pi()));
    }

    /// Build an integer point on the x-axis for endpoint adjacency fixtures.
    fn point(x: i32) -> Point2 {
        Point2::new(Real::from(x), Real::zero())
    }

    /// Construct a fragment record with unique rational endpoints and no vertex IDs or
    /// derivatives.
    fn endpoint(index: i32) -> RetainedEndpointData {
        RetainedEndpointData {
            start: Some(RetainedEndpointKey::Exact(Box::new(point(
                1_000 + index * 3,
            )))),
            end: Some(RetainedEndpointKey::Exact(Box::new(point(
                1_001 + index * 3,
            )))),
            start_topology_vertex: None,
            end_topology_vertex: None,
            start_tangent: None,
            end_tangent: None,
            start_second_derivative: None,
            start_third_derivative: None,
            start_derivative_source: None,
            end_derivative_source: None,
        }
    }

    /// Isolate the positive root of 2t²−1 between 2/3 and 3/4 under strict policy.
    fn sqrt_half_parameter() -> crate::BezierAlgebraicParameter2 {
        let polynomial = match crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
            vec![Real::from(-1), Real::zero(), Real::from(2)],
            &CurveContext::STRICT,
        )
        .expect("valid parameter polynomial")
        {
            Classification::Decided(polynomial) => polynomial,
            Classification::Uncertain(reason) => {
                panic!("parameter polynomial unexpectedly uncertain: {reason:?}")
            }
        };
        let interval = match crate::BezierParameterInterval::try_new_with_policy(
            Real::from(Rational::fraction(2, 3).expect("nonzero denominator")),
            Real::from(Rational::fraction(3, 4).expect("nonzero denominator")),
            &CurveContext::STRICT,
        )
        .expect("valid parameter interval")
        {
            Classification::Decided(interval) => interval,
            Classification::Uncertain(reason) => {
                panic!("parameter interval unexpectedly uncertain: {reason:?}")
            }
        };
        match crate::BezierAlgebraicParameter2::try_isolate_with_policy(
            polynomial,
            interval,
            &CurveContext::STRICT,
        )
        .expect("isolated parameter")
        {
            Classification::Decided(parameter) => parameter,
            Classification::Uncertain(reason) => {
                panic!("parameter isolation unexpectedly uncertain: {reason:?}")
            }
        }
    }

    #[test]
    /// Exercise endpoint setup when optional algebraic derivative images lack independent
    /// coordinate projections.
    fn optional_unprojected_derivatives_do_not_block_endpoint_setup() {
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let polynomial = crate::tests::decided(
                crate::BezierParameterPolynomial::try_new_power_basis_with_policy(
                    vec![-Real::pi(), Real::zero(), Real::zero(), Real::from(4)],
                    &policy,
                )
                .unwrap(),
            );
            let interval = crate::tests::decided(
                crate::BezierParameterInterval::try_new_with_policy(
                    Real::zero(),
                    Real::one(),
                    &policy,
                )
                .unwrap(),
            );
            let parameter = crate::tests::decided(
                crate::BezierAlgebraicParameter2::try_isolate_with_policy(
                    polynomial, interval, &policy,
                )
                .unwrap(),
            );
            // x=(4t^3-pi)^2/(1+t),y=0. At the selected root, point and
            // tangent are zero, while x''=72*pi*t/(1+t) retains its source
            // expression. Its optional projection must not block the available
            // point/tangent evidence.
            let controls = (0..=6)
                .map(|i| {
                    let cubic = if i < 3 { 0 } else { i * (i - 1) * (i - 2) / 6 };
                    let x = Real::pi() * Real::pi()
                        - (Real::from(8 * cubic) * Real::pi() / Real::from(20)).unwrap()
                        + Real::from(if i == 6 { 16 } else { 0 });
                    crate::HomogeneousControl2::new(
                        x,
                        Real::zero(),
                        Real::one() + (Real::from(i) / Real::from(6)).unwrap(),
                    )
                })
                .collect();
            let curve = crate::tests::decided(
                crate::RationalBezier2::from_homogeneous_controls_with_policy(controls, &policy)
                    .unwrap(),
            );
            let source = BezierSubcurve2::Rational(curve.clone());
            let image = crate::tests::decided(
                BezierAlgebraicEndpointImage2::rational(&curve, &parameter, &policy).unwrap(),
            );
            assert_eq!(
                image.second_derivative().unwrap().status(),
                crate::BezierAlgebraicImageStatus::RetainedRationalExpression
            );
            let Classification::Decided(Some(side)) = retained_endpoint_side_data(
                &BezierParameter2::Algebraic(parameter),
                Some(&image),
                Some(&source),
                None,
                RetainedEndpointScope::TangentOrder,
                &policy,
            ) else {
                panic!("unused higher-derivative projection blocked endpoint evidence");
            };
            assert!(side.point.is_some() && side.tangent.is_some());
            assert!(side.second_derivative.is_some());
            assert!(side.derivative_source.is_some());
        }
    }

    #[test]
    /// Compare derivatives reconstructed from retained polynomial sources with their eager
    /// endpoint images.
    fn lazy_polynomial_endpoint_derivatives_match_eager_images() {
        let policy = CurveContext::STRICT;
        let parameter = sqrt_half_parameter();
        let curve = crate::CubicBezier2::new(
            point(0),
            Point2::new(Real::from(1), Real::from(2)),
            Point2::new(Real::from(3), Real::from(-1)),
            point(4),
        );
        let lazy = crate::test_support::decided(
            BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                &BezierSubcurve2::Cubic(curve.clone()),
                &parameter,
                &policy,
            ),
        );
        let eager = crate::tests::decided(
            BezierAlgebraicEndpointImage2::cubic(&curve, &parameter, &policy).unwrap(),
        );

        assert!(lazy.is_lazy_first_order());
        assert!(lazy.second_derivative().is_none());
        assert!(lazy.third_derivative().is_none());
        assert_eq!(lazy.point(), eager.point());
        assert_eq!(lazy.tangent(), eager.tangent());

        let source = crate::tests::decided(retained_algebraic_derivative_source(
            Some(&BezierSubcurve2::Cubic(curve)),
            &parameter,
        ))
        .expect("cubic derivative source");
        for (order, expected) in [
            (1, Some(crate::tests::decided(eager.tangent().unwrap()))),
            (2, eager.second_derivative()),
            (3, eager.third_derivative()),
        ] {
            let Classification::Decided(Some(actual)) =
                retained_algebraic_derivative(None, Some(&source), order, &policy)
            else {
                panic!("lazy derivative {order} should construct exactly");
            };
            let expected = crate::tests::decided(optional_algebraic_tangent(expected));
            assert_eq!(
                Some(retained_tangent_as_algebraic(&actual).unwrap()),
                expected
                    .as_ref()
                    .map(retained_tangent_as_algebraic)
                    .transpose()
                    .unwrap()
            );
        }
    }

    /// A stored point witness and an identical copy of a malformed selection
    /// must both leave coordinate-based endpoint connectivity unresolved.
    #[test]
    fn endpoint_equality_replays_structural_and_witness_evidence() {
        let root = |n: i32| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap();
        let mut stale = root(2);
        stale.interval.exact_root = Some(Real::zero());
        let key = RetainedEndpointKey::Algebraic {
            x: Box::new(stale),
            y: Box::new(root(0)),
        };
        let origin = RetainedEndpointKey::Exact(Box::new(point(0)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for other in [key.clone(), origin.clone()] {
                assert_eq!(
                    retained_endpoints_equal(None, Some(&key), None, Some(&other), &policy),
                    Err(UncertaintyReason::RealSign)
                );
            }
        }
    }

    /// A represented end at (1/2,0) precedes a start at the origin in
    /// storage order only. After refusal, retry with that start and
    /// then with an independently selected exact half.
    #[test]
    fn root_order_adjacency_refusal() {
        let mut endpoints = [endpoint(0), endpoint(1)];
        endpoints[0].end = Some(RetainedEndpointKey::Algebraic {
            x: Box::new(crate::test_support::repeated_half_root()),
            y: Box::new(AlgebraicRootRepresentation::from_exact_value(&Real::zero()).unwrap()),
        });
        for x in [Real::zero(), crate::test_support::ratio(1, 2)] {
            endpoints[1].start = Some(RetainedEndpointKey::Exact(Box::new(Point2::new(
                x.clone(),
                Real::zero(),
            ))));
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let graph = || retained_tangent_adjacency(&endpoints, &policy);
                if x == Real::zero() {
                    assert_eq!(
                        crate::bezier_offset::refuse_comparison_row(graph),
                        Classification::Uncertain(UncertaintyReason::StorageUnavailable)
                    );
                }
                crate::test_support::after_denial(|| {
                    assert_eq!(
                        graph(),
                        Classification::Uncertain(UncertaintyReason::BudgetExhausted)
                    )
                });
                let (edges, counts) = crate::test_support::decided(graph());
                let joined = x != Real::zero();
                assert_eq!(edges, [if joined { vec![1] } else { vec![] }, vec![]]);
                assert_eq!(counts, [0, usize::from(joined)]);
            }
        }
    }

    /// Growing past the rational-key index threshold must preserve an edge from
    /// an algebraic endpoint with a topology ID to a matching unlabelled start.
    #[test]
    fn unkeyed_vertex_keeps_coordinate_only_successors_at_index_threshold() {
        let root = |n: i32| AlgebraicRootRepresentation::from_exact_value(&Real::from(n)).unwrap();
        for count in [
            EXACT_ENDPOINT_BUCKET_MIN_COUNT - 1,
            EXACT_ENDPOINT_BUCKET_MIN_COUNT,
        ] {
            let mut endpoints: Vec<_> = (0..count as i32).map(endpoint).collect();
            endpoints[0].end_topology_vertex = Some(7);
            endpoints[0].end = Some(RetainedEndpointKey::Algebraic {
                x: Box::new(root(10)),
                y: Box::new(root(0)),
            });
            endpoints[1].start_topology_vertex = Some(7);
            endpoints[2].start = Some(RetainedEndpointKey::Exact(Box::new(point(10))));
            endpoints[3].start_topology_vertex = Some(8);
            endpoints[3].start = endpoints[2].start.clone();
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let Classification::Decided((outgoing, predecessors)) =
                    retained_tangent_adjacency(&endpoints, &policy)
                else {
                    panic!("both endpoint relations are decidable");
                };
                assert_eq!(outgoing[0], [1, 2]);
                assert_eq!(predecessors[1..4], [1, 1, 0]);
            }
        }
    }

    /// A partially labelled chain with an irrational join must traverse the
    /// same first two fragments on both sides of the indexing threshold.
    #[test]
    fn indexed_traversal_keeps_a_nonrational_join() {
        let join = Point2::new(Real::from(2).sqrt().unwrap(), Real::zero());
        let fragment = |i, start: Point2, end: Point2| {
            BezierArrangementFragment2::new(
                i,
                0,
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                        start.clone(),
                        start,
                        end,
                    )),
                },
            )
        };
        for count in [
            EXACT_ENDPOINT_BUCKET_MIN_COUNT - 1,
            EXACT_ENDPOINT_BUCKET_MIN_COUNT,
        ] {
            let mut fragments = vec![
                fragment(0, point(0), join.clone()).with_topology_vertices(None, Some(7)),
                fragment(1, join.clone(), point(3)),
            ];
            for i in 2..count {
                fragments.push(fragment(i, point(i as i32 * 3), point(i as i32 * 3 + 1)));
            }
            let graph = BezierArrangementGraph2::from_certified_fragments(fragments);
            for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
                let Classification::Decided(traversal) =
                    graph.traverse_retained_with_certified_successors(&[Some(1)], &policy)
                else {
                    panic!("the shared radical endpoint must connect");
                };
                assert_eq!(traversal.chains().len(), count - 1);
                assert_eq!(traversal.chains()[0].fragment_indices(), &[0, 1]);
                assert!(!traversal.chains()[0].is_closed());
            }
        }
    }

    /// Without paired vertex IDs a missing end or start cannot rule out an edge,
    /// on either side of the indexing threshold.
    #[test]
    fn missing_position_leaves_mixed_adjacency_unresolved() {
        for count in [2, EXACT_ENDPOINT_BUCKET_MIN_COUNT] {
            for vertex in [None, Some(7)] {
                let mut endpoints = (0..count as i32).map(endpoint).collect::<Vec<_>>();
                endpoints[0].end = None;
                endpoints[0].end_topology_vertex = vertex;
                assert_eq!(
                    retained_tangent_adjacency(&endpoints, &CurveContext::STRICT),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
                let mut endpoints = (0..count as i32).map(endpoint).collect::<Vec<_>>();
                endpoints[1].start = None;
                endpoints[1].start_topology_vertex = vertex;
                assert_eq!(
                    retained_tangent_adjacency(&endpoints, &CurveContext::STRICT),
                    Classification::Uncertain(UncertaintyReason::Boundary)
                );
            }
        }
    }

    /// A pole supplies no affine coordinate. Paired IDs can decide connectivity
    /// without requesting it, while mixed-ID comparison must propagate the blocker.
    #[test]
    fn deferred_point_at_a_pole_only_blocks_coordinate_comparisons() {
        let source = BezierSubcurve2::RationalQuadratic(
            crate::RationalQuadraticBezier2::try_new(
                point(0),
                point(1),
                point(2),
                Real::one(),
                Real::one(),
                -Real::one(),
            )
            .unwrap(),
        );
        // The Bernstein denominator is 1−2t².
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            let pole = RetainedEndpointKey::Deferred(crate::test_support::decided(
                BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                    &source,
                    &sqrt_half_parameter(),
                    &policy,
                ),
            ));
            let native = RetainedEndpointKey::Exact(Box::new(point(0)));
            for (a, b) in [(&pole, &native), (&native, &pole)] {
                assert_eq!(
                    retained_endpoints_equal(Some(1), Some(a), Some(1), Some(b), &policy),
                    Ok(true)
                );
                assert_eq!(
                    retained_endpoints_equal(Some(1), Some(a), Some(2), Some(b), &policy),
                    Ok(false)
                );
                assert_eq!(
                    retained_endpoints_equal(Some(1), Some(a), None, Some(b), &policy),
                    Err(UncertaintyReason::Boundary)
                );
            }
        }
    }

    /// The selected root of 2t²−1 maps to x=1 on the retained quadratic.
    /// Its labelled lazy endpoint meets an unlabelled native span in either
    /// orientation, with and without the start index or supplied successors.
    #[test]
    fn mixed_vertex_traversal_resolves_a_lazy_join() {
        let parameter = sqrt_half_parameter();
        let source =
            BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(point(0), point(0), point(2)));
        for policy in [CurveContext::STRICT, CurveContext::APPROXIMATE_512] {
            for reversed in [false, true] {
                for count in [2, EXACT_ENDPOINT_BUCKET_MIN_COUNT] {
                    let image = crate::test_support::decided(
                        BezierAlgebraicEndpointImage2::from_source_curve_first_order(
                            &source, &parameter, &policy,
                        ),
                    );
                    let retained = BezierArrangementFragment2::new(
                        0,
                        0,
                        BezierSplitFragment2::RetainedBezier {
                            reversed,
                            start: BezierParameter2::Exact(Real::from(
                                Rational::fraction(1, 2).unwrap(),
                            )),
                            end: BezierParameter2::Algebraic(parameter.clone()),
                            source_curve: source.clone(),
                            start_image: None,
                            end_image: Some(image),
                        },
                    )
                    .with_topology_vertices(reversed.then_some(7), (!reversed).then_some(7));
                    let native = |i, start, end| {
                        BezierArrangementFragment2::new(
                            i,
                            0,
                            BezierSplitFragment2::Materialized {
                                start: BezierParameter2::Exact(Real::zero()),
                                end: BezierParameter2::Exact(Real::one()),
                                curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                                    point(start),
                                    point((start + end) / 2),
                                    point(end),
                                )),
                            },
                        )
                    };
                    let adjacent = if reversed {
                        native(1, 3, 1)
                    } else {
                        native(1, 1, 3)
                    };
                    let mut fragments = vec![retained, adjacent];
                    for i in 2..count {
                        fragments.push(native(i, 4 * i as i32, 4 * i as i32 + 2));
                    }
                    let graph = BezierArrangementGraph2::from_certified_fragments(fragments);
                    for successors in [&[None][..], &[]] {
                        let traversal = crate::tests::decided(
                            graph.traverse_retained_with_certified_successors(successors, &policy),
                        );
                        assert_eq!(traversal.chains().len(), count - 1);
                        let expected = if reversed { [1, 0] } else { [0, 1] };
                        assert!(
                            traversal
                                .chains()
                                .iter()
                                .any(|chain| chain.fragment_indices() == expected
                                    && !chain.is_closed())
                        );
                    }
                }
            }
        }
    }

    #[test]
    /// Check both vertex-ID matching and coordinate-only fallback for rational-key buckets.
    fn retained_index_combines_topology_vertices_and_exact_coordinate_fallback() {
        let mut endpoints = (0..16).map(endpoint).collect::<Vec<_>>();
        endpoints[0].end = Some(RetainedEndpointKey::Exact(Box::new(point(10))));
        endpoints[0].end_topology_vertex = Some(7);
        endpoints[1].start = Some(RetainedEndpointKey::Exact(Box::new(point(999))));
        endpoints[1].start_topology_vertex = Some(7);
        endpoints[2].start = Some(RetainedEndpointKey::Exact(Box::new(point(10))));
        endpoints[3].end = Some(RetainedEndpointKey::Exact(Box::new(point(20))));
        endpoints[4].start = Some(RetainedEndpointKey::Exact(Box::new(point(20))));
        endpoints[4].start_topology_vertex = Some(9);

        let Classification::Decided((outgoing, predecessors)) =
            retained_tangent_adjacency(&endpoints, &CurveContext::STRICT)
        else {
            panic!("indexed retained adjacency should remain exact");
        };
        assert_eq!(outgoing[0], [1, 2]);
        assert_eq!(outgoing[3], [4]);
        assert_eq!(predecessors[1], 1);
        assert_eq!(predecessors[2], 1);
        assert_eq!(predecessors[4], 1);
    }

    #[test]
    /// Check that a branch uncovered by supplied successors obtains the tangent data needed to
    /// resolve it.
    fn partial_successor_evidence_rebuilds_higher_order_tangents() {
        let point2 = |x, y| Point2::new(Real::from(x), Real::from(y));
        let fragment = |source_curve_index, curve| {
            BezierArrangementFragment2::new(
                source_curve_index,
                0,
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(curve),
                },
            )
        };
        let graph = BezierArrangementGraph2::from_certified_fragments(vec![
            fragment(
                0,
                crate::QuadraticBezier2::new(point2(0, 0), point2(1, 0), point2(2, 0)),
            ),
            fragment(
                1,
                crate::QuadraticBezier2::new(point2(2, 0), point2(3, 1), point2(4, 0)),
            ),
            fragment(
                2,
                crate::QuadraticBezier2::new(point2(2, 0), point2(4, 2), point2(5, 0)),
            ),
        ]);
        let policy = CurveContext::STRICT;

        assert_eq!(
            graph.traverse_retained_with_certified_successors(&[None], &policy),
            graph.traverse_retained_with_tangent_order(&policy)
        );
    }

    #[test]
    /// Traverse a certified branch-free connection without requiring unused stationary tangent
    /// data.
    fn certified_branch_free_traversal_defers_unused_zero_tangent() {
        let point2 = |x, y| Point2::new(Real::from(x), Real::from(y));
        let start = point2(0, 0);
        let graph = BezierArrangementGraph2::from_certified_fragments(vec![
            BezierArrangementFragment2::new(
                0,
                0,
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                        start.clone(),
                        start,
                        point2(2, 0),
                    )),
                },
            ),
        ]);
        let policy = CurveContext::STRICT;

        assert!(matches!(
            graph.traverse_retained_with_tangent_order(&policy),
            Classification::Uncertain(UncertaintyReason::RealSign)
        ));
        assert!(matches!(
            graph.traverse_retained_with_certified_successors(&[None], &policy),
            Classification::Decided(_)
        ));
    }

    #[test]
    /// Follow a labelled connection with supplied successor evidence even when the authored
    /// coordinates differ.
    fn complete_topology_traversal_defers_unused_endpoint_coordinates() {
        let point2 = |x, y| Point2::new(Real::from(x), Real::from(y));
        let fragment = |source_curve_index: usize,
                        start_vertex: usize,
                        end_vertex: usize,
                        start: Point2,
                        end: Point2| {
            BezierArrangementFragment2::new(
                source_curve_index,
                0,
                BezierSplitFragment2::Materialized {
                    start: BezierParameter2::Exact(Real::zero()),
                    end: BezierParameter2::Exact(Real::one()),
                    curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                        start.clone(),
                        start,
                        end,
                    )),
                },
            )
            .with_topology_vertices(Some(start_vertex), Some(end_vertex))
        };
        let first = fragment(0, 0, 1, point2(0, 0), point2(1, 0));
        let second = fragment(1, 1, 2, point2(100, 0), point2(101, 0));
        let policy = CurveContext::STRICT;
        let first_endpoints = retained_topology_endpoint_data(&first);

        assert!(first_endpoints.start.is_none());
        assert!(first_endpoints.end.is_none());

        let graph = BezierArrangementGraph2::from_certified_fragments(vec![first, second]);
        let Classification::Decided(traversal) =
            graph.traverse_retained_with_certified_successors(&[Some(1), None], &policy)
        else {
            panic!("certified topology-only traversal should be decided");
        };
        assert_eq!(traversal.chains()[0].fragment_indices(), [0, 1]);
    }

    #[test]
    /// Check a one-fragment closed walk when both endpoint IDs and the certified self-successor
    /// agree.
    fn certified_topology_can_close_one_fragment_at_a_self_contact() {
        let point2 = |x, y| Point2::new(Real::from(x), Real::from(y));
        let fragment = BezierArrangementFragment2::new(
            0,
            0,
            BezierSplitFragment2::Materialized {
                start: BezierParameter2::Exact(Real::zero()),
                end: BezierParameter2::Exact(Real::one()),
                curve: BezierSubcurve2::Quadratic(crate::QuadraticBezier2::new(
                    point2(0, 0),
                    point2(1, 1),
                    point2(2, 0),
                )),
            },
        )
        .with_topology_vertices(Some(7), Some(7));
        let graph = BezierArrangementGraph2::from_certified_fragments(vec![fragment]);
        let Classification::Decided(traversal) =
            graph.traverse_retained_with_certified_successors(&[Some(0)], &CurveContext::STRICT)
        else {
            panic!("certified one-fragment self-contact face should close");
        };
        assert_eq!(traversal.chains().len(), 1);
        assert_eq!(traversal.chains()[0].fragment_indices(), [0]);
        assert!(traversal.chains()[0].is_closed());
    }
}

/// Mark visited fragments and follow successors until returning to the start or reaching an end.
/// At a dead end compare the final and initial positions for closure. Re-entering a used
/// non-start fragment leaves the boundary unresolved.
fn follow_retained_tangent_ordered_chain(
    start: usize,
    outgoing: &[Vec<usize>],
    endpoints: &[RetainedEndpointData],
    fragments: &[BezierArrangementFragment2],
    certified_successors: &[Option<usize>],
    filled_left_faces: bool,
    used: &mut [bool],
    policy: &CurveContext,
) -> Classification<BezierArrangementChain2> {
    let first_start = endpoints[start].start.clone();
    let first_start_topology_vertex = endpoints[start].start_topology_vertex;
    let mut current = start;
    let mut indices = Vec::new();

    loop {
        if used[current] {
            break;
        }
        decided!(storage::push(&mut indices, current));
        used[current] = true;

        let next = decided!(successor::choose(
            current,
            &outgoing[current],
            endpoints,
            fragments,
            certified_successors.get(current).copied().flatten(),
            filled_left_faces,
            policy,
        ));
        let Some(next) = next else {
            let closed = match retained_endpoints_equal(
                endpoints[current].end_topology_vertex,
                endpoints[current].end.as_ref(),
                first_start_topology_vertex,
                first_start.as_ref(),
                policy,
            ) {
                Ok(value) => value,
                Err(reason) => return Classification::Uncertain(reason),
            };
            return decided_arrangement_chain(indices, closed);
        };

        current = next;
        if current == start {
            return decided_arrangement_chain(indices, true);
        }
    }

    Classification::Uncertain(UncertaintyReason::Boundary)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
/// Relative traversal choice obtained from a local comparison.
enum TurnOrdering {
    /// Prefer the first outgoing fragment under the chosen traversal convention.
    FirstBeforeSecond,
    /// Prefer the second outgoing fragment under that convention.
    SecondBeforeFirst,
    /// The current derivative comparison leaves the candidates tied.
    SameDirection,
}

/// Exchange first and second preference, preserving ties and uncertainty.
fn reverse_turn_ordering(ordering: Classification<TurnOrdering>) -> Classification<TurnOrdering> {
    ordering.map(|ordering| match ordering {
        TurnOrdering::FirstBeforeSecond => TurnOrdering::SecondBeforeFirst,
        TurnOrdering::SecondBeforeFirst => TurnOrdering::FirstBeforeSecond,
        TurnOrdering::SameDirection => TurnOrdering::SameDirection,
    })
}

/// Partition both rays at the base and its opposite. Within one half use the reversed
/// determinant order for a face with material on the left.
fn compare_filled_left_face_turn_from_base(
    base: &TangentVector,
    first: &TangentVector,
    second: &TangentVector,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_half = match turn_half(base, first, policy) {
        Some(half) => half,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    let second_half = match turn_half(base, second, policy) {
        Some(half) => half,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    if first_half != second_half {
        return Classification::Decided(if first_half < second_half {
            TurnOrdering::FirstBeforeSecond
        } else {
            TurnOrdering::SecondBeforeFirst
        });
    }
    match real_sign(&cross_vectors(first, second), policy) {
        Some(RealSign::Positive) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        Some(RealSign::Negative) => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        Some(RealSign::Zero) => Classification::Decided(TurnOrdering::SameDirection),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Order native tangents by base-relative half-turn, then by the sign of the candidate
/// determinant within that half.
fn compare_turn_from_base(
    base: &TangentVector,
    first: &TangentVector,
    second: &TangentVector,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_half = match turn_half(base, first, policy) {
        Some(half) => half,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    let second_half = match turn_half(base, second, policy) {
        Some(half) => half,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    if first_half != second_half {
        return Classification::Decided(if first_half < second_half {
            TurnOrdering::FirstBeforeSecond
        } else {
            TurnOrdering::SecondBeforeFirst
        });
    }

    match real_sign(&cross_vectors(first, second), policy) {
        Some(RealSign::Positive) => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        Some(RealSign::Negative) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        Some(RealSign::Zero) => Classification::Decided(TurnOrdering::SameDirection),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Use native angular predicates for three native vectors. Embed mixed vectors in the
/// represented comparison and translate its status into a traversal decision.
fn compare_retained_turn_from_base(
    base: &RetainedTangentVector,
    first: &RetainedTangentVector,
    second: &RetainedTangentVector,
    filled_left_faces: bool,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    decided!(decided_after_work(()));
    classification_after_work(match (base, first, second) {
        (
            RetainedTangentVector::Native(base),
            RetainedTangentVector::Native(first),
            RetainedTangentVector::Native(second),
        ) => {
            if filled_left_faces {
                compare_filled_left_face_turn_from_base(base, first, second, policy)
            } else {
                compare_turn_from_base(base, first, second, policy)
            }
        }
        _ => {
            let base = decided!(Classification::from(retained_tangent_as_algebraic(base)));
            let first = decided!(Classification::from(retained_tangent_as_algebraic(first)));
            let second = decided!(Classification::from(retained_tangent_as_algebraic(second)));
            let comparison = if filled_left_faces {
                compare_algebraic_tangent_filled_left_face_sign_only(&base, &first, &second, policy)
            } else {
                compare_algebraic_tangent_turn_from_base_sign_only(&base, &first, &second, policy)
            };
            match comparison {
                Classification::Decided(evidence) => match evidence.status {
                    BezierAlgebraicTangentOrderStatus::Ordered => match evidence.ordering {
                        Some(BezierTangentTurnOrdering2::FirstBeforeSecond) => {
                            Classification::Decided(TurnOrdering::FirstBeforeSecond)
                        }
                        Some(BezierTangentTurnOrdering2::SecondBeforeFirst) => {
                            Classification::Decided(TurnOrdering::SecondBeforeFirst)
                        }
                        None => Classification::Uncertain(UncertaintyReason::Boundary),
                    },
                    BezierAlgebraicTangentOrderStatus::SameDirection => {
                        Classification::Decided(TurnOrdering::SameDirection)
                    }
                    BezierAlgebraicTangentOrderStatus::ZeroTangent
                    | BezierAlgebraicTangentOrderStatus::SignUndecided => {
                        Classification::Uncertain(UncertaintyReason::RealSign)
                    }
                    BezierAlgebraicTangentOrderStatus::ArithmeticFailed => {
                        Classification::Uncertain(UncertaintyReason::Unsupported)
                    }
                },
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        }
    })
}

/// Borrow a retained algebraic derivative or wrap the two native scalar components as witnessed
/// roots. Either component equation or the shared pair can be refused.
/// Return the storage reason before comparing any directions.
fn retained_tangent_as_algebraic(
    tangent: &RetainedTangentVector,
) -> Result<Cow<'_, BezierAlgebraicTangentVector2>, UncertaintyReason> {
    Ok(match tangent {
        RetainedTangentVector::Native(tangent) => Cow::Owned(BezierAlgebraicTangentVector2::new(
            AlgebraicRootRepresentation::from_exact_value(&tangent.dx)?,
            AlgebraicRootRepresentation::from_exact_value(&tangent.dy)?,
        )?),
        RetainedTangentVector::Algebraic(tangent) => Cow::Borrowed(tangent.as_ref()),
    })
}

/// Compare local curvature after a first-order tie. On the algebraic path, equal signed
/// curvatures can require the third derivatives from both sources.
fn compare_retained_same_tangent_second_order(
    first: &RetainedEndpointData,
    second: &RetainedEndpointData,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_tangent = match retained_algebraic_derivative(
        first.start_tangent.as_ref(),
        first.start_derivative_source.as_ref(),
        1,
        policy,
    ) {
        Classification::Decided(Some(tangent)) => tangent,
        Classification::Decided(None) => {
            return Classification::Decided(TurnOrdering::SameDirection);
        }
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    };
    let second_tangent = match retained_algebraic_derivative(
        second.start_tangent.as_ref(),
        second.start_derivative_source.as_ref(),
        1,
        policy,
    ) {
        Classification::Decided(Some(tangent)) => tangent,
        Classification::Decided(None) => {
            return Classification::Decided(TurnOrdering::SameDirection);
        }
        Classification::Uncertain(reason) => return Classification::Uncertain(reason),
    };
    match (&first_tangent, &second_tangent) {
        (
            RetainedTangentVector::Native(first_tangent),
            RetainedTangentVector::Native(second_tangent),
        ) => compare_same_tangent_second_order(
            first_tangent,
            retained_native_vector(first.start_second_derivative.as_ref()),
            retained_native_vector(first.start_third_derivative.as_ref()),
            second_tangent,
            retained_native_vector(second.start_second_derivative.as_ref()),
            retained_native_vector(second.start_third_derivative.as_ref()),
            policy,
        ),
        _ => {
            // Both exact carriers use the same comparison authority. Borrow
            // represented roots and promote only native coordinate values.
            let first_tangent = decided!(Classification::from(retained_tangent_as_algebraic(
                &first_tangent
            )));
            let second_tangent = decided!(Classification::from(retained_tangent_as_algebraic(
                &second_tangent
            )));
            let first_second_derivative =
                decided!(retained_algebraic_higher_derivative(first, 2, policy));
            let second_second_derivative =
                decided!(retained_algebraic_higher_derivative(second, 2, policy));
            match (
                decided!(Classification::from(
                    first_second_derivative
                        .as_ref()
                        .map(retained_tangent_as_algebraic)
                        .transpose()
                )),
                decided!(Classification::from(
                    second_second_derivative
                        .as_ref()
                        .map(retained_tangent_as_algebraic)
                        .transpose()
                )),
            ) {
                (Some(first_second_derivative), Some(second_second_derivative)) => {
                    match compare_algebraic_same_tangent_second_order(
                        &first_tangent,
                        &first_second_derivative,
                        &second_tangent,
                        &second_second_derivative,
                        policy,
                    ) {
                        Classification::Decided(evidence) => {
                            let zero_curvature = evidence
                                .first_side_witness
                                .as_ref()
                                .is_some_and(|witness| witness.sign == Some(Ordering::Equal))
                                && evidence
                                    .second_side_witness
                                    .as_ref()
                                    .is_some_and(|witness| witness.sign == Some(Ordering::Equal));
                            // A same-direction report can also mean an absent
                            // side witness. Request the next order only when
                            // equality of the signed curvatures is certified.
                            if evidence.status
                                == BezierAlgebraicSameTangentOrderStatus::SameDirection
                                && (zero_curvature
                                    || evidence.normalized_difference.as_ref().is_some_and(
                                        |difference| difference.sign == Some(Ordering::Equal),
                                    ))
                            {
                                return compare_retained_algebraic_same_tangent_third_order(
                                    first,
                                    second,
                                    [&first_tangent, &first_second_derivative],
                                    [&second_tangent, &second_second_derivative],
                                    zero_curvature,
                                    policy,
                                );
                            }
                            retained_algebraic_same_tangent_evidence_to_turn(
                                evidence.status,
                                evidence.ordering,
                            )
                        }
                        Classification::Uncertain(reason) => Classification::Uncertain(reason),
                    }
                }
                _ => Classification::Decided(TurnOrdering::SameDirection),
            }
        }
    }
}

/// Request both outgoing jerks. With zero curvature compare their normal departures. With equal
/// nonzero curvature also correct for tangential acceleration.
fn compare_retained_algebraic_same_tangent_third_order(
    first: &RetainedEndpointData,
    second: &RetainedEndpointData,
    first_jet: [&BezierAlgebraicTangentVector2; 2],
    second_jet: [&BezierAlgebraicTangentVector2; 2],
    zero_curvature: bool,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_third_derivative = decided!(retained_algebraic_higher_derivative(first, 3, policy));
    let second_third_derivative = decided!(retained_algebraic_higher_derivative(second, 3, policy));
    match (
        decided!(Classification::from(
            first_third_derivative
                .as_ref()
                .map(retained_tangent_as_algebraic)
                .transpose()
        )),
        decided!(Classification::from(
            second_third_derivative
                .as_ref()
                .map(retained_tangent_as_algebraic)
                .transpose()
        )),
    ) {
        (Some(first_third_derivative), Some(second_third_derivative)) => {
            let comparison = if zero_curvature {
                compare_algebraic_same_tangent_third_order(
                    first_jet[0],
                    &first_third_derivative,
                    second_jet[0],
                    &second_third_derivative,
                    policy,
                )
            } else {
                compare_algebraic_equal_curvature_third_order(
                    [first_jet[0], first_jet[1], &first_third_derivative],
                    [second_jet[0], second_jet[1], &second_third_derivative],
                    policy,
                )
            };
            match comparison {
                Classification::Decided(evidence) => {
                    retained_algebraic_same_tangent_evidence_to_turn(
                        evidence.status,
                        evidence.ordering,
                    )
                }
                Classification::Uncertain(reason) => Classification::Uncertain(reason),
            }
        }
        _ => Classification::Decided(TurnOrdering::SameDirection),
    }
}

/// Select the stored outgoing second or third derivative, or request that order from its
/// retained source.
fn retained_algebraic_higher_derivative(
    endpoint: &RetainedEndpointData,
    order: usize,
    policy: &CurveContext,
) -> Classification<Option<RetainedTangentVector>> {
    let retained = match order {
        2 => &endpoint.start_second_derivative,
        3 => &endpoint.start_third_derivative,
        _ => return Classification::Uncertain(UncertaintyReason::Unsupported),
    };
    retained_algebraic_derivative(
        retained.as_ref(),
        endpoint.start_derivative_source.as_ref(),
        order,
        policy,
    )
}

/// Classify an endpoint projection under its consumer’s geometric fallback.
/// Only a construction error uses that fallback. An uncertain predicate or
/// a work or storage refusal in either channel remains visible to traversal.
fn arrangement_projection<T>(
    result: CurveResult<Classification<T>>,
    fallback: UncertaintyReason,
) -> Classification<T> {
    classification_after_work(match result {
        Ok(value) => value,
        Err(CurveError::StorageUnavailable) => {
            Classification::Uncertain(UncertaintyReason::StorageUnavailable)
        }
        Err(CurveError::UncertainFiniteCurveProjection { reason })
            if reason.is_resource_failure() =>
        {
            Classification::Uncertain(reason)
        }
        Err(_) => Classification::Uncertain(fallback),
    })
}

/// Reuse a stored derivative before evaluating its source at the selected parameter. Positive
/// orders above polynomial degree give zero. Reversal changes the sign at odd orders.
fn retained_algebraic_derivative(
    retained: Option<&RetainedTangentVector>,
    source: Option<&RetainedAlgebraicDerivativeSource>,
    order: usize,
    policy: &CurveContext,
) -> Classification<Option<RetainedTangentVector>> {
    decided!(decided_after_work(()));
    if let Some(vector) = retained {
        let copy = match vector {
            RetainedTangentVector::Native(v) => RetainedTangentVector::native((**v).clone()),
            RetainedTangentVector::Algebraic(v) => RetainedTangentVector::algebraic((**v).clone()),
        };
        return classification_after_work(copy.map(Some));
    }
    let Some(source) = source else {
        return Classification::Decided(None);
    };
    if matches!(
        (source.curve.as_ref(), order),
        (BezierSubcurve2::Quadratic(_), 3..) | (BezierSubcurve2::Cubic(_), 4..)
    ) {
        // These polynomial derivatives are identically zero, including under
        // reversed traversal. Their evidence needs no coordinate projection
        // or selected-parameter arithmetic.
        let zero = decided!(crate::storage::coefficient_storage(
            AlgebraicRootRepresentation::from_exact_value(&Real::zero())
        ));
        let other = decided!(crate::storage::coefficient_storage(
            hypersolve::copy_represented_root(&zero)
        ));
        let pair = decided!(Classification::from(BezierAlgebraicTangentVector2::new(
            other, zero
        )));
        return classification_after_work(RetainedTangentVector::algebraic(pair).map(Some));
    }
    let derivative = match source.curve.as_ref() {
        BezierSubcurve2::Quadratic(curve) => match order {
            1 => curve
                .tangent_at_algebraic_parameter(&source.parameter, policy)
                .map(|image| image.map(Some)),
            2 => curve
                .second_derivative_at_algebraic_parameter(&source.parameter, policy)
                .map(|image| image.map(Some)),
            _ => Ok(Classification::Decided(None)),
        },
        BezierSubcurve2::Cubic(curve) => match order {
            1 => curve
                .tangent_at_algebraic_parameter(&source.parameter, policy)
                .map(|image| image.map(Some)),
            2 => curve
                .second_derivative_at_algebraic_parameter(&source.parameter, policy)
                .map(|image| image.map(Some)),
            3 => curve
                .third_derivative_at_algebraic_parameter(&source.parameter, policy)
                .map(|image| image.map(Some)),
            _ => Ok(Classification::Decided(None)),
        },
        BezierSubcurve2::RationalQuadratic(curve) => curve
            .derivatives_at_algebraic_parameter(&source.parameter, order, policy)
            .map(|derivatives| {
                derivatives.map(|derivatives| derivatives.into_iter().nth(order - 1))
            }),
        BezierSubcurve2::Rational(curve) => curve
            .derivatives_at_algebraic_parameter(&source.parameter, order, policy)
            .map(|derivatives| {
                derivatives.map(|derivatives| derivatives.into_iter().nth(order - 1))
            }),
    };
    let image = decided!(arrangement_projection(
        derivative,
        UncertaintyReason::Unsupported
    ));
    let mut derivative = decided!(optional_algebraic_tangent(image.as_ref()));
    if source.reversed && order % 2 == 1 {
        derivative = match derivative {
            Some(derivative) => match decided!(negate_retained_tangent(derivative, policy)) {
                Some(derivative) => Some(derivative),
                None => return Classification::Uncertain(UncertaintyReason::Unsupported),
            },
            None => None,
        };
    }
    decided_after_work(derivative)
}

/// Translate the higher-order report. A missing order on success yields Boundary, a failed
/// construction yields Unsupported, and zero or unsigned tangents yield RealSign.
fn retained_algebraic_same_tangent_evidence_to_turn(
    status: BezierAlgebraicSameTangentOrderStatus,
    ordering: Option<BezierTangentTurnOrdering2>,
) -> Classification<TurnOrdering> {
    match status {
        BezierAlgebraicSameTangentOrderStatus::Ordered => match ordering {
            Some(BezierTangentTurnOrdering2::FirstBeforeSecond) => {
                Classification::Decided(TurnOrdering::FirstBeforeSecond)
            }
            Some(BezierTangentTurnOrdering2::SecondBeforeFirst) => {
                Classification::Decided(TurnOrdering::SecondBeforeFirst)
            }
            None => Classification::Uncertain(UncertaintyReason::Boundary),
        },
        BezierAlgebraicSameTangentOrderStatus::SameDirection => {
            Classification::Decided(TurnOrdering::SameDirection)
        }
        BezierAlgebraicSameTangentOrderStatus::ZeroTangent
        | BezierAlgebraicSameTangentOrderStatus::SignUndecided => {
            Classification::Uncertain(UncertaintyReason::RealSign)
        }
        BezierAlgebraicSameTangentOrderStatus::ArithmeticFailed => {
            Classification::Uncertain(UncertaintyReason::Unsupported)
        }
    }
}

/// Borrow the native components if this optional derivative has a native representation.
fn retained_native_vector(vector: Option<&RetainedTangentVector>) -> Option<&TangentVector> {
    match vector {
        Some(RetainedTangentVector::Native(vector)) => Some(vector),
        _ => None,
    }
}

/// Compare signed normal accelerations. On the same side compare speed-normalized curvature. A
/// single zero side witness leaves a tie, and equal signed curvatures can require both jerks.
fn compare_same_tangent_second_order(
    first_tangent: &TangentVector,
    first_second_derivative: Option<&TangentVector>,
    first_third_derivative: Option<&TangentVector>,
    second_tangent: &TangentVector,
    second_second_derivative: Option<&TangentVector>,
    second_third_derivative: Option<&TangentVector>,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let Some(first_second_derivative) = first_second_derivative else {
        return Classification::Decided(TurnOrdering::SameDirection);
    };
    let Some(second_second_derivative) = second_second_derivative else {
        return Classification::Decided(TurnOrdering::SameDirection);
    };

    // Same first-order directions need a higher-order local witness.  For
    // polynomial Bezier arcs we compare signed curvature
    // `cross(B'(0), B''(0)) / |B'(0)|^3` exactly by clearing denominators:
    // the sign gives the side of departure and the squared, speed-scaled
    // magnitude orders arcs departing on the same side.  This is the
    // expression underlying standard parametric curvature, used here only as
    // an exact predicate in the exactness model's EGC sense.
    let first_cross = cross_vectors(first_tangent, first_second_derivative);
    let second_cross = cross_vectors(second_tangent, second_second_derivative);
    let first_sign = match real_sign(&first_cross, policy) {
        Some(sign) => sign,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    let second_sign = match real_sign(&second_cross, policy) {
        Some(sign) => sign,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };

    match (first_sign, second_sign) {
        (RealSign::Zero, RealSign::Zero) => compare_same_tangent_third_order(
            first_tangent,
            first_third_derivative,
            second_tangent,
            second_third_derivative,
            policy,
        ),
        (RealSign::Zero, _) | (_, RealSign::Zero) => {
            Classification::Decided(TurnOrdering::SameDirection)
        }
        (RealSign::Positive, RealSign::Negative) => {
            Classification::Decided(TurnOrdering::FirstBeforeSecond)
        }
        (RealSign::Negative, RealSign::Positive) => {
            Classification::Decided(TurnOrdering::SecondBeforeFirst)
        }
        (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
            let ordering = compare_same_side_curvature_magnitude(
                first_tangent,
                &first_cross,
                second_tangent,
                &second_cross,
                policy,
            );
            if ordering == Classification::Decided(TurnOrdering::SameDirection) {
                compare_equal_curvature_third_order(
                    [first_tangent, first_second_derivative],
                    first_third_derivative,
                    [second_tangent, second_second_derivative],
                    second_third_derivative,
                    policy,
                )
            } else if first_sign == RealSign::Negative {
                reverse_turn_ordering(ordering)
            } else {
                ordering
            }
        }
    }
}

/// For equal nonzero curvature, order the signed third graph derivatives by clearing the two
/// positive squared-speed cubes. Missing jerk leaves a tie.
fn compare_equal_curvature_third_order(
    first: [&TangentVector; 2],
    first_jerk: Option<&TangentVector>,
    second: [&TangentVector; 2],
    second_jerk: Option<&TangentVector>,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let (Some(first_jerk), Some(second_jerk)) = (first_jerk, second_jerk) else {
        return Classification::Decided(TurnOrdering::SameDirection);
    };
    let first_speed = speed_squared(first[0]);
    let second_speed = speed_squared(second[0]);
    if real_sign(&first_speed, policy) != Some(RealSign::Positive)
        || real_sign(&second_speed, policy) != Some(RealSign::Positive)
    {
        return Classification::Uncertain(UncertaintyReason::RealSign);
    }
    // The graph third derivative is J/S^3 with S=v.v and
    // J=S*cross(v,j)-3*cross(v,a)*(v.a). Equal nonzero curvature fixes
    // the common angular half, so compare these signed values directly.
    let witness =
        |[tangent, acceleration]: [&TangentVector; 2], jerk: &TangentVector, speed: &Real| {
            speed * cross_vectors(tangent, jerk)
                - Real::from(3)
                    * cross_vectors(tangent, acceleration)
                    * dot_vectors(tangent, acceleration)
        };
    let difference = witness(first, first_jerk, &first_speed) * cube(&second_speed)
        - witness(second, second_jerk, &second_speed) * cube(&first_speed);
    match real_sign(&difference, policy) {
        Some(RealSign::Negative) => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        Some(RealSign::Positive) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        Some(RealSign::Zero) => Classification::Decided(TurnOrdering::SameDirection),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// With both normal accelerations zero, compare signed normal jerks and then same-side
/// normalized magnitudes. A missing or zero witness leaves a tie.
fn compare_same_tangent_third_order(
    first_tangent: &TangentVector,
    first_third_derivative: Option<&TangentVector>,
    second_tangent: &TangentVector,
    second_third_derivative: Option<&TangentVector>,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let Some(first_third_derivative) = first_third_derivative else {
        return Classification::Decided(TurnOrdering::SameDirection);
    };
    let Some(second_third_derivative) = second_third_derivative else {
        return Classification::Decided(TurnOrdering::SameDirection);
    };

    // If `cross(B'(0), B''(0))` vanishes for both candidates, a cubic Bezier
    // can still peel away at third order.  We compare
    // `cross(B'(0), B'''(0))` as an exact Taylor witness and scale same-side
    // magnitudes by speed to avoid treating a parameter-speed change as a
    // topology decision.  The derivative identities are the polynomial Bezier
    // endpoint formulas from the Bernstein and de Casteljau curve model; using them only after exact sign certification follows exact-computation discipline.
    let first_cross = cross_vectors(first_tangent, first_third_derivative);
    let second_cross = cross_vectors(second_tangent, second_third_derivative);
    let first_sign = match real_sign(&first_cross, policy) {
        Some(sign) => sign,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };
    let second_sign = match real_sign(&second_cross, policy) {
        Some(sign) => sign,
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    };

    match (first_sign, second_sign) {
        (RealSign::Zero, _) | (_, RealSign::Zero) => {
            Classification::Decided(TurnOrdering::SameDirection)
        }
        (RealSign::Positive, RealSign::Negative) => {
            Classification::Decided(TurnOrdering::FirstBeforeSecond)
        }
        (RealSign::Negative, RealSign::Positive) => {
            Classification::Decided(TurnOrdering::SecondBeforeFirst)
        }
        (RealSign::Positive, RealSign::Positive) | (RealSign::Negative, RealSign::Negative) => {
            let ordering = compare_same_side_third_order_magnitude(
                first_tangent,
                &first_cross,
                second_tangent,
                &second_cross,
                policy,
            );
            if first_sign == RealSign::Negative {
                reverse_turn_ordering(ordering)
            } else {
                ordering
            }
        }
    }
}

/// Compare squared normal acceleration determinants after cross-multiplying by squared-speed
/// cubes. Both speeds must be proved nonzero.
fn compare_same_side_curvature_magnitude(
    first_tangent: &TangentVector,
    first_cross: &Real,
    second_tangent: &TangentVector,
    second_cross: &Real,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_speed_sq = speed_squared(first_tangent);
    let second_speed_sq = speed_squared(second_tangent);
    if !definitely_nonzero(&first_speed_sq, policy) || !definitely_nonzero(&second_speed_sq, policy)
    {
        return Classification::Uncertain(UncertaintyReason::RealSign);
    }

    let first_scaled = first_cross * first_cross * cube(&second_speed_sq);
    let second_scaled = second_cross * second_cross * cube(&first_speed_sq);
    match real_sign(&(first_scaled - second_scaled), policy) {
        Some(RealSign::Negative) => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        Some(RealSign::Positive) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        Some(RealSign::Zero) => Classification::Decided(TurnOrdering::SameDirection),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Compare squared normal jerk determinants after clearing fourth powers of squared speed. The
/// caller accounts for the side of departure.
fn compare_same_side_third_order_magnitude(
    first_tangent: &TangentVector,
    first_cross: &Real,
    second_tangent: &TangentVector,
    second_cross: &Real,
    policy: &CurveContext,
) -> Classification<TurnOrdering> {
    let first_speed_sq = speed_squared(first_tangent);
    let second_speed_sq = speed_squared(second_tangent);
    if !definitely_nonzero(&first_speed_sq, policy) || !definitely_nonzero(&second_speed_sq, policy)
    {
        return Classification::Uncertain(UncertaintyReason::RealSign);
    }

    // With zero curvature, cross(v, B^(3)) / |v|^4 is the normal
    // third derivative with respect to tangent distance. Squaring this
    // witness requires the fourth power of speed squared.
    let first_scaled = first_cross * first_cross * square(&square(&second_speed_sq));
    let second_scaled = second_cross * second_cross * square(&square(&first_speed_sq));
    match real_sign(&(first_scaled - second_scaled), policy) {
        Some(RealSign::Negative) => Classification::Decided(TurnOrdering::FirstBeforeSecond),
        Some(RealSign::Positive) => Classification::Decided(TurnOrdering::SecondBeforeFirst),
        Some(RealSign::Zero) => Classification::Decided(TurnOrdering::SameDirection),
        None => Classification::Uncertain(UncertaintyReason::RealSign),
    }
}

/// Return zero on the positive-cross side or the forward base ray, one on the negative side or
/// opposite ray. A missing sign or a directionless collinear vector leaves the half unresolved.
fn turn_half(base: &TangentVector, candidate: &TangentVector, policy: &CurveContext) -> Option<u8> {
    match real_sign(&cross_vectors(base, candidate), policy)? {
        RealSign::Positive => Some(0),
        RealSign::Negative => Some(1),
        RealSign::Zero => match real_sign(&dot_vectors(base, candidate), policy)? {
            RealSign::Positive => Some(0),
            RealSign::Negative => Some(1),
            RealSign::Zero => None,
        },
    }
}

/// Recognize a shared point identity, otherwise compare x then y under the curve policy. An
/// unresolved coordinate order may leave equality undecided.
pub(crate) fn points_equal(left: &Point2, right: &Point2, policy: &CurveContext) -> Option<bool> {
    if left.identity() == right.identity() {
        return Some(true);
    }
    if compare_reals(left.x(), right.x(), policy)? != Ordering::Equal {
        return Some(false);
    }
    Some(compare_reals(left.y(), right.y(), policy)? == Ordering::Equal)
}

/// A borrowed Cartesian position after any required lazy point construction.
enum EndpointPosition<'a> {
    /// Native coordinates can share a point identity.
    Native(
        /// Original point on the oriented fragment.
        &'a Point2,
    ),
    /// Selected coordinate roots in the common Cartesian frame.
    Represented {
        /// Horizontal image.
        x: &'a AlgebraicRootRepresentation,
        /// Vertical image.
        y: &'a AlgebraicRootRepresentation,
    },
}

impl RetainedEndpointKey {
    /// Borrow the position for one coordinate comparison. A deferred point replays its
    /// selected source under its stored policy and shares a successful image. A missing
    /// projection or construction error leaves the boundary unresolved.
    fn position(&self) -> Result<EndpointPosition<'_>, UncertaintyReason> {
        match self {
            Self::Exact(point) => Ok(EndpointPosition::Native(point)),
            Self::Algebraic { x, y } => Ok(EndpointPosition::Represented { x, y }),
            Self::Deferred(endpoint) => {
                let image =
                    match arrangement_projection(endpoint.point(), UncertaintyReason::Boundary) {
                        Classification::Decided(image) => image,
                        Classification::Uncertain(reason) => return Err(reason),
                    };
                let (x, y) = retained_algebraic_coordinate_roots(image)
                    .ok_or(UncertaintyReason::Boundary)?;
                Ok(EndpointPosition::Represented { x, y })
            }
        }
    }
}

/// Use paired vertex IDs before requesting either position. Otherwise compare x before y.
/// A missing position leaves incidence unresolved. A deferred construction that declines
/// preserves its uncertainty. Only an ordinary comparison decline becomes
/// a sign blocker. Work and storage failures stop adjacency construction.
fn retained_endpoints_equal(
    left_topology_vertex: Option<usize>,
    left: Option<&RetainedEndpointKey>,
    right_topology_vertex: Option<usize>,
    right: Option<&RetainedEndpointKey>,
    policy: &CurveContext,
) -> Result<bool, UncertaintyReason> {
    if let (Some(left), Some(right)) = (left_topology_vertex, right_topology_vertex) {
        return Ok(left == right);
    }
    let (Some(left), Some(right)) = (left, right) else {
        return Err(UncertaintyReason::Boundary);
    };
    let equal_root = |first: &AlgebraicRootRepresentation, second: &AlgebraicRootRepresentation| {
        match represented_roots_equal(first, second, policy) {
            Classification::Decided(equal) => equal.ok_or(UncertaintyReason::RealSign),
            Classification::Uncertain(reason) => Err(reason),
        }
    };
    match (left.position()?, right.position()?) {
        (EndpointPosition::Native(left), EndpointPosition::Native(right)) => {
            points_equal(left, right, policy).ok_or(UncertaintyReason::RealSign)
        }
        (
            EndpointPosition::Represented {
                x: left_x,
                y: left_y,
            },
            EndpointPosition::Represented {
                x: right_x,
                y: right_y,
            },
        ) => Ok(equal_root(left_x, right_x)? && equal_root(left_y, right_y)?),
        (EndpointPosition::Native(point), EndpointPosition::Represented { x, y })
        | (EndpointPosition::Represented { x, y }, EndpointPosition::Native(point)) => {
            Ok(equal_root(
                x,
                &AlgebraicRootRepresentation::from_exact_value(point.x())
                    .map_err(|_| UncertaintyReason::StorageUnavailable)?,
            )? && equal_root(
                y,
                &AlgebraicRootRepresentation::from_exact_value(point.y())
                    .map_err(|_| UncertaintyReason::StorageUnavailable)?,
            )?)
        }
    }
}

/// Compare coordinate values for arrangement connectivity. Identical records
/// share the result of one strict local replay. Distinct records can still
/// select the same value through point witnesses or a represented-root proof.
/// No evidence permits another proof. Resource failure forbids fallback.
pub(crate) fn represented_roots_equal(
    left: &AlgebraicRootRepresentation,
    right: &AlgebraicRootRepresentation,
    policy: &CurveContext,
) -> Classification<Option<bool>> {
    if left == right {
        return crate::policy::classify_with_work(|| {
            Classification::Decided(left.has_valid_local_evidence().then_some(true))
        });
    }
    crate::bezier_algebraic_image::algebraic_coordinates_equal(left, right, policy)
}

impl BezierSubcurve2 {
    /// Returns the exact start and end points of this native subcurve.
    pub fn endpoints(&self) -> (Point2, Point2) {
        match self {
            Self::Quadratic(curve) => (curve.start().clone(), curve.end().clone()),
            Self::Cubic(curve) => (curve.start().clone(), curve.end().clone()),
            Self::RationalQuadratic(curve) => (curve.start().clone(), curve.end().clone()),
            Self::Rational(curve) => (curve.start().clone(), curve.end().clone()),
        }
    }

    /// Compute endpoint positions and nonzero tangent directions, including higher derivatives
    /// at the start when available.
    fn endpoint_data(&self, policy: &CurveContext) -> Classification<EndpointData> {
        self.endpoint_data_with_higher_derivatives(policy, true)
    }

    /// Evaluate endpoint velocities and require both to be nonzero under the supplied policy.
    /// Optionally include the outgoing acceleration and jerk needed for directional ties.
    fn endpoint_data_with_higher_derivatives(
        &self,
        policy: &CurveContext,
        include_higher_derivatives: bool,
    ) -> Classification<EndpointData> {
        let (start, end) = self.endpoints();
        let (
            start_tangent,
            end_tangent,
            start_second_derivative,
            start_third_derivative,
            start_tangent_zero_status,
            end_tangent_zero_status,
        ) = match self {
            Self::Quadratic(curve) => {
                let (start_tangent, start_tangent_zero_status) =
                    TangentVector::from_endpoint_tangent(
                        curve.endpoint_tangent(BezierEndpoint::Start),
                    );
                let (end_tangent, end_tangent_zero_status) = TangentVector::from_endpoint_tangent(
                    curve.endpoint_tangent(BezierEndpoint::End),
                );
                let acceleration = include_higher_derivatives
                    .then(|| quadratic_second_derivative(curve, &start_tangent, &end_tangent));
                (
                    start_tangent,
                    end_tangent,
                    acceleration,
                    include_higher_derivatives.then(|| TangentVector {
                        dx: Real::zero(),
                        dy: Real::zero(),
                    }),
                    Some(start_tangent_zero_status),
                    Some(end_tangent_zero_status),
                )
            }
            Self::Cubic(curve) => {
                let (start_tangent, start_tangent_zero_status) =
                    TangentVector::from_endpoint_tangent(
                        curve.endpoint_tangent(BezierEndpoint::Start),
                    );
                let (end_tangent, end_tangent_zero_status) = TangentVector::from_endpoint_tangent(
                    curve.endpoint_tangent(BezierEndpoint::End),
                );
                (
                    start_tangent,
                    end_tangent,
                    include_higher_derivatives.then(|| cubic_start_second_derivative(curve)),
                    include_higher_derivatives.then(|| cubic_third_derivative(curve)),
                    Some(start_tangent_zero_status),
                    Some(end_tangent_zero_status),
                )
            }
            Self::RationalQuadratic(curve) => {
                let start = decided!(rational_quadratic_endpoint_derivative_jet(
                    curve,
                    false,
                    include_higher_derivatives,
                    policy,
                ));
                let end = decided!(rational_quadratic_endpoint_derivative_jet(
                    curve, true, false, policy
                ));
                (
                    start.first,
                    end.first,
                    start.second,
                    start.third,
                    None,
                    None,
                )
            }
            Self::Rational(curve) => {
                let start = decided!(curve.endpoint_derivatives(
                    false,
                    if include_higher_derivatives { 3 } else { 1 },
                    policy,
                ));
                let end = decided!(curve.endpoint_derivatives(true, 1, policy));
                let vector = |derivative: &(Real, Real)| TangentVector {
                    dx: derivative.0.clone(),
                    dy: derivative.1.clone(),
                };
                (
                    vector(&start[1]),
                    vector(&end[1]),
                    start.get(2).map(vector),
                    start.get(3).map(vector),
                    None,
                    None,
                )
            }
        };

        if !start_tangent.is_nonzero_with_status(start_tangent_zero_status, policy)
            || !end_tangent.is_nonzero_with_status(end_tangent_zero_status, policy)
        {
            return Classification::Uncertain(UncertaintyReason::RealSign);
        }

        Classification::Decided(EndpointData {
            start,
            end,
            start_tangent,
            end_tangent,
            start_second_derivative,
            start_third_derivative,
        })
    }
}

/// Quotient derivatives at one endpoint, expressed in the original parameter orientation.
struct RationalQuadraticEndpointDerivativeJet {
    /// Velocity with respect to the authored parameter.
    first: TangentVector,
    /// Acceleration when higher orders were requested.
    second: Option<TangentVector>,
    /// Jerk when higher orders were requested.
    third: Option<TangentVector>,
}

/// Differentiate the homogeneous quadratic quotient using weights relative to the endpoint
/// weight. At the end reverse the controls and restore signs for odd derivatives. A zero weight
/// is a boundary and an unresolved zero test yields RealSign.
fn rational_quadratic_endpoint_derivative_jet(
    curve: &crate::RationalQuadraticBezier2,
    at_end: bool,
    higher_orders: bool,
    policy: &CurveContext,
) -> Classification<RationalQuadraticEndpointDerivativeJet> {
    let (point0, point1, point2, weight0, weight1, weight2) = if at_end {
        (
            curve.end(),
            curve.control(),
            curve.start(),
            curve.end_weight(),
            curve.control_weight(),
            curve.start_weight(),
        )
    } else {
        (
            curve.start(),
            curve.control(),
            curve.end(),
            curve.start_weight(),
            curve.control_weight(),
            curve.end_weight(),
        )
    };
    match is_zero(weight0, policy) {
        Some(false) => {}
        Some(true) => return Classification::Uncertain(UncertaintyReason::Boundary),
        None => return Classification::Uncertain(UncertaintyReason::RealSign),
    }
    let Ok(weight_ratio1) = weight1 / weight0 else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let difference1 = TangentVector {
        dx: point1.x() - point0.x(),
        dy: point1.y() - point0.y(),
    };
    let two = Real::from(2_i8);
    let first_scale = &two * &weight_ratio1;
    let first_in_reversed_parameter = TangentVector {
        dx: &first_scale * &difference1.dx,
        dy: &first_scale * &difference1.dy,
    };
    if !higher_orders {
        let first = if at_end {
            TangentVector {
                dx: -first_in_reversed_parameter.dx,
                dy: -first_in_reversed_parameter.dy,
            }
        } else {
            first_in_reversed_parameter
        };
        return Classification::Decided(RationalQuadraticEndpointDerivativeJet {
            first,
            second: None,
            third: None,
        });
    }

    let Ok(weight_ratio2) = weight2 / weight0 else {
        return Classification::Uncertain(UncertaintyReason::Boundary);
    };
    let difference2 = TangentVector {
        dx: point2.x() - point0.x(),
        dy: point2.y() - point0.y(),
    };
    let second_scale1 = Real::from(4_i8) * &weight_ratio1 * (Real::one() - (&two * &weight_ratio1));
    let second_scale2 = &two * &weight_ratio2;
    let second = TangentVector {
        dx: (&second_scale1 * &difference1.dx) + (&second_scale2 * &difference2.dx),
        dy: (&second_scale1 * &difference1.dy) + (&second_scale2 * &difference2.dy),
    };
    let denominator_first = &two * (&weight_ratio1 - Real::one());
    let denominator_second = &two * ((Real::one() - (&two * &weight_ratio1)) + &weight_ratio2);
    let mut third = TangentVector {
        dx: -(Real::from(3_i8)
            * ((&denominator_first * &second.dx)
                + (&denominator_second * &first_in_reversed_parameter.dx))),
        dy: -(Real::from(3_i8)
            * ((&denominator_first * &second.dy)
                + (&denominator_second * &first_in_reversed_parameter.dy))),
    };
    let first = if at_end {
        third.dx = -third.dx;
        third.dy = -third.dy;
        TangentVector {
            dx: -first_in_reversed_parameter.dx,
            dy: -first_in_reversed_parameter.dy,
        }
    } else {
        first_in_reversed_parameter
    };
    Classification::Decided(RationalQuadraticEndpointDerivativeJet {
        first,
        second: Some(second),
        third: Some(third),
    })
}

#[cfg(test)]
/// Compare endpoint derivative shortcuts with the rational quotient recurrence and structural
/// zero evidence.
mod rational_quadratic_endpoint_derivative_tests {
    use super::*;

    #[test]
    /// Check that conversion of polynomial endpoint tangents preserves their structural zero
    /// knowledge.
    fn polynomial_endpoint_tangent_keeps_its_structural_zero_evidence() {
        let policy = CurveContext::STRICT;
        for (dx, expected_status, expected_nonzero) in [
            (Real::zero(), ZeroKnowledge::Zero, false),
            (Real::from(7_i8), ZeroKnowledge::NonZero, true),
        ] {
            let endpoint = crate::EndpointTangent2::new(dx, Real::zero());
            let (tangent, status) = TangentVector::from_endpoint_tangent(endpoint);

            assert_eq!(status, expected_status);
            assert_eq!(
                tangent.is_nonzero_with_status(Some(status), &policy),
                expected_nonzero
            );
        }
    }

    #[test]
    /// Compare conic endpoint derivatives with the general quotient evaluation under multiple
    /// weights and endpoint orientations.
    fn specialized_endpoint_jets_match_general_rational_quotient_derivatives() {
        let policy = CurveContext::STRICT;

        for (weight_case, (start_weight, control_weight, end_weight)) in [
            (Real::one(), Real::one(), Real::one()),
            (Real::from(2_i8), Real::from(3_i8), Real::from(5_i8)),
            (Real::from(-7_i8), Real::from(-2_i8), Real::from(-3_i8)),
        ]
        .into_iter()
        .enumerate()
        {
            let curve = crate::RationalQuadraticBezier2::try_new(
                Point2::new(Real::from(-3_i8), Real::from(2_i8)),
                Point2::new(Real::from(5_i8), Real::from(11_i8)),
                Point2::new(Real::from(17_i8), Real::from(-7_i8)),
                start_weight,
                control_weight,
                end_weight,
            )
            .expect("nonzero rational weights");
            let general = crate::RationalBezier2::try_new(
                curve.control_points().into_iter().cloned().collect(),
                curve.weights().into_iter().cloned().collect(),
            )
            .expect("valid general rational curve");

            for at_end in [false, true] {
                let Classification::Decided(specialized) =
                    rational_quadratic_endpoint_derivative_jet(&curve, at_end, true, &policy)
                else {
                    panic!("specialized endpoint jet should be exact");
                };
                let Classification::Decided(general) =
                    general.endpoint_derivatives(at_end, 3, &policy)
                else {
                    panic!("general endpoint jet should be exact");
                };
                for (derivative_order, (specialized, general)) in [
                    (&specialized.first, &general[1]),
                    (
                        specialized
                            .second
                            .as_ref()
                            .expect("second derivative requested"),
                        &general[2],
                    ),
                    (
                        specialized
                            .third
                            .as_ref()
                            .expect("third derivative requested"),
                        &general[3],
                    ),
                ]
                .into_iter()
                .enumerate()
                {
                    assert_eq!(
                        compare_reals(&specialized.dx, &general.0, &policy),
                        Some(Ordering::Equal),
                        "weight case {weight_case}, at_end={at_end}, derivative order {} x",
                        derivative_order + 1
                    );
                    assert_eq!(
                        compare_reals(&specialized.dy, &general.1, &policy),
                        Some(Ordering::Equal),
                        "weight case {weight_case}, at_end={at_end}, derivative order {} y",
                        derivative_order + 1
                    );
                }
            }
        }
    }
}

impl TangentVector {
    /// Separate the first derivative components from the zero knowledge supplied by the endpoint
    /// evaluator.
    fn from_endpoint_tangent(tangent: crate::EndpointTangent2) -> (Self, ZeroKnowledge) {
        let (dx, dy, zero_status) = tangent.into_components();
        (Self { dx, dy }, zero_status)
    }

    /// Reuse known zero or nonzero status. An unknown or missing status requires checking the
    /// squared norm.
    fn is_nonzero_with_status(
        &self,
        zero_status: Option<ZeroKnowledge>,
        policy: &CurveContext,
    ) -> bool {
        match zero_status {
            Some(ZeroKnowledge::NonZero) => true,
            Some(ZeroKnowledge::Zero) => false,
            Some(ZeroKnowledge::Unknown) | None => self.is_nonzero(policy),
        }
    }

    /// Test the squared norm using structural zero knowledge, then the active policy. An
    /// undecided zero test cannot establish regularity.
    fn is_nonzero(&self, policy: &CurveContext) -> bool {
        let length_squared = &self.dx * &self.dx + &self.dy * &self.dy;
        match length_squared.zero_status() {
            ZeroKnowledge::NonZero => true,
            ZeroKnowledge::Zero => false,
            ZeroKnowledge::Unknown => is_zero(&length_squared, policy) == Some(false),
        }
    }
}

/// A quadratic's velocity is affine on the unit parameter interval.
/// Subtract its already computed endpoint velocities for rational data,
/// avoiding the intermediate negated control and its cache entry. Keep
/// the original Bernstein expression for symbolic components so their
/// structural evidence and proof order survive unchanged.
fn quadratic_second_derivative(
    curve: &crate::QuadraticBezier2,
    start: &TangentVector,
    end: &TangentVector,
) -> TangentVector {
    if [&start.dx, &start.dy, &end.dx, &end.dy]
        .into_iter()
        .all(|component| component.exact_rational_ref().is_some())
    {
        return TangentVector {
            dx: &end.dx - &start.dx,
            dy: &end.dy - &start.dy,
        };
    }
    let two = Real::from(2_i8);
    let dx = &two * ((curve.start().x() - (&two * curve.control().x())) + curve.end().x());
    let dy = &two * ((curve.start().y() - (&two * curve.control().y())) + curve.end().y());
    TangentVector { dx, dy }
}

/// Six times the first three controls’ second difference gives the cubic acceleration at
/// parameter zero.
fn cubic_start_second_derivative(curve: &crate::CubicBezier2) -> TangentVector {
    let six = Real::from(6_i8);
    let dx = &six
        * ((curve.start().x() - (Real::from(2_i8) * curve.control1().x())) + curve.control2().x());
    let dy = &six
        * ((curve.start().y() - (Real::from(2_i8) * curve.control1().y())) + curve.control2().y());
    TangentVector { dx, dy }
}

/// Six times the third control-point difference gives the constant jerk of the polynomial cubic.
fn cubic_third_derivative(curve: &crate::CubicBezier2) -> TangentVector {
    let six = Real::from(6_i8);
    let three = Real::from(3_i8);
    let dx = &six
        * (((curve.end().x() - (&three * curve.control2().x())) + (&three * curve.control1().x()))
            - curve.start().x());
    let dy = &six
        * (((curve.end().y() - (&three * curve.control2().y())) + (&three * curve.control1().y()))
            - curve.start().y());
    TangentVector { dx, dy }
}

/// Compute the signed planar determinant of two derivative vectors.
fn cross_vectors(left: &TangentVector, right: &TangentVector) -> Real {
    (&left.dx * &right.dy) - (&left.dy * &right.dx)
}

/// Compute the inner product used to distinguish parallel from antiparallel directions.
fn dot_vectors(left: &TangentVector, right: &TangentVector) -> Real {
    (&left.dx * &right.dx) + (&left.dy * &right.dy)
}

/// Return the sum of squared velocity components for clearing curvature denominators.
fn speed_squared(vector: &TangentVector) -> Real {
    (&vector.dx * &vector.dx) + (&vector.dy * &vector.dy)
}

/// Form a third power for positive speed denominators in graph-derivative comparisons.
fn cube(value: &Real) -> Real {
    value * value * value
}

/// Form the exact second power used in same-side magnitude comparisons.
fn square(value: &Real) -> Real {
    value * value
}

/// Use known scalar zero status before testing under the caller’s policy. Only a decided nonzero
/// value succeeds.
fn definitely_nonzero(value: &Real, policy: &CurveContext) -> bool {
    match value.zero_status() {
        ZeroKnowledge::NonZero => true,
        ZeroKnowledge::Zero => false,
        ZeroKnowledge::Unknown => is_zero(value, policy) == Some(false),
    }
}

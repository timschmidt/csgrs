//! Fidelity of a generated parallel follows its immutable curve parameter lineage.
//!
//! Each receipt describes one output span relative to its immediate source. A
//! restriction keeps the span's original bound. Image maps transport both the
//! reference curve and that bound. Exact native replay checks the candidate
//! against the source before publishing a new receipt.
use super::*;

/// What a retained parallel-construction receipt proves about its output.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum CurveParallelFidelityMetric2 {
    /// The original output has the exact parallel image. After edits the claim
    /// concerns the restricted or transformed image, in its current traversal.
    /// The receipt supplies no pointwise source-parameter correspondence.
    ExactImage,
    /// Euclidean distance to the exact normal parallel at the corresponding
    /// source parameter, throughout the certified source span. Under an affine
    /// edit the reference is the image of that parallel under the same map.
    SameParameterEuclidean,
}

/// Construction inputs and qualification shared by all output spans of a path.
pub(crate) struct ParallelFidelityConstructionData2 {
    /// Operand path in its original coordinate frame, including any earlier receipts.
    pub(crate) path: CurvePath2,
    /// Signed left-normal distance applied to the operand.
    pub(crate) distance: Real,
    /// Verifier depth requested during generation. A reader supplies its own limit.
    pub(crate) max_verification_depth: usize,
    /// Set before publication. True records consumption of the approximate policy.
    pub(crate) qualified: OnceLock<bool>,
}

/// Borrow the concrete definition through one shared allocation. The trait
/// bounds check thread and unwind safety without requiring every public
/// consumer to expand the recursive path and provenance types.
trait SharedFidelityConstruction2:
    Send + Sync + std::panic::UnwindSafe + std::panic::RefUnwindSafe
{
    /// Borrow the construction that owns the source path and its qualification.
    fn definition(&self) -> &ParallelFidelityConstructionData2;
}

impl SharedFidelityConstruction2 for ParallelFidelityConstructionData2 {
    /// Expose this allocation directly.
    fn definition(&self) -> &ParallelFidelityConstructionData2 {
        self
    }
}

/// Shared handle to the parallel construction used by its span receipts.
#[derive(Clone)]
pub(crate) struct ParallelFidelityConstruction2(
    /// One type-erased allocation retaining the concrete path and construction inputs.
    Arc<dyn SharedFidelityConstruction2>,
);

impl ParallelFidelityConstruction2 {
    /// Place a construction in a shared allocation before attaching its output spans.
    pub(crate) fn new(definition: ParallelFidelityConstructionData2) -> Self {
        Self(Arc::new(definition))
    }

    #[cfg(feature = "svg")]
    /// Identify sharing during one native graph traversal while the handle is live.
    pub(crate) fn allocation_key(&self) -> *const () {
        Arc::as_ptr(&self.0).cast()
    }
}

impl std::ops::Deref for ParallelFidelityConstruction2 {
    /// Concrete path, distance, depth request and qualification of the construction.
    type Target = ParallelFidelityConstructionData2;

    /// Borrow the definition behind this handle.
    fn deref(&self) -> &Self::Target {
        self.0.definition()
    }
}

/// Select the immediate operand curve within a shared path construction.
#[derive(Debug)]
pub(crate) struct ParallelFidelitySource2 {
    /// Path and construction inputs common to its generated pieces.
    pub(crate) construction: ParallelFidelityConstruction2,
    /// Zero-based index in that path, checked when a native graph is read.
    pub(crate) index: usize,
}

/// Exact edit of a span after verification, retained for transport and native replay.
#[derive(Clone, Debug)]
pub(crate) enum ParallelFidelityEdit2 {
    /// Restrict in the preceding curve's native chart.
    Restriction(
        /// First native parameter.
        Real,
        /// Last native parameter.
        Real,
        /// Whether consecutive restrictions use affine unit-interval parameter maps.
        bool,
    ),
    /// Traverse the same span in the opposite direction.
    Reversal,
    /// Map both the output and its reference by a certified similarity.
    Similarity(
        /// Exact coefficients, positive scale and orientation of the map.
        Similarity2,
    ),
    /// Extract a native Bézier fragment for subsequent edits or replay.
    #[cfg_attr(not(feature = "svg"), allow(dead_code))]
    NativeSpan(
        /// Fragment index in the parent's decomposition.
        usize,
    ),
    #[cfg(feature = "svg")]
    /// Affine image retained by the native SVG backend.
    Affine(
        /// Row-major linear part followed by the two translation coordinates.
        [Real; 6],
    ),
}

/// One proved image transport, in construction-to-result order.
#[derive(Clone, Copy, Debug)]
pub enum CurveParallelFidelityTransform2<'a> {
    /// A similarity transports Euclidean bounds by its exact positive scale.
    Similarity(
        /// Map from the preceding frame to the next.
        &'a Similarity2,
    ),
    /// An affine image `[a,b,c,d,x,y]` retains the transformed reference image.
    /// Its Euclidean bound uses `|a|+|b|+|c|+|d|`, a certified operator bound.
    /// Composing two stretches can yield a uniform scale. The composed affine
    /// edit still uses this bound, including after native replay. This transport
    /// does not imply that offsets commute with the map or preserve distances.
    Affine(
        /// Linear rows followed by translation in the target frame.
        &'a [Real; 6],
    ),
}

/// One retained edit, linked backwards from the current curve.
pub(crate) struct ParallelFidelityStep2 {
    /// Preceding edit, absent at the original verified span.
    pub(crate) parent: Option<Arc<ParallelFidelityStep2>>,
    /// Action applied after the parent.
    pub(crate) edit: ParallelFidelityEdit2,
}

/// Original per-span evidence shared across exact edits of that output.
pub(crate) struct ParallelFidelityReceipt2 {
    /// Operand path and index of its generating curve.
    pub(crate) source: Arc<ParallelFidelitySource2>,
    /// Inclusive construction interval. A whole point-ordered chord uses `[0,1]`.
    pub(crate) source_range: ParamRange,
    /// Kind of geometric correspondence established at construction.
    pub(crate) metric: CurveParallelFidelityMetric2,
    /// Euclidean distance bound in the original frame, zero for an exact image.
    pub(crate) error_bound: Real,
    /// Accepted verifier leaves for this span, zero for the exact construction.
    pub(crate) verification_leaf_count: usize,
    #[cfg(feature = "svg")]
    /// Unedited native output geometry retained for revalidation during SVG replay.
    pub(crate) candidate: Option<CurveGeometry2>,
}

/// Bound source-fidelity evidence for one immutable output curve.
///
/// The source range names the original construction span, before subsequent
/// exact restrictions. Its bound remains valid on every retained restriction.
/// Similarities scale the Euclidean bound; reflection keeps the original
/// signed distance and transports its reference image through the stored map.
/// This is separate from numerical certainty of the current operation.
#[derive(Clone, Copy, Debug)]
pub struct CurveParallelFidelity2<'a> {
    /// Current view whose parameter domain limits valid pointwise queries.
    curve: &'a Curve2,
    /// Shared evidence for the unedited output.
    receipt: &'a ParallelFidelityReceipt2,
    /// Root chart and edit history used to transport that evidence.
    lineage: &'a CurveParameterLineage2,
}

impl CurveParallelFidelity2<'_> {
    /// Immediate operand curve, which may itself be a generated output with a receipt.
    pub fn source_curve(&self) -> &Curve2 {
        &self.receipt.source.construction.path.curves()[self.receipt.source.index]
    }
    /// Original connected operand path; it binds the source index.
    pub fn source_path(&self) -> &CurvePath2 {
        &self.receipt.source.construction.path
    }
    /// Qualification consumed during construction, separately from later edits.
    pub fn construction_certainty(&self) -> crate::CurveCertainty {
        if *self
            .receipt
            .source
            .construction
            .qualified
            .get()
            .expect("published construction")
        {
            crate::CurveCertainty::Approximate512Consumed
        } else {
            crate::CurveCertainty::Certified
        }
    }
    /// Operand index in the path that performed this construction.
    pub fn source_curve_index(&self) -> usize {
        self.receipt.source.index
    }
    /// Signed left distance in the original operand's coordinate frame.
    pub fn source_distance(&self) -> &Real {
        &self.receipt.source.construction.distance
    }
    /// Original candidate-generation depth request. Native replay uses its own
    /// configured verification limit; this historical request grants no work.
    pub fn construction_depth_request(&self) -> usize {
        self.receipt.source.construction.max_verification_depth
    }
    /// Original inclusive source span certified by this construction.
    /// For an exact point-ordered chord, `[0,1]` denotes its entire directed
    /// traversal. Use [the source curve](Self::source_curve) for the point
    /// chart. An exact image supplies no pointwise parameter map.
    pub fn construction_source_range(&self) -> &ParamRange {
        &self.receipt.source_range
    }
    /// Exact image or a pointwise Euclidean approximation claim.
    pub fn metric(&self) -> CurveParallelFidelityMetric2 {
        self.receipt.metric
    }
    /// This construction's Euclidean bound in the current image frame, with
    /// [`Self::construction_certainty`]. It refers to the normal parallel of
    /// the immediate source. Earlier source bounds are not silently summed.
    /// Each retained [image map](Self::image_transforms) multiplies the bound by
    /// its similarity scale or the sum of absolute linear entries for an affine edit.
    pub fn error_bound(&self) -> Real {
        let mut bound = self.receipt.error_bound.clone();
        let mut step = self.lineage.fidelity_replay.as_deref();
        while let Some(current) = step {
            match &current.edit {
                ParallelFidelityEdit2::Similarity(map) => bound *= map.scale(),
                #[cfg(feature = "svg")]
                ParallelFidelityEdit2::Affine(coefficients) => {
                    let norm = coefficients[..4]
                        .iter()
                        .fold(Real::zero(), |sum, c| sum + c.clone().abs());
                    bound *= norm;
                }
                _ => {}
            }
            step = current.parent.as_deref();
        }
        bound
    }
    /// Checked image maps from the construction frame to the current frame.
    /// Adjacent maps can coalesce into a single edit. The variant records how
    /// the bound is transported, even when different edits yield identical points.
    /// Reversal and restriction change the parameter correspondence instead.
    pub fn image_transforms(&self) -> Vec<CurveParallelFidelityTransform2<'_>> {
        let mut maps = Vec::new();
        let mut step = self.lineage.fidelity_replay.as_deref();
        while let Some(current) = step {
            match &current.edit {
                ParallelFidelityEdit2::Similarity(map) => {
                    maps.push(CurveParallelFidelityTransform2::Similarity(map))
                }
                #[cfg(feature = "svg")]
                ParallelFidelityEdit2::Affine(coefficients) => {
                    maps.push(CurveParallelFidelityTransform2::Affine(coefficients))
                }
                _ => {}
            }
            step = current.parent.as_deref();
        }
        maps.reverse();
        maps
    }
    /// Verifier leaves for the original span; restriction does not rerun it.
    pub fn verification_leaf_count(&self) -> usize {
        self.receipt.verification_leaf_count
    }

    /// Maps a retained parameter to the parameter used by the pointwise proof.
    ///
    /// `None` means the receipt proves an exact image, without asserting a
    /// same-parameter map. Invalid parameters and unavailable selected-scalar
    /// arithmetic remain typed failures, never approximate scalar projections.
    pub fn source_parameter_at(
        &self,
        parameter: &CurveParameter2,
    ) -> ExactCurveResult<Option<CurveParameter2>> {
        let policy = crate::policy::principal_context();
        let inside = CurveParameterDomain2::new(self.curve.parameter_domain(), None)
            .contains_finite_parameter(parameter, &policy)
            .map_err(|cause| {
                ExactCurveError::invalid(CurveOperation2::Evaluation, self.curve.family(), cause)
            })?;
        if !ExactCurveError::decided(CurveOperation2::Evaluation, inside)? {
            return Err(ExactCurveError::invalid(
                CurveOperation2::Evaluation,
                self.curve.family(),
                CurveError::InvalidCurveParameter,
            ));
        }
        if self.metric() == CurveParallelFidelityMetric2::ExactImage {
            return Ok(None);
        }
        let mut curve = self.curve;
        while let Some(range) = curve.source_range() {
            curve = &range.source;
        }
        let lineage = curve
            .data
            .lineage
            .as_ref()
            .expect("a pointwise receipt belongs to a native lineage");
        let domain = curve.native_parameter_domain()?;
        let local_scale = ((lineage.range.end() - lineage.range.start())
            / (domain.end() - domain.start()))
        .map_err(|cause| {
            ExactCurveError::invalid(CurveOperation2::Evaluation, curve.family(), cause.into())
        })?;
        let span = self.construction_source_range();
        let length = span.end() - span.start();
        let offset =
            span.start() + (lineage.range.start() - &local_scale * domain.start()) * &length;
        parameter
            .affine_image(&(&local_scale * length), &offset)
            .map(Some)
    }
}

impl Curve2 {
    /// Source fidelity retained by certified primitive-parallel construction.
    ///
    /// Cloning, exact restriction, reversal, native-span extraction and
    /// similarities retain the receipt through the parameter lineage. `None`
    /// is unrecorded fidelity, not proof of an exact relation to another source.
    /// Rebuilding from raw `geometry()` deliberately starts an unverified
    /// source model; raw geometry alone does not carry this receipt.
    pub fn parallel_fidelity(&self) -> Option<CurveParallelFidelity2<'_>> {
        let mut source = self;
        while let Some(range) = source.source_range() {
            source = &range.source;
        }
        let lineage = source.data.lineage.as_ref()?;
        Some(CurveParallelFidelity2 {
            curve: self,
            receipt: lineage.root.parallel_fidelity.as_deref()?,
            lineage,
        })
    }

    /// Bind the receipt to the unique native lineage of a newly constructed
    /// primitive before publication. SVG builds also retain its candidate geometry.
    pub(crate) fn with_parallel_fidelity(mut self, receipt: ParallelFidelityReceipt2) -> Self {
        #[cfg(feature = "svg")]
        let receipt = {
            let mut receipt = receipt;
            receipt.candidate = Some(
                self.geometry()
                    .expect("primitive parallel geometry")
                    .clone(),
            );
            receipt
        };
        let data =
            Arc::get_mut(&mut self.data).expect("new construction output has not been published");
        let lineage = data
            .lineage
            .as_mut()
            .expect("primitive parallel output has a native chart");
        let root =
            Arc::get_mut(&mut lineage.root).expect("new construction owns its parameter root");
        root.parallel_fidelity = Some(Arc::new(receipt));
        self
    }
}

impl CurveParameterLineage2 {
    /// Extend a verified lineage, cancelling adjacent reversals, composing
    /// compatible chart restrictions and image maps, and eliding recognized
    /// identities. A lineage without a receipt leaves the edit closure unevaluated.
    pub(super) fn record_fidelity_edit(
        &self,
        edit: impl FnOnce() -> ParallelFidelityEdit2,
    ) -> Option<Arc<ParallelFidelityStep2>> {
        self.root.parallel_fidelity.as_ref()?;
        let mut edit = edit();
        let mut parent = self.fidelity_replay.clone();
        if matches!(edit, ParallelFidelityEdit2::Reversal)
            && let Some(prior) = &parent
            && matches!(prior.edit, ParallelFidelityEdit2::Reversal)
        {
            return prior.parent.clone();
        }
        if let ParallelFidelityEdit2::Restriction(start, end, affine) = &mut edit {
            if start.exact_rational_ref().is_some_and(|v| v.is_zero())
                && end.exact_rational_ref().is_some_and(|v| v.is_one())
            {
                return parent;
            }
            if *affine
                && let Some(prior) = &parent
                && let ParallelFidelityEdit2::Restriction(a, b, true) = &prior.edit
            {
                let length = b - a;
                *start = a + &length * &*start;
                *end = a + length * &*end;
                parent = prior.parent.clone();
            }
        }
        if let ParallelFidelityEdit2::Similarity(map) = &mut edit
            && let Some(prior) = &parent
            && let ParallelFidelityEdit2::Similarity(previous) = &prior.edit
        {
            *map = previous.then(map);
            parent = prior.parent.clone();
        }
        #[cfg(feature = "svg")]
        if matches!(
            edit,
            ParallelFidelityEdit2::Similarity(_) | ParallelFidelityEdit2::Affine(_)
        ) && let Some(prior) = &parent
            && matches!(
                prior.edit,
                ParallelFidelityEdit2::Similarity(_) | ParallelFidelityEdit2::Affine(_)
            )
        {
            let first = affine_coefficients(&prior.edit);
            let second = affine_coefficients(&edit);
            edit = ParallelFidelityEdit2::Affine(compose_affine(&first, &second));
            parent = prior.parent.clone();
        }
        let identity = match &edit {
            ParallelFidelityEdit2::Similarity(map) => {
                let (a, b, c, d, x, y) = map.affine_components();
                affine_is_identity([a, b, c, d, x, y])
            }
            #[cfg(feature = "svg")]
            ParallelFidelityEdit2::Affine(c) => affine_is_identity(c.each_ref()),
            _ => false,
        };
        if identity {
            return parent;
        }
        Some(Arc::new(ParallelFidelityStep2 { parent, edit }))
    }
}

impl Curve2 {
    #[cfg(feature = "svg")]
    /// Borrow the native lineage receipt and newest edit for graph encoding.
    pub(crate) fn parallel_fidelity_replay(
        &self,
    ) -> Option<(
        &Arc<ParallelFidelityReceipt2>,
        Option<&Arc<ParallelFidelityStep2>>,
    )> {
        let lineage = self.data.lineage.as_ref()?;
        Some((
            lineage.root.parallel_fidelity.as_ref()?,
            lineage.fidelity_replay.as_ref(),
        ))
    }

    /// The caller constructs `result` by applying these exact coefficients.
    /// Start a fresh realized-image identity: an affine image must never alias
    /// the old root's similarity-only incidence/injectivity authority.
    #[cfg(feature = "svg")]
    pub(crate) fn retain_parallel_affine_image(
        &self,
        mut result: Self,
        coefficients: [Real; 6],
    ) -> Self {
        let source = self.data.lineage.as_ref().expect("native affine source");
        let data = Arc::get_mut(&mut result.data).expect("fresh affine result");
        let lineage = data.lineage.as_mut().expect("native affine result");
        let root = Arc::get_mut(&mut lineage.root).expect("fresh affine lineage");
        root.domain = source.root.domain.clone();
        root.parallel_fidelity = source.root.parallel_fidelity.clone();
        lineage.range = source.range.clone();
        lineage.fidelity_replay =
            source.record_fidelity_edit(|| ParallelFidelityEdit2::Affine(coefficients));
        lineage.image_transform = None;
        result
    }
}

impl std::fmt::Debug for ParallelFidelityConstruction2 {
    /// Show construction metadata without recursively formatting its operand path.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ParallelFidelityConstruction2")
            .field("source_curve_count", &self.path.curves().len())
            .field("distance", &self.distance)
            .field("depth_request", &self.max_verification_depth)
            .field("qualified", &self.qualified)
            .finish_non_exhaustive()
    }
}
impl std::fmt::Debug for ParallelFidelityReceipt2 {
    /// Show the selected source, metric and bound without traversing candidate geometry.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ParallelFidelityReceipt2")
            .field("source", &self.source)
            .field("source_range", &self.source_range)
            .field("metric", &self.metric)
            .field("error_bound", &self.error_bound)
            .field("verification_leaf_count", &self.verification_leaf_count)
            .finish_non_exhaustive()
    }
}
impl std::fmt::Debug for ParallelFidelityStep2 {
    /// Show this edit and whether it has a predecessor without formatting the entire chain.
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("ParallelFidelityStep2")
            .field("edit", &self.edit)
            .field("has_parent", &self.parent.is_some())
            .finish()
    }
}

/// Recognize an identity from stored rational matrix entries and translations.
fn affine_is_identity(c: [&Real; 6]) -> bool {
    [c[0], c[3]]
        .iter()
        .all(|v| v.exact_rational_ref().is_some_and(|r| r.is_one()))
        && [c[1], c[2], c[4], c[5]]
            .iter()
            .all(|v| v.exact_rational_ref().is_some_and(|r| r.is_zero()))
}

#[cfg(feature = "svg")]
/// Read the two linear rows and translation from an edit known to be an image map.
fn affine_coefficients(edit: &ParallelFidelityEdit2) -> [Real; 6] {
    match edit {
        ParallelFidelityEdit2::Similarity(map) => {
            let (a, b, c, d, x, y) = map.affine_components();
            [a, b, c, d, x, y].map(Clone::clone)
        }
        ParallelFidelityEdit2::Affine(c) => c.clone(),
        _ => unreachable!("an image map"),
    }
}

#[cfg(feature = "svg")]
/// Substitute the first affine map into the second, using degree-one
/// polynomials with unit denominators. Missing coefficients represent zero.
fn compose_affine(first: &[Real; 6], second: &[Real; 6]) -> [Real; 6] {
    use hypersolve::BivariatePolynomial;
    let one = BivariatePolynomial::new(vec![vec![Real::one()]]);
    let source = crate::RationalMap2::new(
        [
            BivariatePolynomial::new(vec![
                vec![first[4].clone(), first[1].clone()],
                vec![first[0].clone()],
            ]),
            BivariatePolynomial::new(vec![
                vec![first[5].clone(), first[3].clone()],
                vec![first[2].clone()],
            ]),
        ],
        one.clone(),
    );
    let coordinate = |a: usize, b: usize, t: usize| {
        let polynomial = BivariatePolynomial::new(vec![
            vec![second[t].clone(), second[b].clone()],
            vec![second[a].clone()],
        ]);
        source
            .pullback(&polynomial, &one)
            .expect("degree-one polynomial composition with unit denominators")
            .0
    };
    let x = coordinate(0, 1, 4);
    let y = coordinate(2, 3, 5);
    let c = |p: &BivariatePolynomial, i: usize, j: usize| {
        p.coefficients
            .get(i)
            .and_then(|r| r.get(j))
            .cloned()
            .unwrap_or_else(Real::zero)
    };
    [
        c(&x, 1, 0),
        c(&x, 0, 1),
        c(&y, 1, 0),
        c(&y, 0, 1),
        c(&x, 0, 0),
        c(&y, 0, 0),
    ]
}

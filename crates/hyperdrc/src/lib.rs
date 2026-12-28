//! Design-readiness checks for PCB manufacturing packages.
//!
//! `hyperdrc` is primarily a library of geometry, parser, report, and
//! design-readiness checks. The command-line binary is a thin wrapper around
//! this library: it parses flags, calls [`run`], emits the requested report
//! format, and maps active findings to a CI-friendly exit status.
//!
//! # Library Layout
//!
//! - [`checks`] contains the fabrication, assembly, test, manifest, stencil,
//!   and mechanical readiness checks.
//! - [`geometry`] contains polygon construction and report-shape extraction
//!   helpers used by checks and tests.
//! - [`kicad`], [`excellon`], and [`ipc356`] parse supported PCB source and
//!   sidecar formats into stable data models.
//! - [`gerber_metadata`] extracts Gerber image setup, image polarity and transforms,
//!   interpolation and quadrant modes, region mode, step-and-repeat, aperture
//!   macros, aperture definitions and uses, coordinate-operation evidence,
//!   attribute-delete evidence, and X2/X3 file, aperture, and object attributes that feed package manifest
//!   checks and parser diagnostics.
//! - [`config`], [`assembly_policy`], [`constraint_policy`], and
//!   [`package_policy`] resolve rule decks and profile defaults.
//! - [`report`] defines the serializable report model used by JSON, SARIF,
//!   GeoJSON, HTML, JUnit, and other sinks.
//!
//! # Running From Rust
//!
//! ```no_run
//! use clap::Parser;
//! use hyperdrc::{Cli, run};
//!
//! # fn main() -> anyhow::Result<()> {
//! let cli = Cli::try_parse_from(["hyperdrc", "board-F_Cu.gbr"])?;
//! let outcome = run(cli)?;
//! println!("{} active finding(s)", outcome.report.parts().violations.len());
//! # Ok(())
//! # }
//! ```
//!
//! Most embedders should call individual modules directly when they already
//! have parsed geometry or board data. Use [`run`] when you want command-line
//! compatible loading, waiver handling, reporting, and side artifact generation.
//!
//! See [`cli`] for check selection, exact command-line thresholds, conversion
//! backends and output formats. [`Cli`] can also be parsed by an embedding program.

#![deny(missing_docs)]
// Both rustdoc and rustc follow Send and Sync through borrowed copper
// profiles into recursive region data when checking scoped width workers.
#![recursion_limit = "256"]

pub mod app;
pub mod arrow_report;
pub mod assembly_policy;
pub mod authoring_intent;
pub mod baseline;
pub mod capability;
pub mod checks;
pub mod cli;
pub mod config;
pub mod constraint_policy;
pub mod conversion;
pub mod date;
pub mod dxf_overlay;
pub mod exact_path_rules;
pub mod excellon;
pub mod excellon_overlay;
pub mod gencad_review;
pub mod geometry;
pub mod gerber_metadata;
pub mod gerber_overlay;
pub mod github_annotations;
pub mod html_report;
pub mod io;
pub mod ipc2581_review;
pub mod ipc356;
pub mod ipc356_review;
pub mod jsonl;
pub mod junit;
pub mod kicad;
pub mod kicad_dru;
pub mod kicad_markers;
pub mod package_archive;
pub mod package_policy;
pub mod parquet_report;
pub mod pdf_overlay;
pub mod process_lifecycle;
pub mod readiness;
pub mod report;
pub mod sarif;
pub mod scalar;
pub mod sexp;
pub mod sqlite_report;
pub mod svg_overlay;
pub mod test_intent;
pub mod waiver;

/// HyperDRC accepts only strictly certified scalar and topology decisions.
pub(crate) const PREDICATE_POLICY: hyperlimit::PredicatePolicy =
    hyperlimit::PredicatePolicy::STRICT;

/// Run the configured checks and return their report. The CLI wrapper also
/// installs termination handling and exits with status 1 on active findings
/// unless the caller allows them.
pub use app::{RunOutcome, run, run_cli};
/// Declare and validate process limits before binding their content digest
/// to native check records. The built-in profiles are review examples.
pub use capability::{
    CapabilityProfile, CapabilityProfileClass, CapabilityProfileError, DrillCapability,
    ImagingCapability, PanelAssemblyCapability, hdi_profile, mainstream_profile,
    opinionated_prototype_profile,
};
/// Parse board inputs, select checks and choose a report format for `run`.
pub use cli::{Check, Cli, OutputFormat};
/// Record which requested checks ran and why others could not conclude.
/// Review coverage alongside findings before treating a run as clean.
pub use readiness::{
    CheckCoverage, CheckExecutionRecord, CheckExecutionStatus, CheckRunDisposition, FindingSink,
    ReadinessContext, ReadinessRunner, default_checks,
};
/// Associate findings with their input locations and evidence for report sinks.
pub use report::{
    Diagnostic, EvidenceContext, FindingSourcePosition, FindingSourceSpan, FindingSubject, Report,
    ReportParts, ReportSummary, Severity, Violation,
};
/// Use Hyperreal values for internal rule thresholds and measurements.
pub use scalar::Scalar;
/// Match declared access to native test requirements and report coverage per requirement.
pub use test_intent::{
    NativeTestAccess, NativeTestCoverageEvaluation, NativeTestCoverageMethod,
    NativeTestCoverageRecord, NativeTestCoverageReport, NativeTestCoverageStatus,
    NativeTestRequirement, native_testpoint_coverage, native_testpoint_coverage_readiness,
};

use geometry::MultiPolygon;
use hypercurve::CurveRegion2;
use std::fmt::{Display, Formatter};
use std::sync::{Arc, OnceLock};

/// PCB geometry region tagged with layer/source metadata.
///
/// Exact filled topology is native Hypercurve geometry. The wrapper adds only
/// PCB-owned metadata, retained parser facts, and lossy report projections.
/// Queries check retained source failures and evaluate under STRICT. Export
/// with [`Self::try_into_native`] when the caller will own subsequent policy.
/// Clones share successful component and report views, including results
/// first computed after cloning. Replacing the native region detaches the
/// changed owner. Each query checks the current source and work budget.
///
/// Native geometry is not implicitly accessible through this wrapper:
/// ```compile_fail
/// fn unchecked(region: &hyperdrc::PcbRegion) {
///     let _ = region.filled_area();
/// }
/// ```
#[derive(Clone, Debug)]
pub struct PcbRegion {
    /// Native material owner, or an empty placeholder guarded by a construction failure.
    region: Arc<CurveRegion2>,
    /// Caller label for diagnostics, independent of geometric identity.
    metadata: Option<LayerMetadata>,
    /// Optional certified source extrema in min X, min Y, max X, max Y order.
    exact_bounds: Option<[Scalar; 4]>,
    /// Whether any source ring contained a nonfinite report coordinate.
    had_non_finite_input: bool,
    /// Retained source or budget failure that prevents use of the placeholder.
    exact_construction_error: Option<Arc<ConstructionFailure>>,
    /// Per-input views shared by clones until the authoritative region changes.
    views: Arc<RegionViews>,
    /// Flattened authored leaves for reports. These profiles may overlap.
    /// Share the reserved vector directly. Converting to an Arc slice
    /// would allocate the entire variable-length payload a second time.
    finite_projection_sources: Option<Arc<Vec<PcbRegion>>>,
}

/// Diagnostic shared by clones of an unusable owner. A checked query
/// supplies its own operation and label while preserving the root cause.
#[derive(Debug)]
struct ConstructionFailure {
    /// Original construction context, including any nested operation.
    detail: String,
    /// Underlying error when the constructor could identify it.
    cause: Option<PcbGeometryCause>,
}

/// Successful views of one immutable input. Component-derived polygons
/// share their native components across clones. Authored and aggregate
/// reports retain their original polygon identities instead. Metadata and
/// construction failures belong to the requesting wrapper.
#[derive(Debug, Default)]
struct RegionViews {
    /// Original profiles, including unavailable drawings, or a successful
    /// generated projection. Check retained report failures before publication.
    finite_projection: OnceLock<MultiPolygon<f64>>,
    /// Native components can be available even when finite projection fails.
    exact_component_regions: OnceLock<Vec<Arc<CurveRegion2>>>,
}

/// Underlying failure retained when a PCB operation can identify its cause.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PcbGeometryCause {
    /// A required point marker could not be rounded to finite binary64.
    ReportCoordinate {
        /// Position in the source pair, zero for X and one for Y.
        axis: usize,
        /// Original rounding or refinement failure.
        problem: hyperreal::Problem,
    },
    /// The exact area of the stored drawing has no finite rounded result.
    ReportArea(
        /// Original binary64 conversion failure.
        hyperreal::Problem,
    ),
    /// Capacity overflow or allocator refusal while preparing a geometry buffer.
    Reservation(
        /// Original reservation failure, before publishing any partial buffer.
        std::collections::TryReserveError,
    ),
}

/// Geometry operation or required report that could not be certified for a PCB check.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PcbGeometryUncertainty {
    /// Stable operation family.
    pub operation: String,
    /// Caller-owned layer or source name, when attached to the region.
    pub source: Option<String>,
    /// Typed source for point and area conversion or buffer reservation.
    /// Other engine failures can supply only a diagnostic.
    pub cause: Option<PcbGeometryCause>,
    /// Geometry-engine explanation retained for review.
    pub detail: String,
}

impl Display for PcbGeometryUncertainty {
    /// Identify the operation, optional layer and reason certification failed.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match &self.source {
            Some(source) => write!(
                formatter,
                "{} for {source} could not be certified: {}",
                self.operation, self.detail
            ),
            None => write!(
                formatter,
                "{} could not be certified: {}",
                self.operation, self.detail
            ),
        }
    }
}

impl std::error::Error for PcbGeometryUncertainty {
    /// Expose the underlying failure independently of its layer and diagnostic.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self.cause.as_ref()? {
            PcbGeometryCause::ReportCoordinate { problem, .. }
            | PcbGeometryCause::ReportArea(problem) => Some(problem),
            PcbGeometryCause::Reservation(error) => Some(error),
        }
    }
}

impl PcbRegion {
    /// Attach PCB layer metadata to a native filled region.
    pub fn new(region: CurveRegion2, metadata: Option<LayerMetadata>) -> Self {
        Self::new_shared(Arc::new(region), metadata)
    }

    /// Share native material with a new label and empty caches. The caller
    /// must check source failures before discarding any prior wrapper.
    pub(crate) fn new_shared(region: Arc<CurveRegion2>, metadata: Option<LayerMetadata>) -> Self {
        Self {
            region,
            metadata,
            exact_bounds: None,
            had_non_finite_input: false,
            exact_construction_error: None,
            views: Arc::default(),
            finite_projection_sources: None,
        }
    }

    /// Return the authored occurrences that a parent aggregate must retain.
    /// A leaf contributes itself even if another owner has identical material.
    fn report_sources(&self) -> &[Self] {
        self.finite_projection_sources
            .as_deref()
            .map_or_else(|| std::slice::from_ref(self), Vec::as_slice)
    }

    /// Attach validated owners to their native aggregate. A singleton
    /// reuses its native material and caches under the new label.
    /// Otherwise reserve the flattened source list before copying leaves.
    /// Metadata clones and the fixed-size shared owner allocate separately.
    pub(crate) fn new_aggregate(
        region: Arc<CurveRegion2>,
        metadata: Option<LayerMetadata>,
        sources: &[&Self],
    ) -> Result<Self, PcbGeometryUncertainty> {
        if let [source] = sources {
            let mut result = Self::clone(source);
            result.metadata = metadata;
            return Ok(result);
        }
        let mut result = Self::new_shared(region, metadata);
        if !sources.is_empty() {
            let op = "aggregate-sources";
            let label = result.metadata.as_ref().map(|layer| layer.name.as_str());
            let count = sources.iter().try_fold(0usize, |count, source| {
                count
                    .checked_add(source.report_sources().len())
                    .ok_or_else(|| {
                        operations::failure(op, label, "source occurrence count overflow")
                    })
            })?;
            let mut leaves = operations::buffer(count, op, label)?;
            for source in sources {
                result.had_non_finite_input |= source.had_non_finite_input;
                leaves.extend_from_slice(source.report_sources());
            }
            result.finite_projection_sources = Some(Arc::new(leaves));
        }
        Ok(result)
    }

    /// Retain optional exact bounds and source profiles independently of drawing validity.
    /// The conversion caller must attach any failure before returning a placeholder.
    pub(crate) fn new_with_exact_bounds_and_projection(
        region: Arc<CurveRegion2>,
        metadata: Option<LayerMetadata>,
        exact_bounds: Option<[Scalar; 4]>,
        had_non_finite_input: bool,
        finite_projection: Option<MultiPolygon<f64>>,
    ) -> Self {
        let projection = OnceLock::new();
        if let Some(finite_projection) = finite_projection {
            let _ = projection.set(finite_projection);
        }
        Self {
            region,
            metadata,
            exact_bounds,
            had_non_finite_input,
            exact_construction_error: None,
            views: Arc::new(RegionViews {
                finite_projection: projection,
                ..Default::default()
            }),
            finite_projection_sources: None,
        }
    }

    /// Borrow retained source extrema without computing missing bounds or checking source validity.
    pub(crate) fn exact_bounds(&self) -> Option<&[Scalar; 4]> {
        self.exact_bounds.as_ref()
    }

    /// Report nonfinite input even when no finite view could be retained.
    pub(crate) const fn had_non_finite_input(&self) -> bool {
        self.had_non_finite_input
    }

    /// Borrow the original failure so callers can distinguish unavailable material from empty material.
    fn exact_construction_error(&self) -> Option<&ConstructionFailure> {
        self.exact_construction_error.as_deref()
    }

    /// Mark this owner as unusable for checked queries. Retry construction from the original input.
    pub(crate) fn with_exact_construction_error(mut self, detail: impl Into<String>) -> Self {
        self.exact_construction_error = Some(Arc::new(ConstructionFailure {
            detail: detail.into(),
            cause: None,
        }));
        self
    }

    /// Return the PCB-owned layer metadata.
    pub fn metadata(&self) -> &Option<LayerMetadata> {
        &self.metadata
    }

    /// Import the supported Gerber subset under strict policy and attach the
    /// caller's layer label. Propagate import failures. Only the filled region
    /// is retained, without the importer's string and path channels.
    pub fn from_gerber(
        data: &[u8],
        metadata: Option<LayerMetadata>,
    ) -> Result<Self, csgrs::io::IoError> {
        let (region, _, _) = csgrs::io::gerber::import_gerber(data)?;
        Ok(Self::new(region, metadata))
    }

    /// Reject failed construction with the requested operation and layer name.
    /// A successful check here says nothing about the current work budget.
    fn ensure_constructed(&self, operation: &str) -> Result<(), PcbGeometryUncertainty> {
        match self.exact_construction_error() {
            Some(error) => {
                let mut failure = self.geometry_uncertainty(
                    operation,
                    format!("input exact-region construction failed: {}", error.detail),
                );
                failure.cause.clone_from(&error.cause);
                Err(failure)
            }
            None => Ok(()),
        }
    }

    /// Check inherited normalization before a PCB decision, including an
    /// identity or a cached view. A structurally empty boundary can result
    /// from a qualified collapse. Regularized inputs replay their receipt
    /// without repeating arrangement work.
    fn ensure_exact_geometry(&self, operation: &str) -> Result<(), PcbGeometryUncertainty> {
        self.regularized_geometry(operation).map(drop)
    }

    /// Validate the construction and return the filled-left region under
    /// the caller's active policy. Use the normalized loops when interpreting
    /// topology. The original authored loop count need not agree.
    fn regularized_geometry(
        &self,
        operation: &str,
    ) -> Result<CurveRegion2, PcbGeometryUncertainty> {
        self.ensure_constructed(operation)?;
        self.region
            .regularized_region()
            .map_err(|error| self.geometry_uncertainty(operation, error))
    }

    /// Validate both owners in operand order before applying any empty-set identities.
    fn ensure_binary_exact_geometry(
        &self,
        other: &Self,
        operation: &str,
    ) -> Result<(), PcbGeometryUncertainty> {
        self.ensure_exact_geometry(operation)?;
        other.ensure_exact_geometry(operation)
    }

    /// Capture a displayable engine failure with this operand's label and the failed operation.
    fn geometry_uncertainty(&self, operation: &str, error: impl Display) -> PcbGeometryUncertainty {
        operations::failure(
            operation,
            self.metadata
                .as_ref()
                .map(|metadata| metadata.name.as_str()),
            error,
        )
    }
}

/// Check source validity and work limits around strict native operations.
#[path = "region/operations.rs"]
mod operations;

/// Derive native components, bounds and fallible report views.
#[path = "region/projection.rs"]
mod projection;
/// Request a finite polygon view for reports while retaining native topology.
pub use projection::PcbRegionExt;

/// Metadata carried with [`PcbRegion`] geometry.
#[derive(Clone, Debug)]
pub struct LayerMetadata {
    /// Human-readable source or layer name for diagnostics and reports.
    pub name: String,
}

#[cfg(test)]
#[path = "region/projection_regressions.rs"]
mod projection_regressions;

/// Check strict region operations against exact fixtures and resource limits.
#[cfg(test)]
#[path = "region/operation_regressions.rs"]
mod operation_regressions;

#[cfg(test)]
#[path = "region/handoff_regressions.rs"]
mod handoff_regressions;

/// Check filled-area decisions independently of finite report views.
#[cfg(test)]
#[path = "region/area_regressions.rs"]
mod area_regressions;

#[cfg(test)]
#[path = "region/bounds_regressions.rs"]
mod bounds_regressions;

#[cfg(test)]
/// Shared terminal-policy witnesses and timing support for regression tests.
pub(crate) mod test_support {
    use std::time::Duration;

    use hyperreal::Real;

    /// Trigger the enclosing zero-work budget with a quintic isolation request.
    /// Accept only the typed exhaustion blocker so unrelated errors cannot
    /// satisfy downstream cache, uncertainty and retry regressions.
    pub(crate) fn deny_refinement() {
        let polynomial = hypercurve::BezierParameterPolynomial::try_new_power_basis(
            [-36, 1368, -11034, 31728, -38280, 16620]
                .into_iter()
                .map(Real::from)
                .collect(),
        )
        .unwrap();
        assert!(matches!(
            polynomial.isolate_unit_interval_roots(),
            Err(hypercurve::ExactCurveError::Blocked(blocker))
                if blocker.reason() == hypercurve::UncertaintyReason::BudgetExhausted
        ));
    }

    /// Retain the previous fixture as a certified zero, then exercise terminal
    /// policy with the independent sine addition identity. The exact mathematical
    /// value remains zero; the latter identity is outside the admitted normal form.
    pub(crate) fn terminal_zero(proved_zero: Real) -> Real {
        assert_eq!(
            proved_zero.exact_rational_normal_form(),
            Some(hyperreal::Rational::zero())
        );
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        assert!(matches!(
            hyperlimit::compare_reals(&zero, &Real::zero(), hyperlimit::PredicatePolicy::STRICT),
            hyperlimit::PredicateOutcome::Unknown { .. }
        ));
        zero
    }

    #[cfg(not(any(target_os = "android", target_os = "linux")))]
    use std::time::Instant;

    /// Measure the calling thread's CPU time on Linux and Android. Elsewhere
    /// measure monotonic elapsed time, including time descheduled.
    pub(crate) struct PerformanceTimer {
        /// Clock reading captured at the start of the measurement.
        started: Duration,
    }

    impl PerformanceTimer {
        /// Start a measurement on the thread that will read the result.
        pub(crate) fn now() -> Self {
            Self {
                started: performance_clock(),
            }
        }

        /// Subtract the initial reading, clamping a backwards difference to zero.
        pub(crate) fn elapsed(&self) -> Duration {
            performance_clock().saturating_sub(self.started)
        }
    }

    /// Read thread CPU time on Linux and Android, panicking on clock failure
    /// or an unrepresentable reading. Other targets share a first-use epoch.
    fn performance_clock() -> Duration {
        #[cfg(any(target_os = "android", target_os = "linux"))]
        {
            let mut value = std::mem::MaybeUninit::<libc::timespec>::uninit();
            // SAFETY: `clock_gettime` initializes the pointed-to `timespec` on success.
            let status =
                unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, value.as_mut_ptr()) };
            assert_eq!(status, 0, "thread CPU clock should be available");
            // SAFETY: successful `clock_gettime` initialized `value` above.
            let value = unsafe { value.assume_init() };
            Duration::new(
                u64::try_from(value.tv_sec).expect("thread CPU seconds must be nonnegative"),
                u32::try_from(value.tv_nsec).expect("thread CPU nanoseconds must fit u32"),
            )
        }

        #[cfg(not(any(target_os = "android", target_os = "linux")))]
        {
            /// Share a monotonic origin across test threads on targets that measure
            /// elapsed time from the first clock read.
            static START: std::sync::OnceLock<Instant> = std::sync::OnceLock::new();
            START.get_or_init(Instant::now).elapsed()
        }
    }
}

#[cfg(test)]
/// Run large fixture timing checks when the corresponding archives are present.
mod zz_complex_project_performance_tests {
    #[test]
    /// Check the Gerber package smoke suite against its wall-clock limit.
    fn gerber_package_completes_smoke_check_suite() {
        crate::app::tests::gerber_smoke_suite(std::path::Path::new(env!("CARGO_MANIFEST_DIR")));
    }

    #[test]
    /// Check the KiCad smoke suite using the platform's test timer.
    fn kicad_board_completes_smoke_check_suite() {
        crate::app::tests::complex_project_zip_kicad_board_completes_smoke_check_suite();
    }

    #[test]
    /// Time neck-width checks on the loaded front and back copper layers.
    fn min_copper_neck_width_completes_on_copper_layers() {
        crate::checks::layer::tests::min_copper_neck_width_completes_on_complex_project_copper_layers();
    }
}

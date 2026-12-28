//! Parse command-line inputs and select a readiness plan for [`crate::run`].
//!
//! Parsing checks option syntax and scalar spelling. Loading the files,
//! inferring layer roles, checking indices and resolving rules happen at run
//! time. A successful parse alone says nothing about manufacturability.
//! Inspect inputs, diagnostics and coverage together. Missing targets can
//! yield inapplicable checks. An incomplete layer pairing can leave coverage
//! uncertain even if another side was checked successfully.
//!
//! Single-layer width, text height, mask island, acute copper corner and
//! copper-to-outline checks can use generic Gerber artwork when the requested
//! role is absent. This fallback excludes recognized roles and individual
//! layer assignments. Explicit pairs independently select their two inputs.

use std::path::PathBuf;
use std::str::FromStr;

use clap::{Parser, ValueEnum};

use crate::Scalar;

/// Exact rule value supplied as an integer, decimal, fraction or scientific literal.
///
/// Parsing trims surrounding whitespace and accepts the syntax of [`Scalar`].
/// For example, `0.1` and `1/10` denote the same value. Derived equality
/// compares the original text, including whitespace. Large exponents can
/// remain lazy and parsing supplies no total work or memory bound.
///
/// Clap requires parsed argument values to be thread-safe, while
/// `hyperreal::Real` intentionally contains local refinement caches. Keep the
/// validated spelling at this I/O edge and rebuild the scalar for rule resolution.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct ScalarArg(
    /// Original spelling retained for a second parse on the evaluating thread.
    String,
);

impl ScalarArg {
    /// Parse the validated spelling again without passing through floating point.
    ///
    /// The private field can only be initialized by the same scalar parser.
    pub fn to_scalar(&self) -> Scalar {
        crate::scalar::parse_source_scalar(&self.0)
            .expect("ScalarArg is validated when parsed by clap")
    }
}

impl FromStr for ScalarArg {
    /// Diagnostic including the rejected spelling and Hyperreal failure category.
    type Err = String;

    /// Validate syntax and arithmetic construction before retaining the token.
    /// Signs and magnitudes are independent of any rule-specific restrictions.
    fn from_str(token: &str) -> Result<Self, Self::Err> {
        crate::scalar::parse_source_value(token)
            .map(|_| Self(token.to_string()))
            .map_err(|problem| {
                format!(
                    "expected an integer, decimal, fraction or scientific literal, got {token:?} ({problem})"
                )
            })
    }
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, ValueEnum)]
/// Select a readiness check by its kebab-case command-line name.
///
/// Many checks infer roles from names, pads or layer metadata. A proximity
/// test can support layout review without establishing electrical behavior,
/// process qualification or safety compliance. File-based runs mark checks
/// requiring retained native authoring intent as inapplicable.
/// See [`DEFAULT_CHECKS`] for the fallback plan.
pub enum Check {
    /// Offset each mask island and flag intersections with neighboring mask geometry.
    MaskIslandKeepout,
    /// Find shared copper area in layer pairs, using IPC-D-356 evidence when available.
    CopperOverlap,
    /// Flag copper outside the board outline inset by the clearance distance.
    BoardEdgeClearance,
    /// Check clearance around nested outline contours treated as cutouts.
    BoardOutlineCutoutClearance,
    /// Warn on a missing KiCad outline or no outline profile above the area cutoff.
    BoardOutlineSanity,
    /// Flag multiple outline profiles above the area cutoff, including overlaps.
    BoardOutlineFragments,
    /// Check for crossings between edges of an outline contour.
    BoardOutlineSelfIntersectionReadiness,
    /// Identify sharp inside corners for routing review.
    BoardOutlineNotchReadiness,
    /// Look for repeated contours in the board profile.
    BoardOutlineDuplicateReadiness,
    /// Flag contours inside other contours for cutout review.
    BoardOutlineNestingReadiness,
    /// Find paste outside the copper expanded by the allowed tolerance.
    PasteOverhang,
    /// Find copper left uncovered by paste apertures.
    PasteApertureCoverage,
    /// Compare the union area of qualifying apertures with each copper island's area.
    PasteApertureRatio,
    /// Flag large copper islands with one high-coverage aperture for paste reduction.
    ThermalPadPasteWindowpaneReadiness,
    /// Compare aperture area with stencil wall area to screen for poor release.
    StencilAreaRatioReadiness,
    /// Flag elongated paste apertures by their bounding dimensions.
    PasteApertureAspectRatioReadiness,
    /// Compare paste ratios on neighboring small islands for tombstone risk.
    TombstonePasteImbalanceReadiness,
    /// Find paste over via openings that may wick solder.
    PasteViaExposureReadiness,
    /// Check the shorter bounding dimension of each paste aperture.
    MinimumPasteAperture,
    /// Look for aperture gaps below the minimum width.
    PasteApertureSpacing,
    /// Find paste outside mask openings paired through the same copper layer.
    PasteMaskAlignment,
    /// Report copper intersecting solder mask openings.
    ExposedCopper,
    /// Find copper left uncovered by the specified openings.
    SolderMaskOpeningCoverage,
    /// Compare the union area of qualifying mask openings with each copper island's area.
    SolderMaskOpeningRatioReadiness,
    /// Check that mask openings cover copper expanded by the required relief.
    SolderMaskAnnularRingReadiness,
    /// Flag mask openings beyond the permitted copper expansion.
    SolderMaskExpansion,
    /// Identify covered copper too close to a mask opening.
    SolderMaskOverlapClearance,
    /// Find openings outside the inset board profile.
    SolderMaskBoardEdgeClearance,
    /// Find legend ink overlapping paired blocker geometry.
    SilkscreenOverlap,
    /// Check the gap between legend ink and paired blockers.
    SilkscreenClearance,
    /// Flag legend ink outside the inset board profile.
    SilkscreenBoardEdgeClearance,
    /// Identify legend features lost during a minimum-width morphological opening.
    SilkscreenMinWidth,
    /// Estimate marking height from each island's longer bounding dimension.
    SilkscreenTextHeightReadiness,
    /// Use morphological opening to detect narrow copper connections.
    MinCopperNeck,
    /// Flag positive copper boundary angles below the limit using native tangents.
    AcidTrap,
    /// Screen same-net trace anchors from the midpoint of their overlap bounds.
    AcidTrapTraceJunction,
    /// Screen layers for invalid geometry, area, tiny or narrow features and duplicates.
    LayerSanity,
    /// Compare the largest and smallest selected copper areas.
    CopperBalance,
    /// Compare copper density across layers in local windows.
    LocalCopperDensityReadiness,
    /// Report geometry on mechanical or user layers for review.
    MechanicalLayerGeometry,
    /// Check mask features against the minimum web width.
    SolderMaskSliver,
    /// Check the shorter bounding dimension of each mask opening.
    MinimumMaskOpening,
    /// Look for insufficient mask bridges between openings.
    SolderMaskOpeningSpacing,
    /// Check nominal copper ring width around plated holes.
    AnnularRing,
    /// Flag rings that pass nominally but fail after registration tolerance.
    AnnularRingTolerance,
    /// Compare drill plating with nearby copper and net evidence.
    PlatingIntent,
    /// Compare non-plated drill diameters with the minimum cutter width.
    RoutedSlotReadiness,
    /// Flag plated holes crossing the outline for edge-plating review.
    CastellationIntent,
    /// Check the diameter of plated holes crossing the outline.
    CastellationHoleReadiness,
    /// Find via copper overlapping same-net pads for fill or tenting review.
    ViaInPadReadiness,
    /// Check drill keepouts for intersections with copper.
    DrillToCopperClearance,
    /// Check drill edges against the board outline clearance.
    BoardOutlineDrillClearance,
    /// Compare edge gaps between drills with the required clearance.
    DrillSpacing,
    /// Compare board thickness to drill diameter and flag nonpositive diameters.
    DrillAspectRatio,
    /// Compare drill evidence across KiCad, Excellon and IPC-D-356 inputs.
    DrillTableConsistency,
    /// Compare the shorter bounding dimension of KiCad copper with the minimum.
    CopperWidthReadiness,
    /// Find KiCad copper still lacking a net after annotation.
    CopperNetIntent,
    /// Flag narrow same-net segment overlaps with pads or vias above the area limit.
    TeardropReadiness,
    /// Find same-net connections to zones for thermal relief review.
    ThermalReliefReadiness,
    /// Look for non-plated holes intersecting copper zones.
    PlaneClearanceReadiness,
    /// Identify KiCad copper extending outside the board.
    BoardEdgeExposure,
    /// Check likely high-speed nets near the board edge.
    HighSpeedEdgeReadiness,
    /// Flag copper in the edge clearance band without inferred edge intent.
    EdgeCopperPullbackReadiness,
    /// Flag likely high-voltage nets near the board edge.
    HighVoltageEdgeReadiness,
    /// Find likely high-speed nets spanning layers without a same-net via.
    ControlledImpedanceReadiness,
    /// Look for missing pair sides or inconsistent routing layers.
    DifferentialPairReadiness,
    /// Flag inferred pair sides whose nearest spacing is too large.
    DifferentialPairSpacingReadiness,
    /// Screen estimated differential trace widths against the minimum.
    DifferentialPairWidthReadiness,
    /// Look for long narrow segments on inferred pairs.
    DifferentialPairNeckdownReadiness,
    /// Compare estimated routed lengths of the two pair sides.
    DifferentialPairSkewReadiness,
    /// Check spacing between distinct inferred pairs on a layer.
    DifferentialPairToPairSpacingReadiness,
    /// Look for a nearby opposite-side via at each pair transition.
    DifferentialPairViaProximityReadiness,
    /// Look for ground stitching vias near pair transitions.
    DifferentialPairViaReturnReadiness,
    /// Compare via counts and layer sets on the two sides.
    DifferentialPairViaSymmetryReadiness,
    /// Look for same-layer ground copper near each pair side.
    DifferentialPairReturnReadiness,
    /// Flag likely high-speed routing without a ground zone on selected layers.
    ReferencePlaneReadiness,
    /// Find high-speed copper lacking projected ground-zone coverage.
    ReferencePlaneVoidReadiness,
    /// Flag high-speed segments crossing separated ground-zone islands.
    SplitPlaneCrossingReadiness,
    /// Look for nearby same-layer ground along likely high-speed routes.
    ReturnPathProximityReadiness,
    /// Find zones without a nearby same-net pad, via or trace.
    OrphanedZoneReadiness,
    /// Look for disconnected groups of same-net copper on a layer.
    SameNetIslandReadiness,
    /// Flag non-plated holes or slots intersecting routed copper.
    SameNetDrillBreakReadiness,
    /// Find overlapping copper on different nets on the same layer.
    DifferentNetShortReadiness,
    /// Look for ground stitching vias near high-speed transitions.
    ReturnPathReadiness,
    /// Flag likely high-current nets spanning layers with few vias.
    HighCurrentReadiness,
    /// Identify isolated vias within a high-current net's via array.
    PowerViaArrayReadiness,
    /// Look for a same-layer ground boundary within twice the net clearance of a power via.
    PowerViaReturnReadiness,
    /// Check the number of same-net vias serving a power or thermal zone.
    ThermalViaReadiness,
    /// Check the spread of same-net vias serving a power or thermal zone.
    ThermalViaDistributionReadiness,
    /// Look for a same-net zone on likely high-current routes.
    PowerPlaneReadiness,
    /// Compare the shorter envelope span of power-like copper with the preferred width.
    HighCurrentNeckReadiness,
    /// Check same-layer power pad support by pours, two vias or a wide segment.
    PowerPadEntryReadiness,
    /// Check separation of likely high-voltage copper from other nets.
    VoltageClearanceReadiness,
    /// Check likely high-voltage nets against earth or chassis copper.
    ProtectiveEarthSpacingReadiness,
    /// Find unrelated copper near likely surge or fuse protection nets.
    SurgeProtectionKeepoutReadiness,
    /// Check spacing between inferred sensitive and noisy nets.
    SensitiveNetSpacingReadiness,
    /// Look for ground copper near sensitive nets on the same layer.
    SensitiveReturnReadiness,
    /// Flag sensitive copper near digital routes without nearby ground guarding.
    MixedSignalPartitionReadiness,
    /// Check RF and antenna nets against neighboring non-ground nets.
    RfKeepoutReadiness,
    /// Flag other copper within an inferred antenna keepout.
    AntennaCopperKeepoutReadiness,
    /// Look for same-layer ground vias near RF or antenna copper.
    RfViaFenceReadiness,
    /// Look for ground stitching vias near chassis or shield nets.
    ChassisStitchingReadiness,
    /// Check edge-adjacent high-speed and RF routes for ground stitching.
    EdgeStitchingReadiness,
    /// Flag vias on likely card-edge contact nets.
    GoldFingerReadiness,
    /// Find likely card-edge contacts too far from the outline.
    GoldFingerEdgeReadiness,
    /// Check gaps between likely card-edge contacts on different nets.
    GoldFingerSpacingReadiness,
    /// Look for drill keepouts intersecting likely card-edge contacts.
    GoldFingerDrillKeepoutReadiness,
    /// Use component pads to screen assembly clearance at the board edge.
    ComponentEdgeClearanceReadiness,
    /// Check component pads against non-plated hole keepouts.
    ComponentHoleClearanceReadiness,
    /// Use large same-side pads to screen component spacing.
    ComponentSpacingReadiness,
    /// Check rework space around likely connector pads.
    ConnectorReworkClearanceReadiness,
    /// Compare copper area in likely two-terminal pad pairs.
    PadPairAsymmetryReadiness,
    /// Look for ground near connector signals at the board edge.
    ConnectorReturnPathReadiness,
    /// Check power pads and vias for nearby ground as a decoupling proxy.
    DecouplingProximityReadiness,
    /// Look for nearby protection copper at likely exposed connector signals.
    EsdProtectionReadiness,
    /// Look for return copper near likely ESD clamps.
    EsdReturnPathReadiness,
    /// Check neighboring copper around likely switching nodes.
    SwitchNodeKeepoutReadiness,
    /// Flag copper from other nets near inductor or switching nets.
    InductorCopperKeepoutReadiness,
    /// Look for IPC-D-356 records for critical KiCad nets.
    TestpointCoverageReadiness,
    /// Screen IPC-D-356 targets for probe diameter and access.
    TestpointAccessibilityReadiness,
    /// Check probe keepouts against unrelated KiCad copper.
    TestpointCopperClearanceReadiness,
    /// Review count and edge clearance of likely non-plated tooling holes.
    ToolingHoleReadiness,
    /// Check suspected breakaway drills for size and neighboring holes.
    MouseBiteReadiness,
    /// Review inferred alignment marks by layer and edge clearance.
    FiducialReadiness,
    /// Look for local alignment marks near dense pad clusters.
    LocalFiducialReadiness,
    /// Check same-layer clearance around likely alignment marks.
    FiducialKeepoutReadiness,
    /// Look for nearby escape vias at dense pad clusters.
    DensePadEscapeReadiness,
    /// Check via spacing around dense pads for escape routing.
    DensePadViaSpacingReadiness,
    /// Compare gaps in dense pad clusters with the required mask web.
    DensePadMaskBridgeReadiness,
    /// Check nearby pads around likely wave or selective solder holes.
    SelectiveWaveSolderKeepoutReadiness,
    /// Review insertion clearance around likely press-fit connector holes.
    PressFitKeepoutReadiness,
    /// Check nearby pads around likely coating exclusions.
    ConformalCoatingKeepoutReadiness,
    /// Look for same-net vias in large thermal pads.
    ThermalPadViaReadiness,
    /// Look for same-net zones near heat sources or power copper.
    ThermalCopperAreaReadiness,
    /// Check likely hot features against neighboring non-ground copper.
    HotComponentSpacingReadiness,
    /// Screen hot copper against mechanical hole keepouts.
    ThermalMechanicalKeepoutReadiness,
    /// Look for earth or ground copper near non-plated mounting holes.
    MountingHoleGroundingReadiness,
    /// Find non-ground copper inside likely mounting hardware keepouts.
    MountingHoleCopperKeepoutReadiness,
    /// Check screw and washer keepouts against the board outline.
    MountingHoleEdgeClearanceReadiness,
    /// Check large plated holes for ground or chassis bonding intent.
    MountingHolePlatingIntentReadiness,
    /// Flag a single mounting hole or a group with limited spread.
    MountingHoleDistributionReadiness,
    /// Check edge gaps between likely mounting holes.
    MountingHoleSpacingReadiness,
    /// Check panel and rout graphics for proximity to a board outline.
    PanelFeatureOutlineReadiness,
    /// Flag copper reaching the outline for edge-plating review.
    EdgePlatingIntentReadiness,
    /// Check edge gaps between plated holes at the board edge.
    CastellationPitchReadiness,
    /// Check same-layer clearance between KiCad features on different nets.
    DifferentNetSpacing,
    /// Screen cross-layer copper proximity under registration tolerance.
    LayerRegistrationTolerance,
    /// Check copper clearance from panel graphics and drill keepouts.
    PanelizationClearance,
    /// Match IPC-D-356 records to nearby KiCad copper.
    Ipc356Coverage,
    /// Compare IPC-D-356 drill diameters with nearby drill evidence.
    Ipc356DrillDiameter,
    /// Review Excellon diagnostics and unit consistency across files.
    ExcellonReadiness,
    /// Review package roles, metadata, completeness and freshness.
    FileManifestReadiness,
    /// Cross-check production tables, release notes and drawings.
    ProductionArtifactReadiness,
    /// Compare the declared stackup with configured and parsed copper layers.
    StackupReadiness,
    /// Review net-class assignments, widths, layer use and via constraints.
    NetConstraintReadiness,
    /// Check native authoring keepouts. File inputs lack this intent.
    AuthoredKeepoutReadiness,
    /// Review native routed slots. File inputs lack this intent.
    AuthoredRoutedSlotReadiness,
    /// Review native component envelopes and collisions. File inputs lack this intent.
    AuthoredComponentReadiness,
    /// Review native functional roles and endpoints. File inputs lack this intent.
    AuthoredFunctionalRoleReadiness,
    /// Audit waiver scope and metadata once after matching to prevent self-suppression.
    WaiverGovernance,
}

impl Check {
    /// Return the selected command-line name used for coverage and plan identity.
    /// Individual findings can have more specific identifiers.
    pub fn slug(self) -> String {
        self.to_possible_value()
            .expect("every HyperDRC check has a clap value")
            .get_name()
            .to_owned()
    }
}

/// Ordered plan used by [`crate::run`] when no checks were supplied and
/// returned by [`crate::default_checks`] for native callers. Each selectable
/// check occurs once. Explicit selections replace this plan and can repeat.
pub const DEFAULT_CHECKS: &[Check] = &[
    Check::MaskIslandKeepout,
    Check::CopperOverlap,
    Check::BoardEdgeClearance,
    Check::BoardOutlineCutoutClearance,
    Check::BoardOutlineSanity,
    Check::BoardOutlineFragments,
    Check::BoardOutlineSelfIntersectionReadiness,
    Check::BoardOutlineNotchReadiness,
    Check::BoardOutlineDuplicateReadiness,
    Check::BoardOutlineNestingReadiness,
    Check::PasteOverhang,
    Check::PasteApertureCoverage,
    Check::PasteApertureRatio,
    Check::ThermalPadPasteWindowpaneReadiness,
    Check::StencilAreaRatioReadiness,
    Check::PasteApertureAspectRatioReadiness,
    Check::TombstonePasteImbalanceReadiness,
    Check::PasteViaExposureReadiness,
    Check::MinimumPasteAperture,
    Check::PasteApertureSpacing,
    Check::PasteMaskAlignment,
    Check::ExposedCopper,
    Check::SolderMaskOpeningCoverage,
    Check::SolderMaskOpeningRatioReadiness,
    Check::SolderMaskAnnularRingReadiness,
    Check::SolderMaskExpansion,
    Check::SolderMaskOverlapClearance,
    Check::SolderMaskBoardEdgeClearance,
    Check::SilkscreenOverlap,
    Check::SilkscreenClearance,
    Check::SilkscreenBoardEdgeClearance,
    Check::SilkscreenMinWidth,
    Check::SilkscreenTextHeightReadiness,
    Check::MinCopperNeck,
    Check::AcidTrap,
    Check::AcidTrapTraceJunction,
    Check::LayerSanity,
    Check::CopperBalance,
    Check::LocalCopperDensityReadiness,
    Check::MechanicalLayerGeometry,
    Check::SolderMaskSliver,
    Check::MinimumMaskOpening,
    Check::SolderMaskOpeningSpacing,
    Check::AnnularRing,
    Check::AnnularRingTolerance,
    Check::PlatingIntent,
    Check::RoutedSlotReadiness,
    Check::CastellationIntent,
    Check::CastellationHoleReadiness,
    Check::ViaInPadReadiness,
    Check::DrillToCopperClearance,
    Check::BoardOutlineDrillClearance,
    Check::DrillSpacing,
    Check::DrillAspectRatio,
    Check::DrillTableConsistency,
    Check::CopperWidthReadiness,
    Check::CopperNetIntent,
    Check::TeardropReadiness,
    Check::ThermalReliefReadiness,
    Check::PlaneClearanceReadiness,
    Check::BoardEdgeExposure,
    Check::HighSpeedEdgeReadiness,
    Check::EdgeCopperPullbackReadiness,
    Check::HighVoltageEdgeReadiness,
    Check::ControlledImpedanceReadiness,
    Check::DifferentialPairReadiness,
    Check::DifferentialPairSpacingReadiness,
    Check::DifferentialPairWidthReadiness,
    Check::DifferentialPairNeckdownReadiness,
    Check::DifferentialPairSkewReadiness,
    Check::DifferentialPairToPairSpacingReadiness,
    Check::DifferentialPairViaProximityReadiness,
    Check::DifferentialPairViaReturnReadiness,
    Check::DifferentialPairViaSymmetryReadiness,
    Check::DifferentialPairReturnReadiness,
    Check::ReferencePlaneReadiness,
    Check::ReferencePlaneVoidReadiness,
    Check::SplitPlaneCrossingReadiness,
    Check::ReturnPathProximityReadiness,
    Check::OrphanedZoneReadiness,
    Check::SameNetIslandReadiness,
    Check::SameNetDrillBreakReadiness,
    Check::DifferentNetShortReadiness,
    Check::ReturnPathReadiness,
    Check::HighCurrentReadiness,
    Check::PowerViaArrayReadiness,
    Check::PowerViaReturnReadiness,
    Check::ThermalViaReadiness,
    Check::ThermalViaDistributionReadiness,
    Check::PowerPlaneReadiness,
    Check::HighCurrentNeckReadiness,
    Check::PowerPadEntryReadiness,
    Check::VoltageClearanceReadiness,
    Check::ProtectiveEarthSpacingReadiness,
    Check::SurgeProtectionKeepoutReadiness,
    Check::SensitiveNetSpacingReadiness,
    Check::SensitiveReturnReadiness,
    Check::MixedSignalPartitionReadiness,
    Check::RfKeepoutReadiness,
    Check::AntennaCopperKeepoutReadiness,
    Check::RfViaFenceReadiness,
    Check::ChassisStitchingReadiness,
    Check::EdgeStitchingReadiness,
    Check::GoldFingerReadiness,
    Check::GoldFingerEdgeReadiness,
    Check::GoldFingerSpacingReadiness,
    Check::GoldFingerDrillKeepoutReadiness,
    Check::ComponentEdgeClearanceReadiness,
    Check::ComponentHoleClearanceReadiness,
    Check::ComponentSpacingReadiness,
    Check::ConnectorReworkClearanceReadiness,
    Check::PadPairAsymmetryReadiness,
    Check::ConnectorReturnPathReadiness,
    Check::DecouplingProximityReadiness,
    Check::EsdProtectionReadiness,
    Check::EsdReturnPathReadiness,
    Check::SwitchNodeKeepoutReadiness,
    Check::InductorCopperKeepoutReadiness,
    Check::TestpointCoverageReadiness,
    Check::TestpointAccessibilityReadiness,
    Check::TestpointCopperClearanceReadiness,
    Check::ToolingHoleReadiness,
    Check::MouseBiteReadiness,
    Check::FiducialReadiness,
    Check::LocalFiducialReadiness,
    Check::FiducialKeepoutReadiness,
    Check::DensePadEscapeReadiness,
    Check::DensePadViaSpacingReadiness,
    Check::DensePadMaskBridgeReadiness,
    Check::SelectiveWaveSolderKeepoutReadiness,
    Check::PressFitKeepoutReadiness,
    Check::ConformalCoatingKeepoutReadiness,
    Check::ThermalPadViaReadiness,
    Check::ThermalCopperAreaReadiness,
    Check::HotComponentSpacingReadiness,
    Check::ThermalMechanicalKeepoutReadiness,
    Check::MountingHoleGroundingReadiness,
    Check::MountingHoleCopperKeepoutReadiness,
    Check::MountingHoleEdgeClearanceReadiness,
    Check::MountingHolePlatingIntentReadiness,
    Check::MountingHoleDistributionReadiness,
    Check::MountingHoleSpacingReadiness,
    Check::PanelFeatureOutlineReadiness,
    Check::EdgePlatingIntentReadiness,
    Check::CastellationPitchReadiness,
    Check::DifferentNetSpacing,
    Check::LayerRegistrationTolerance,
    Check::PanelizationClearance,
    Check::Ipc356Coverage,
    Check::Ipc356DrillDiameter,
    Check::ExcellonReadiness,
    Check::FileManifestReadiness,
    Check::ProductionArtifactReadiness,
    Check::StackupReadiness,
    Check::NetConstraintReadiness,
    Check::AuthoredKeepoutReadiness,
    Check::AuthoredRoutedSlotReadiness,
    Check::AuthoredComponentReadiness,
    Check::AuthoredFunctionalRoleReadiness,
    Check::WaiverGovernance,
];

#[derive(Copy, Clone, Debug, Eq, PartialEq, ValueEnum)]
/// Choose the report printed to standard output. Additional files are independent.
pub enum OutputFormat {
    /// Print a human-readable summary and finding details.
    Text,
    /// Serialize the report, including ordered check coverage and waived findings.
    Json,
    /// Build newline-delimited run, input, diagnostic and finding records in memory.
    Jsonl,
    /// Map active finding geometry to a GeoJSON feature collection.
    Geojson,
    /// Emit SARIF 2.1.0 with board coordinates in result properties.
    Sarif,
    /// Emit one GitHub workflow command per active finding.
    GithubAnnotations,
    /// Render the report as a standalone HTML document.
    Html,
    /// Emit JUnit XML with one failing case per active finding, including warnings.
    Junit,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, ValueEnum)]
/// Select one external conversion sequence for every input in this run.
pub enum ConversionBackend {
    /// Invoke TransJLC once for each input tree.
    Transjlc,
    /// Run the KiCad CLI exports and DRC on each board file.
    KicadCli,
}

#[derive(Copy, Clone, Debug, Eq, PartialEq, ValueEnum)]
/// Source dialect passed to TransJLC. KiCad CLI ignores this choice.
pub enum SourceEda {
    /// Let TransJLC detect the source dialect.
    Auto,
    /// Request the KiCad input dialect.
    Kicad,
    /// Request the JLC input dialect.
    Jlc,
    /// Request the Protel input dialect.
    Protel,
}

impl SourceEda {
    /// Return the lowercase value for the TransJLC `--eda` flag.
    pub fn as_transjlc_arg(self) -> &'static str {
        match self {
            SourceEda::Auto => "auto",
            SourceEda::Kicad => "kicad",
            SourceEda::Jlc => "jlc",
            SourceEda::Protel => "protel",
        }
    }
}

#[derive(Clone, Parser, Debug)]
#[command(author, version, about)]
/// Check board and package inputs and choose where to send findings.
///
/// Supply at least one design or manufacturing input. A waiver file alone is
/// insufficient. Layer indices start at zero in the combined list of direct
/// Gerbers, directories, extracted archives and converter outputs, in that order.
/// Explicit layer selections override inference for the corresponding role.
/// Scalar rules accept an integer, decimal, fraction or scientific literal.
/// Command-line thresholds override the JSON configuration and built-in defaults.
/// Requested files may already exist on disk if a later output fails.
pub struct Cli {
    /// JSON rule configuration file.
    #[arg(long = "config")]
    pub config: Option<PathBuf>,

    /// Gerber files to load as separate layers.
    pub files: Vec<PathBuf>,

    /// Directory containing Gerber files to load as layers. Repeat to merge multiple packages.
    #[arg(long = "gerber-dir")]
    pub gerber_dirs: Vec<PathBuf>,

    /// ZIP, TAR, TAR.GZ, or TGZ manufacturing package archive to extract and check.
    #[arg(long = "package-archive")]
    pub package_archives: Vec<PathBuf>,

    /// TransJLC source directory or KiCad board file. Repeat for multiple conversions.
    #[arg(long = "convert-input")]
    pub conversion_inputs: Vec<PathBuf>,

    /// Converter backend for --convert-input packages.
    #[arg(long = "converter", value_enum, default_value_t = ConversionBackend::Transjlc)]
    pub converter: ConversionBackend,

    /// Base for conversion-0, conversion-1 and subsequent output directories. Use a fresh base per run.
    #[arg(long = "conversion-output-dir", default_value = "hyperdrc-converted")]
    pub conversion_output_dir: PathBuf,

    /// Source dialect passed only to TransJLC.
    #[arg(long = "source-eda", value_enum, default_value_t = SourceEda::Auto)]
    pub source_eda: SourceEda,

    /// Path to the TransJLC executable used by --converter transjlc.
    #[arg(long = "transjlc-bin", default_value = "TransJLC")]
    pub transjlc_bin: PathBuf,

    /// Path to the KiCad CLI executable used by --converter kicad-cli.
    #[arg(long = "kicad-cli-bin", default_value = "kicad-cli")]
    pub kicad_cli_bin: PathBuf,

    /// Request ZIP output from TransJLC.
    #[arg(long = "conversion-zip")]
    pub conversion_zip: bool,

    /// Archive base name passed to TransJLC.
    #[arg(long = "conversion-zip-name", default_value = "Gerber")]
    pub conversion_zip_name: String,

    /// Optional top colorful silkscreen image passed through to TransJLC.
    #[arg(long = "top-color-image")]
    pub top_color_image: Option<PathBuf>,

    /// Optional bottom colorful silkscreen image passed through to TransJLC.
    #[arg(long = "bottom-color-image")]
    pub bottom_color_image: Option<PathBuf>,

    /// Pass one argument to TransJLC or the KiCad Gerber export. Repeat to pass more arguments.
    #[arg(
        long = "conversion-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub conversion_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI drill export.
    #[arg(
        long = "kicad-cli-drill-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_drill_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI position export.
    #[arg(
        long = "kicad-cli-pos-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_pos_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI IPC-D-356 export.
    #[arg(
        long = "kicad-cli-ipcd356-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_ipcd356_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI DRC report generation.
    #[arg(
        long = "kicad-cli-drc-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_drc_args: Vec<String>,

    /// Also export KiCad CLI manufacturing handoff files into the conversion directory.
    #[arg(long = "kicad-cli-handoff-exports")]
    pub kicad_cli_handoff_exports: bool,

    /// Also export KiCad CLI DXF/SVG/PDF review drawings into the conversion directory.
    #[arg(long = "kicad-cli-review-exports")]
    pub kicad_cli_review_exports: bool,

    /// Extra command-line arguments passed to KiCad CLI DXF export.
    #[arg(
        long = "kicad-cli-dxf-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_dxf_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI SVG export.
    #[arg(
        long = "kicad-cli-svg-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_svg_args: Vec<String>,

    /// Extra command-line arguments passed to KiCad CLI PDF export.
    #[arg(
        long = "kicad-cli-pdf-arg",
        value_name = "ARG",
        allow_hyphen_values = true
    )]
    pub kicad_cli_pdf_args: Vec<String>,

    /// KiCad .kicad_pcb file. Repeat to check multiple boards.
    #[arg(long = "kicad-pcb")]
    pub kicad_pcbs: Vec<PathBuf>,

    /// Excellon drill file. Repeat for plated, non-plated, or panel drill files.
    #[arg(long = "excellon")]
    pub excellon_files: Vec<PathBuf>,

    /// IPC-D-356 netlist file. Repeat to merge multiple electrical test netlists.
    #[arg(long = "ipc356")]
    pub ipc356_files: Vec<PathBuf>,

    /// Bill of materials file.
    #[arg(long = "bom")]
    pub bom_files: Vec<PathBuf>,

    /// Require a populated sheet in each BOM workbook. Repeat to merge by column name.
    #[arg(long = "bom-sheet")]
    pub bom_sheet_names: Vec<String>,

    /// Placement / centroid file.
    #[arg(long = "centroid")]
    pub centroid_files: Vec<PathBuf>,

    /// Require a populated sheet in each centroid workbook. Repeat to merge by column name.
    #[arg(long = "centroid-sheet")]
    pub centroid_sheet_names: Vec<String>,

    /// Netlist source for pre-production validation and manifest completeness.
    #[arg(long = "netlist")]
    pub netlist_files: Vec<PathBuf>,

    /// Require a populated sheet in each netlist workbook. Repeat to merge by column name.
    #[arg(long = "netlist-sheet")]
    pub netlist_sheet_names: Vec<String>,

    /// Mechanical fabricator drawing file.
    #[arg(long = "fab-drawing")]
    pub fab_drawing_files: Vec<PathBuf>,

    /// Assembly drawing, instruction, or fixture file.
    #[arg(long = "assembly-drawing")]
    pub assembly_drawing_files: Vec<PathBuf>,

    /// Readme or release-notes file describing the package.
    #[arg(long = "readme")]
    pub readme_files: Vec<PathBuf>,

    /// Route, V-score, or tooling drawing for panelization review.
    #[arg(long = "rout-drawing")]
    pub rout_drawing_files: Vec<PathBuf>,

    /// JSON waiver file. Repeat to combine waiver sets.
    #[arg(long = "waiver")]
    pub waiver_files: Vec<PathBuf>,

    /// Repeat to run checks in order. Omit to use the default plan.
    #[arg(short = 'c', long = "check", value_enum)]
    pub checks: Vec<Check>,

    /// Keepout distance for mask island isolation checks, in Gerber units.
    #[arg(long)]
    pub keepout: Option<ScalarArg>,

    /// Outline index. Keep it distinct from copper, mask and silkscreen selections.
    #[arg(long)]
    pub board_outline: Option<usize>,

    /// Repeat to select Gerber copper layers by index.
    #[arg(long = "copper-layer")]
    pub copper_layers: Vec<usize>,

    /// Repeat to restrict KiCad copper checks by exact name, for example F.Cu.
    /// This list replaces the configured names. Each requested name needs
    /// parsed copper on each board for those checks to have complete coverage.
    #[arg(long = "kicad-copper-layer")]
    pub kicad_copper_layers: Vec<String>,

    /// Layer pairs for copper overlap checks, written as zero-based indexes like 0:1.
    /// Omit for all unordered layer pairs. Explicit pairs must have distinct indices and cannot
    /// repeat in the same order.
    #[arg(long = "pair")]
    pub pairs: Vec<String>,

    /// Use PASTE:COPPER indices for paste checks. Omit to infer same-side pairs.
    #[arg(long = "paste-pair")]
    pub paste_pairs: Vec<String>,

    /// Use COPPER:MASK indices for mask openings. Omit to infer same-side pairs.
    #[arg(long = "mask-pair")]
    pub mask_pairs: Vec<String>,

    /// Solder mask layer index. Repeat to run mask sliver checks on Gerber layers.
    #[arg(long = "mask-layer")]
    pub mask_layers: Vec<usize>,

    /// Use SILK:BLOCKER indices. Inference requires a unique same-side mask
    /// or, if no mask is present on that side, a unique copper layer.
    #[arg(long = "silk-pair")]
    pub silk_pairs: Vec<String>,

    /// Silkscreen layer index. Repeat to run silkscreen width checks on Gerber layers.
    #[arg(long = "silk-layer")]
    pub silk_layers: Vec<usize>,

    /// Clearance for edge, legend and mask checks in the geometry's units.
    #[arg(long)]
    pub clearance: Option<ScalarArg>,

    /// Allowed paste overhang beyond copper, in Gerber units.
    #[arg(long)]
    pub paste_tolerance: Option<ScalarArg>,

    /// Minimum paste-to-copper area ratio for each paired copper island.
    #[arg(long)]
    pub min_paste_area_ratio: Option<ScalarArg>,

    /// Maximum paste-to-copper area ratio for each paired copper island.
    #[arg(long)]
    pub max_paste_area_ratio: Option<ScalarArg>,

    /// Stencil foil thickness used by stencil area-ratio readiness checks.
    #[arg(long)]
    pub stencil_thickness: Option<ScalarArg>,

    /// Minimum acceptable stencil aperture area ratio.
    #[arg(long)]
    pub min_stencil_area_ratio: Option<ScalarArg>,

    /// Minimum width for copper necks, paste size and spacing, legend and routing checks.
    #[arg(long)]
    pub min_width: Option<ScalarArg>,

    /// Minimum mask width for slivers, opening dimensions and spacing.
    #[arg(long)]
    pub min_mask_width: Option<ScalarArg>,

    /// Minimum solder-mask opening-to-copper area ratio for paired mask openings.
    #[arg(long = "min-solder-mask-opening-area-ratio")]
    pub min_solder_mask_opening_area_ratio: Option<ScalarArg>,

    /// Maximum solder-mask opening-to-copper area ratio for paired mask openings.
    #[arg(long = "max-solder-mask-opening-area-ratio")]
    pub max_solder_mask_opening_area_ratio: Option<ScalarArg>,

    /// Minimum solder mask relief beyond copper for mask annular-ring readiness.
    #[arg(long = "min-solder-mask-annular-ring")]
    pub min_solder_mask_annular_ring: Option<ScalarArg>,

    /// Minimum apparent silkscreen text or marking height.
    #[arg(long = "min-silkscreen-text-height")]
    pub min_silkscreen_text_height: Option<ScalarArg>,

    /// Exclusive upper angle in degrees for copper corners and trace junctions (default 30).
    #[arg(long)]
    pub acid_trap_angle: Option<ScalarArg>,

    /// Maximum ratio for whole-layer copper areas and local copper fractions.
    /// Local warnings also require a fill gap of at least one half.
    #[arg(long)]
    pub max_copper_imbalance_ratio: Option<ScalarArg>,

    /// Minimum acceptable annular ring around plated drills, in KiCad units.
    #[arg(long)]
    pub annular_ring: Option<ScalarArg>,

    /// Drill-to-copper clearance, in KiCad or Excellon units.
    #[arg(long)]
    pub drill_clearance: Option<ScalarArg>,

    /// Finished board thickness used by drill aspect-ratio readiness checks.
    #[arg(long)]
    pub board_thickness: Option<ScalarArg>,

    /// Maximum allowed board-thickness-to-drill-diameter ratio.
    #[arg(long)]
    pub max_drill_aspect_ratio: Option<ScalarArg>,

    /// Different-net copper spacing for KiCad net-aware checks.
    #[arg(long)]
    pub net_clearance: Option<ScalarArg>,

    /// Layer registration tolerance for cross-layer KiCad copper proximity checks.
    #[arg(long)]
    pub registration_tolerance: Option<ScalarArg>,

    /// Clearance from copper to panel features, NPTH drills, or Excellon panel drills.
    #[arg(long)]
    pub panel_clearance: Option<ScalarArg>,

    /// Coordinate tolerance for matching IPC-D-356 records to parsed board geometry.
    #[arg(long)]
    pub ipc356_tolerance: Option<ScalarArg>,

    /// Print detected KiCad copper layers to stderr before running checks.
    #[arg(long)]
    pub list_kicad_layers: bool,

    /// Area cutoff for checks that filter small regions or overlaps, in squared input units.
    #[arg(long)]
    pub min_area: Option<ScalarArg>,

    /// Warn when a parsed layer's total polygon area exceeds this value.
    #[arg(long)]
    pub max_layer_area: Option<ScalarArg>,

    /// Maximum age in days for generated dates and Gerber X2 creation dates. Zero uses 90 days.
    #[arg(long = "generated-date-stale-days")]
    pub generated_date_stale_days: Option<usize>,

    /// Choose the report on standard output.
    #[arg(long, value_enum, default_value_t = OutputFormat::Text)]
    pub format: OutputFormat,

    /// Write a compact JSON CI summary to this path.
    #[arg(long = "summary-file")]
    pub summary_file: Option<PathBuf>,

    /// Write a SQLite report database to this path.
    #[arg(long = "sqlite-report")]
    pub sqlite_report: Option<PathBuf>,

    /// Write an Arrow IPC report file to this path.
    #[arg(long = "arrow-report")]
    pub arrow_report: Option<PathBuf>,

    /// Write a Parquet report file to this path.
    #[arg(long = "parquet-report")]
    pub parquet_report: Option<PathBuf>,

    /// Allow a completed CLI run to exit successfully with active findings. Errors still fail.
    #[arg(long = "allow-findings")]
    pub allow_findings: bool,

    /// Declared total copper layer count from order metadata.
    #[arg(long = "declared-copper-layer-count")]
    pub declared_copper_layer_count: Option<usize>,

    /// Write an SVG overlay of active violations to this path.
    #[arg(long = "svg-overlay")]
    pub svg_overlay: Option<PathBuf>,

    /// Write a Gerber review overlay of active violations to this path.
    #[arg(long = "gerber-overlay")]
    pub gerber_overlay: Option<PathBuf>,

    /// Write a Gerber keepout review layer for active violations to this path.
    #[arg(long = "gerber-keepout-overlay")]
    pub gerber_keepout_overlay: Option<PathBuf>,

    /// Write an Excellon-style drill marker overlay of active violations to this path.
    #[arg(long = "excellon-overlay")]
    pub excellon_overlay: Option<PathBuf>,

    /// Write a DXF review overlay of active violations to this path.
    #[arg(long = "dxf-overlay")]
    pub dxf_overlay: Option<PathBuf>,

    /// Write a PDF review overlay of active violations to this path.
    #[arg(long = "pdf-overlay")]
    pub pdf_overlay: Option<PathBuf>,

    /// Write a standalone KiCad custom-rule deck. Use a file distinct from
    /// both merge paths, including any links to those files.
    #[arg(long = "kicad-dru-output")]
    pub kicad_dru_output: Option<PathBuf>,

    /// Existing KiCad custom-rule deck to merge with --kicad-dru-merge-output.
    #[arg(long = "kicad-dru-merge-input")]
    pub kicad_dru_merge_input: Option<PathBuf>,

    /// Insert generated defaults before project rules so project constraints
    /// win. Requires --kicad-dru-merge-input. In-place merging is allowed.
    #[arg(long = "kicad-dru-merge-output")]
    pub kicad_dru_merge_output: Option<PathBuf>,

    /// Write a standalone KiCad review-marker board to this path.
    #[arg(long = "kicad-marker-output")]
    pub kicad_marker_output: Option<PathBuf>,

    /// Insert review markers in a copy of the first board. Requires --kicad-pcb.
    #[arg(long = "kicad-marker-merge-output")]
    pub kicad_marker_merge_output: Option<PathBuf>,

    /// Write an annotated IPC-D-356 electrical-test review companion to this path.
    #[arg(long = "ipc356-review-output")]
    pub ipc356_review_output: Option<PathBuf>,

    /// Write a GenCAD-style DFT/test-fixture review companion to this path.
    #[arg(long = "gencad-review-output")]
    pub gencad_review_output: Option<PathBuf>,

    /// Write an IPC-2581-style XML manufacturing review companion to this path.
    #[arg(long = "ipc2581-review-output")]
    pub ipc2581_review_output: Option<PathBuf>,

    /// Write proposed waiver stubs for active findings to this JSON path.
    #[arg(long = "waiver-stubs")]
    pub waiver_stubs: Option<PathBuf>,

    /// Write an active-finding baseline to this JSON path.
    #[arg(long = "baseline-file")]
    pub baseline_file: Option<PathBuf>,

    /// Read the previous baseline only when --baseline-diff-file is requested.
    #[arg(long = "baseline-reference")]
    pub baseline_reference: Option<PathBuf>,

    /// Write new, resolved and unchanged findings as JSON. Requires --baseline-reference.
    #[arg(long = "baseline-diff-file")]
    pub baseline_diff_file: Option<PathBuf>,
}

#[cfg(test)]
/// Exercise generated argument parsing, help and check identities before file I/O.
mod tests {
    use std::path::PathBuf;

    use clap::{CommandFactory, Parser, ValueEnum};

    use super::{
        Check, Cli, ConversionBackend, DEFAULT_CHECKS, OutputFormat, ScalarArg, SourceEda,
    };

    /// Catch placeholder Rustdoc in the actual long help, including the value lists.
    #[test]
    fn help_explains_options_and_check_values() {
        let help = Cli::command().render_long_help().to_string();
        for placeholder in ["Field `", "Variant `"] {
            assert!(!help.contains(placeholder), "found {placeholder} in --help");
        }
        for check in Check::value_variants() {
            let value = check.to_possible_value().unwrap();
            assert!(value.get_help().is_some(), "{}", check.slug());
        }
        assert!(help.contains("native authoring"));
        assert!(help.contains("fraction"));
    }

    /// Every selectable name round-trips and occurs exactly once in the default plan.
    #[test]
    fn check_names_and_default_plan_agree() {
        assert_eq!(Check::value_variants().len(), DEFAULT_CHECKS.len());
        for &check in Check::value_variants() {
            let slug = check.slug();
            let cli = Cli::try_parse_from(["hyperdrc", "--check", &slug]).unwrap();
            assert_eq!(cli.checks, [check]);
            assert_eq!(
                DEFAULT_CHECKS.iter().filter(|&&item| item == check).count(),
                1,
                "{slug}"
            );
        }
    }

    /// Retain non-dyadic thresholds and tell callers why invalid source tokens failed.
    #[test]
    fn rule_values_accept_exact_fractions_and_explain_rejections() {
        let cli = Cli::try_parse_from(["hyperdrc", "--clearance", " 1/3 "]).unwrap();
        assert_eq!(
            cli.clearance.unwrap().to_scalar() * crate::Scalar::from(3),
            crate::Scalar::from(1)
        );
        let decimal = "1e-1".parse::<ScalarArg>().unwrap();
        assert_eq!(
            decimal.to_scalar() * crate::Scalar::from(10),
            crate::Scalar::from(1)
        );
        for (token, cause) in [("1/0", "DivideByZero"), ("NaN", "BadInteger")] {
            let error = Cli::try_parse_from(["hyperdrc", "--clearance", token])
                .unwrap_err()
                .to_string();
            assert!(
                error.contains(token) && error.contains(cause) && error.contains("fraction"),
                "{error}"
            );
        }
    }

    /// Preserve the requested check order alongside positional files and reporting flags.
    #[test]
    fn parses_multiple_checks_and_inputs() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--allow-findings",
            "--check",
            "copper-overlap",
            "--check",
            "acid-trap",
            "--check",
            "acid-trap-trace-junction",
            "--check",
            "drill-spacing",
            "--check",
            "board-outline-drill-clearance",
            "--check",
            "drill-aspect-ratio",
            "--check",
            "annular-ring-tolerance",
            "--check",
            "plating-intent",
            "--check",
            "routed-slot-readiness",
            "--check",
            "castellation-intent",
            "--check",
            "castellation-hole-readiness",
            "--check",
            "via-in-pad-readiness",
            "--check",
            "drill-to-copper-clearance",
            "--check",
            "drill-table-consistency",
            "--check",
            "copper-width-readiness",
            "--check",
            "copper-net-intent",
            "--check",
            "teardrop-readiness",
            "--check",
            "thermal-relief-readiness",
            "--check",
            "plane-clearance-readiness",
            "--check",
            "board-edge-exposure",
            "--check",
            "high-speed-edge-readiness",
            "--check",
            "edge-copper-pullback-readiness",
            "--check",
            "high-voltage-edge-readiness",
            "--check",
            "differential-pair-via-symmetry-readiness",
            "--check",
            "controlled-impedance-readiness",
            "--check",
            "differential-pair-readiness",
            "--check",
            "differential-pair-spacing-readiness",
            "--check",
            "differential-pair-width-readiness",
            "--check",
            "differential-pair-neckdown-readiness",
            "--check",
            "differential-pair-skew-readiness",
            "--check",
            "differential-pair-to-pair-spacing-readiness",
            "--check",
            "differential-pair-via-proximity-readiness",
            "--check",
            "differential-pair-via-return-readiness",
            "--check",
            "differential-pair-return-readiness",
            "--check",
            "edge-stitching-readiness",
            "--check",
            "reference-plane-readiness",
            "--check",
            "reference-plane-void-readiness",
            "--check",
            "split-plane-crossing-readiness",
            "--check",
            "return-path-proximity-readiness",
            "--check",
            "orphaned-zone-readiness",
            "--check",
            "same-net-island-readiness",
            "--check",
            "same-net-drill-break-readiness",
            "--check",
            "different-net-short-readiness",
            "--check",
            "return-path-readiness",
            "--check",
            "high-current-readiness",
            "--check",
            "power-via-array-readiness",
            "--check",
            "power-via-return-readiness",
            "--check",
            "thermal-via-readiness",
            "--check",
            "thermal-via-distribution-readiness",
            "--check",
            "power-plane-readiness",
            "--check",
            "high-current-neck-readiness",
            "--check",
            "power-pad-entry-readiness",
            "--check",
            "voltage-clearance-readiness",
            "--check",
            "protective-earth-spacing-readiness",
            "--check",
            "surge-protection-keepout-readiness",
            "--check",
            "sensitive-net-spacing-readiness",
            "--check",
            "sensitive-return-readiness",
            "--check",
            "mixed-signal-partition-readiness",
            "--check",
            "rf-keepout-readiness",
            "--check",
            "antenna-copper-keepout-readiness",
            "--check",
            "rf-via-fence-readiness",
            "--check",
            "chassis-stitching-readiness",
            "--check",
            "gold-finger-readiness",
            "--check",
            "gold-finger-edge-readiness",
            "--check",
            "gold-finger-spacing-readiness",
            "--check",
            "gold-finger-drill-keepout-readiness",
            "--check",
            "component-edge-clearance-readiness",
            "--check",
            "component-hole-clearance-readiness",
            "--check",
            "component-spacing-readiness",
            "--check",
            "connector-rework-clearance-readiness",
            "--check",
            "pad-pair-asymmetry-readiness",
            "--check",
            "connector-return-path-readiness",
            "--check",
            "decoupling-proximity-readiness",
            "--check",
            "esd-protection-readiness",
            "--check",
            "esd-return-path-readiness",
            "--check",
            "switch-node-keepout-readiness",
            "--check",
            "inductor-copper-keepout-readiness",
            "--check",
            "testpoint-coverage-readiness",
            "--check",
            "testpoint-accessibility-readiness",
            "--check",
            "testpoint-copper-clearance-readiness",
            "--check",
            "tooling-hole-readiness",
            "--check",
            "mouse-bite-readiness",
            "--check",
            "fiducial-readiness",
            "--check",
            "local-fiducial-readiness",
            "--check",
            "fiducial-keepout-readiness",
            "--check",
            "dense-pad-escape-readiness",
            "--check",
            "dense-pad-via-spacing-readiness",
            "--check",
            "dense-pad-mask-bridge-readiness",
            "--check",
            "selective-wave-solder-keepout-readiness",
            "--check",
            "press-fit-keepout-readiness",
            "--check",
            "conformal-coating-keepout-readiness",
            "--check",
            "thermal-pad-via-readiness",
            "--check",
            "thermal-copper-area-readiness",
            "--check",
            "hot-component-spacing-readiness",
            "--check",
            "thermal-mechanical-keepout-readiness",
            "--check",
            "mounting-hole-grounding-readiness",
            "--check",
            "mounting-hole-copper-keepout-readiness",
            "--check",
            "mounting-hole-edge-clearance-readiness",
            "--check",
            "mounting-hole-plating-intent-readiness",
            "--check",
            "mounting-hole-distribution-readiness",
            "--check",
            "mounting-hole-spacing-readiness",
            "--check",
            "panel-feature-outline-readiness",
            "--check",
            "edge-plating-intent-readiness",
            "--check",
            "castellation-pitch-readiness",
            "--check",
            "different-net-spacing",
            "--check",
            "layer-registration-tolerance",
            "--check",
            "solder-mask-opening-coverage",
            "--check",
            "solder-mask-opening-ratio-readiness",
            "--check",
            "solder-mask-expansion",
            "--check",
            "solder-mask-overlap-clearance",
            "--check",
            "silkscreen-clearance",
            "--check",
            "silkscreen-board-edge-clearance",
            "--check",
            "solder-mask-board-edge-clearance",
            "--check",
            "copper-balance",
            "--check",
            "local-copper-density-readiness",
            "--check",
            "paste-aperture-coverage",
            "--check",
            "paste-aperture-ratio",
            "--check",
            "thermal-pad-paste-windowpane-readiness",
            "--check",
            "stencil-area-ratio-readiness",
            "--check",
            "paste-aperture-aspect-ratio-readiness",
            "--check",
            "tombstone-paste-imbalance-readiness",
            "--check",
            "paste-via-exposure-readiness",
            "--check",
            "minimum-paste-aperture",
            "--check",
            "paste-aperture-spacing",
            "--check",
            "paste-mask-alignment",
            "--check",
            "minimum-mask-opening",
            "--check",
            "solder-mask-opening-spacing",
            "--check",
            "ipc356-drill-diameter",
            "--format",
            "json",
            "--check",
            "stackup-readiness",
            "--check",
            "net-constraint-readiness",
            "--check",
            "file-manifest-readiness",
            "--check",
            "production-artifact-readiness",
            "--check",
            "mechanical-layer-geometry",
            "--check",
            "board-outline-sanity",
            "--check",
            "board-outline-self-intersection-readiness",
            "--check",
            "board-outline-notch-readiness",
            "--check",
            "board-outline-duplicate-readiness",
            "--check",
            "board-outline-nesting-readiness",
            "--check",
            "board-outline-cutout-clearance",
            "--check",
            "board-outline-fragments",
            "--check",
            "waiver-governance",
            "--silk-layer",
            "1",
            "top.gbr",
            "bottom.gbr",
        ]);

        assert_eq!(
            cli.checks,
            vec![
                Check::CopperOverlap,
                Check::AcidTrap,
                Check::AcidTrapTraceJunction,
                Check::DrillSpacing,
                Check::BoardOutlineDrillClearance,
                Check::DrillAspectRatio,
                Check::AnnularRingTolerance,
                Check::PlatingIntent,
                Check::RoutedSlotReadiness,
                Check::CastellationIntent,
                Check::CastellationHoleReadiness,
                Check::ViaInPadReadiness,
                Check::DrillToCopperClearance,
                Check::DrillTableConsistency,
                Check::CopperWidthReadiness,
                Check::CopperNetIntent,
                Check::TeardropReadiness,
                Check::ThermalReliefReadiness,
                Check::PlaneClearanceReadiness,
                Check::BoardEdgeExposure,
                Check::HighSpeedEdgeReadiness,
                Check::EdgeCopperPullbackReadiness,
                Check::HighVoltageEdgeReadiness,
                Check::DifferentialPairViaSymmetryReadiness,
                Check::ControlledImpedanceReadiness,
                Check::DifferentialPairReadiness,
                Check::DifferentialPairSpacingReadiness,
                Check::DifferentialPairWidthReadiness,
                Check::DifferentialPairNeckdownReadiness,
                Check::DifferentialPairSkewReadiness,
                Check::DifferentialPairToPairSpacingReadiness,
                Check::DifferentialPairViaProximityReadiness,
                Check::DifferentialPairViaReturnReadiness,
                Check::DifferentialPairReturnReadiness,
                Check::EdgeStitchingReadiness,
                Check::ReferencePlaneReadiness,
                Check::ReferencePlaneVoidReadiness,
                Check::SplitPlaneCrossingReadiness,
                Check::ReturnPathProximityReadiness,
                Check::OrphanedZoneReadiness,
                Check::SameNetIslandReadiness,
                Check::SameNetDrillBreakReadiness,
                Check::DifferentNetShortReadiness,
                Check::ReturnPathReadiness,
                Check::HighCurrentReadiness,
                Check::PowerViaArrayReadiness,
                Check::PowerViaReturnReadiness,
                Check::ThermalViaReadiness,
                Check::ThermalViaDistributionReadiness,
                Check::PowerPlaneReadiness,
                Check::HighCurrentNeckReadiness,
                Check::PowerPadEntryReadiness,
                Check::VoltageClearanceReadiness,
                Check::ProtectiveEarthSpacingReadiness,
                Check::SurgeProtectionKeepoutReadiness,
                Check::SensitiveNetSpacingReadiness,
                Check::SensitiveReturnReadiness,
                Check::MixedSignalPartitionReadiness,
                Check::RfKeepoutReadiness,
                Check::AntennaCopperKeepoutReadiness,
                Check::RfViaFenceReadiness,
                Check::ChassisStitchingReadiness,
                Check::GoldFingerReadiness,
                Check::GoldFingerEdgeReadiness,
                Check::GoldFingerSpacingReadiness,
                Check::GoldFingerDrillKeepoutReadiness,
                Check::ComponentEdgeClearanceReadiness,
                Check::ComponentHoleClearanceReadiness,
                Check::ComponentSpacingReadiness,
                Check::ConnectorReworkClearanceReadiness,
                Check::PadPairAsymmetryReadiness,
                Check::ConnectorReturnPathReadiness,
                Check::DecouplingProximityReadiness,
                Check::EsdProtectionReadiness,
                Check::EsdReturnPathReadiness,
                Check::SwitchNodeKeepoutReadiness,
                Check::InductorCopperKeepoutReadiness,
                Check::TestpointCoverageReadiness,
                Check::TestpointAccessibilityReadiness,
                Check::TestpointCopperClearanceReadiness,
                Check::ToolingHoleReadiness,
                Check::MouseBiteReadiness,
                Check::FiducialReadiness,
                Check::LocalFiducialReadiness,
                Check::FiducialKeepoutReadiness,
                Check::DensePadEscapeReadiness,
                Check::DensePadViaSpacingReadiness,
                Check::DensePadMaskBridgeReadiness,
                Check::SelectiveWaveSolderKeepoutReadiness,
                Check::PressFitKeepoutReadiness,
                Check::ConformalCoatingKeepoutReadiness,
                Check::ThermalPadViaReadiness,
                Check::ThermalCopperAreaReadiness,
                Check::HotComponentSpacingReadiness,
                Check::ThermalMechanicalKeepoutReadiness,
                Check::MountingHoleGroundingReadiness,
                Check::MountingHoleCopperKeepoutReadiness,
                Check::MountingHoleEdgeClearanceReadiness,
                Check::MountingHolePlatingIntentReadiness,
                Check::MountingHoleDistributionReadiness,
                Check::MountingHoleSpacingReadiness,
                Check::PanelFeatureOutlineReadiness,
                Check::EdgePlatingIntentReadiness,
                Check::CastellationPitchReadiness,
                Check::DifferentNetSpacing,
                Check::LayerRegistrationTolerance,
                Check::SolderMaskOpeningCoverage,
                Check::SolderMaskOpeningRatioReadiness,
                Check::SolderMaskExpansion,
                Check::SolderMaskOverlapClearance,
                Check::SilkscreenClearance,
                Check::SilkscreenBoardEdgeClearance,
                Check::SolderMaskBoardEdgeClearance,
                Check::CopperBalance,
                Check::LocalCopperDensityReadiness,
                Check::PasteApertureCoverage,
                Check::PasteApertureRatio,
                Check::ThermalPadPasteWindowpaneReadiness,
                Check::StencilAreaRatioReadiness,
                Check::PasteApertureAspectRatioReadiness,
                Check::TombstonePasteImbalanceReadiness,
                Check::PasteViaExposureReadiness,
                Check::MinimumPasteAperture,
                Check::PasteApertureSpacing,
                Check::PasteMaskAlignment,
                Check::MinimumMaskOpening,
                Check::SolderMaskOpeningSpacing,
                Check::Ipc356DrillDiameter,
                Check::StackupReadiness,
                Check::NetConstraintReadiness,
                Check::FileManifestReadiness,
                Check::ProductionArtifactReadiness,
                Check::MechanicalLayerGeometry,
                Check::BoardOutlineSanity,
                Check::BoardOutlineSelfIntersectionReadiness,
                Check::BoardOutlineNotchReadiness,
                Check::BoardOutlineDuplicateReadiness,
                Check::BoardOutlineNestingReadiness,
                Check::BoardOutlineCutoutClearance,
                Check::BoardOutlineFragments,
                Check::WaiverGovernance
            ]
        );
        assert_eq!(cli.silk_layers, vec![1]);
        assert_eq!(cli.format, OutputFormat::Json);
        assert!(cli.allow_findings);
        assert_eq!(cli.files.len(), 2);
    }

    /// Parse directory and archive inputs alongside pass-through flags and optional reports.
    #[test]
    fn parses_gerber_directories_and_conversion_options() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--gerber-dir",
            "gerbers",
            "--sqlite-report",
            "report.sqlite",
            "--arrow-report",
            "report.arrow",
            "--parquet-report",
            "report.parquet",
            "--kicad-dru-output",
            "hyperdrc.kicad_dru",
            "--kicad-dru-merge-input",
            "project.kicad_dru",
            "--kicad-dru-merge-output",
            "project-with-hyperdrc.kicad_dru",
            "--kicad-marker-output",
            "hyperdrc-markers.kicad_pcb",
            "--kicad-marker-merge-output",
            "board-with-markers.kicad_pcb",
            "--ipc356-review-output",
            "review.ipc",
            "--gencad-review-output",
            "review.gencad",
            "--ipc2581-review-output",
            "review.ipc2581.xml",
            "--package-archive",
            "release.zip",
            "--gerber-keepout-overlay",
            "keepout.gbr",
            "--excellon-overlay",
            "markers.drl",
            "--convert-input",
            "incoming",
            "--conversion-output-dir",
            "converted",
            "--source-eda",
            "kicad",
            "--transjlc-bin",
            "transjlc",
            "--kicad-cli-bin",
            "kicad-cli",
            "--conversion-zip",
            "--conversion-zip-name",
            "upload",
            "--conversion-arg=--foo",
            "--conversion-arg=--bar=baz",
            "--kicad-cli-drill-arg=--generate-map",
            "--kicad-cli-pos-arg=--side",
            "--kicad-cli-pos-arg=front",
            "--kicad-cli-ipcd356-arg=--custom-ipc",
            "--kicad-cli-drc-arg=--schematic-parity",
            "--kicad-cli-handoff-exports",
            "--kicad-cli-review-exports",
            "--kicad-cli-dxf-arg=--layers",
            "--kicad-cli-dxf-arg=Edge.Cuts",
            "--kicad-cli-svg-arg=--black-and-white",
            "--kicad-cli-pdf-arg=--include-border-title",
        ]);

        assert_eq!(cli.gerber_dirs, vec![PathBuf::from("gerbers")]);
        assert_eq!(cli.sqlite_report, Some(PathBuf::from("report.sqlite")));
        assert_eq!(cli.arrow_report, Some(PathBuf::from("report.arrow")));
        assert_eq!(cli.parquet_report, Some(PathBuf::from("report.parquet")));
        assert_eq!(
            cli.kicad_dru_output,
            Some(PathBuf::from("hyperdrc.kicad_dru"))
        );
        assert_eq!(
            cli.kicad_dru_merge_input,
            Some(PathBuf::from("project.kicad_dru"))
        );
        assert_eq!(
            cli.kicad_dru_merge_output,
            Some(PathBuf::from("project-with-hyperdrc.kicad_dru"))
        );
        assert_eq!(
            cli.kicad_marker_output,
            Some(PathBuf::from("hyperdrc-markers.kicad_pcb"))
        );
        assert_eq!(
            cli.kicad_marker_merge_output,
            Some(PathBuf::from("board-with-markers.kicad_pcb"))
        );
        assert_eq!(cli.ipc356_review_output, Some(PathBuf::from("review.ipc")));
        assert_eq!(
            cli.gencad_review_output,
            Some(PathBuf::from("review.gencad"))
        );
        assert_eq!(
            cli.ipc2581_review_output,
            Some(PathBuf::from("review.ipc2581.xml"))
        );
        assert_eq!(cli.package_archives, vec![PathBuf::from("release.zip")]);
        assert_eq!(
            cli.gerber_keepout_overlay,
            Some(PathBuf::from("keepout.gbr"))
        );
        assert_eq!(cli.excellon_overlay, Some(PathBuf::from("markers.drl")));
        assert_eq!(cli.conversion_inputs, vec![PathBuf::from("incoming")]);
        assert_eq!(cli.conversion_output_dir, PathBuf::from("converted"));
        assert_eq!(cli.converter, ConversionBackend::Transjlc);
        assert_eq!(cli.source_eda, SourceEda::Kicad);
        assert_eq!(cli.transjlc_bin, PathBuf::from("transjlc"));
        assert_eq!(cli.kicad_cli_bin, PathBuf::from("kicad-cli"));
        assert!(cli.conversion_zip);
        assert_eq!(cli.conversion_zip_name, "upload");
        assert_eq!(cli.conversion_args, vec!["--foo", "--bar=baz"]);
        assert_eq!(cli.kicad_cli_drill_args, vec!["--generate-map"]);
        assert_eq!(cli.kicad_cli_pos_args, vec!["--side", "front"]);
        assert_eq!(cli.kicad_cli_ipcd356_args, vec!["--custom-ipc"]);
        assert_eq!(cli.kicad_cli_drc_args, vec!["--schematic-parity"]);
        assert!(cli.kicad_cli_handoff_exports);
        assert!(cli.kicad_cli_review_exports);
        assert_eq!(cli.kicad_cli_dxf_args, vec!["--layers", "Edge.Cuts"]);
        assert_eq!(cli.kicad_cli_svg_args, vec!["--black-and-white"]);
        assert_eq!(cli.kicad_cli_pdf_args, vec!["--include-border-title"]);
    }

    /// Select the KiCad converter explicitly and retain the configured executable.
    #[test]
    fn parses_kicad_cli_conversion_backend() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--convert-input",
            "board.kicad_pcb",
            "--converter",
            "kicad-cli",
            "--kicad-cli-bin",
            "/opt/kicad/bin/kicad-cli",
            "--kicad-cli-drill-arg",
            "--excellon-oval-format",
            "--kicad-cli-drill-arg=alternate",
            "--kicad-cli-pos-arg",
            "--smd-only",
            "--kicad-cli-pos-arg=--exclude-dnp",
            "--kicad-cli-ipcd356-arg",
            "--custom-ipc",
            "--kicad-cli-drc-arg",
            "--all-track-errors",
            "--kicad-cli-handoff-exports",
            "--kicad-cli-review-exports",
            "--kicad-cli-dxf-arg",
            "--mode-single",
            "--kicad-cli-svg-arg=--exclude-drawing-sheet",
            "--kicad-cli-pdf-arg=--black-and-white",
        ]);

        assert_eq!(
            cli.conversion_inputs,
            vec![PathBuf::from("board.kicad_pcb")]
        );
        assert_eq!(cli.converter, ConversionBackend::KicadCli);
        assert_eq!(cli.kicad_cli_bin, PathBuf::from("/opt/kicad/bin/kicad-cli"));
        assert_eq!(
            cli.kicad_cli_drill_args,
            vec!["--excellon-oval-format", "alternate"]
        );
        assert_eq!(cli.kicad_cli_pos_args, vec!["--smd-only", "--exclude-dnp"]);
        assert_eq!(cli.kicad_cli_ipcd356_args, vec!["--custom-ipc"]);
        assert_eq!(cli.kicad_cli_drc_args, vec!["--all-track-errors"]);
        assert!(cli.kicad_cli_handoff_exports);
        assert!(cli.kicad_cli_review_exports);
        assert_eq!(cli.kicad_cli_dxf_args, vec!["--mode-single"]);
        assert_eq!(cli.kicad_cli_svg_args, vec!["--exclude-drawing-sheet"]);
        assert_eq!(cli.kicad_cli_pdf_args, vec!["--black-and-white"]);
    }

    /// Keep production sources, sheet selectors, order metadata and baseline paths distinct.
    #[test]
    fn parses_manufacturing_readiness_sources() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--bom",
            "parts.json",
            "--bom-sheet",
            "ReleaseBOM",
            "--centroid",
            "centroid.txt",
            "--centroid-sheet",
            "Top",
            "--netlist",
            "netlist.csv",
            "--netlist-sheet",
            "Electrical",
            "--fab-drawing",
            "fab.pdf",
            "--assembly-drawing",
            "assembly.dxf",
            "--readme",
            "README.md",
            "--rout-drawing",
            "panel.dxf",
            "--waiver-stubs",
            "waiver-stubs.json",
            "--baseline-file",
            "baseline.json",
            "--baseline-reference",
            "previous-baseline.json",
            "--baseline-diff-file",
            "baseline-diff.json",
            "--generated-date-stale-days",
            "14",
            "--declared-copper-layer-count",
            "4",
            "top.gbr",
        ]);

        assert_eq!(cli.bom_files, vec![PathBuf::from("parts.json")]);
        assert_eq!(cli.bom_sheet_names, vec!["ReleaseBOM"]);
        assert_eq!(cli.centroid_files, vec![PathBuf::from("centroid.txt")]);
        assert_eq!(cli.centroid_sheet_names, vec!["Top"]);
        assert_eq!(cli.netlist_files, vec![PathBuf::from("netlist.csv")]);
        assert_eq!(cli.netlist_sheet_names, vec!["Electrical"]);
        assert_eq!(cli.fab_drawing_files, vec![PathBuf::from("fab.pdf")]);
        assert_eq!(
            cli.assembly_drawing_files,
            vec![PathBuf::from("assembly.dxf")]
        );
        assert_eq!(cli.readme_files, vec![PathBuf::from("README.md")]);
        assert_eq!(cli.rout_drawing_files, vec![PathBuf::from("panel.dxf")]);
        assert_eq!(cli.waiver_stubs, Some(PathBuf::from("waiver-stubs.json")));
        assert_eq!(cli.baseline_file, Some(PathBuf::from("baseline.json")));
        assert_eq!(
            cli.baseline_reference,
            Some(PathBuf::from("previous-baseline.json"))
        );
        assert_eq!(
            cli.baseline_diff_file,
            Some(PathBuf::from("baseline-diff.json"))
        );
        assert_eq!(cli.generated_date_stale_days, Some(14));
        assert_eq!(cli.declared_copper_layer_count, Some(4));
    }

    /// Route mask ratios, mask relief and marking height into separate scalar overrides.
    #[test]
    fn parses_new_mask_and_legend_readiness_knobs() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--check",
            "solder-mask-annular-ring-readiness",
            "--check",
            "solder-mask-opening-ratio-readiness",
            "--check",
            "silkscreen-text-height-readiness",
            "--min-solder-mask-opening-area-ratio",
            "1.05",
            "--max-solder-mask-opening-area-ratio",
            "2.25",
            "--min-solder-mask-annular-ring",
            "0.075",
            "--min-silkscreen-text-height",
            "0.9",
            "top.gbr",
        ]);

        assert_eq!(
            cli.checks,
            vec![
                Check::SolderMaskAnnularRingReadiness,
                Check::SolderMaskOpeningRatioReadiness,
                Check::SilkscreenTextHeightReadiness
            ]
        );
        assert_eq!(
            cli.min_solder_mask_opening_area_ratio
                .as_ref()
                .map(super::ScalarArg::to_scalar),
            Some(crate::scalar::scalar("1.05"))
        );
        assert_eq!(
            cli.max_solder_mask_opening_area_ratio
                .as_ref()
                .map(super::ScalarArg::to_scalar),
            Some(crate::scalar::scalar("2.25"))
        );
        assert_eq!(
            cli.min_solder_mask_annular_ring
                .as_ref()
                .map(super::ScalarArg::to_scalar),
            Some(crate::scalar::scalar("0.075"))
        );
        assert_eq!(
            cli.min_silkscreen_text_height
                .as_ref()
                .map(super::ScalarArg::to_scalar),
            Some(crate::scalar::scalar("0.9"))
        );
    }

    /// Select the SARIF adapter from its command-line spelling.
    #[test]
    fn parses_sarif_output_format() {
        let cli = Cli::parse_from(["hyperdrc", "--format", "sarif", "top.gbr"]);

        assert_eq!(cli.format, OutputFormat::Sarif);
    }

    /// Resolve record, annotation, HTML and JUnit names to distinct report adapters.
    #[test]
    fn parses_streaming_and_ci_output_formats() {
        let jsonl = Cli::parse_from(["hyperdrc", "--format", "jsonl", "top.gbr"]);
        let github = Cli::parse_from(["hyperdrc", "--format", "github-annotations", "top.gbr"]);
        let html = Cli::parse_from(["hyperdrc", "--format", "html", "top.gbr"]);
        let junit = Cli::parse_from(["hyperdrc", "--format", "junit", "top.gbr"]);

        assert_eq!(jsonl.format, OutputFormat::Jsonl);
        assert_eq!(github.format, OutputFormat::GithubAnnotations);
        assert_eq!(html.format, OutputFormat::Html);
        assert_eq!(junit.format, OutputFormat::Junit);
    }

    /// Reject misspelled checks before opening the board.
    #[test]
    fn rejects_unknown_check_name() {
        let result = Cli::try_parse_from(["hyperdrc", "--check", "not-a-check", "top.gbr"]);

        assert!(result.is_err());
    }

    /// Retired check names must fail during parsing, before any board I/O.
    #[test]
    fn rejects_retired_selectors() {
        for slug in [
            "drill-copper-clearance",
            "net-spacing",
            "registration-tolerance",
        ] {
            let error = Cli::try_parse_from(["hyperdrc", "--check", slug, "top.gbr"]).unwrap_err();
            assert_eq!(error.kind(), clap::error::ErrorKind::InvalidValue, "{slug}");
            assert!(error.to_string().contains(slug));
        }
    }

    /// Preserve explicit drill, spacing and registration selections in input order.
    #[test]
    fn parses_canonical_clearance_checks_in_requested_order() {
        let cli = Cli::parse_from([
            "hyperdrc",
            "--check",
            "drill-to-copper-clearance",
            "--check",
            "different-net-spacing",
            "--check",
            "layer-registration-tolerance",
            "top.gbr",
        ]);

        assert_eq!(
            cli.checks,
            vec![
                Check::DrillToCopperClearance,
                Check::DifferentNetSpacing,
                Check::LayerRegistrationTolerance
            ]
        );
    }
}

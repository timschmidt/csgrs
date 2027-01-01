//! Audited `SimpleRouteJson` interoperability for ts-circuit-compatible routers.
//!
//! Use the circuit and layout that produced the routing problem. The adapter
//! sends rectangular obstacles, connection points and one global minimum
//! width to a finite JSON router. Boxing can add excluded area, and rounding
//! can shift or shrink an obstacle. The projection provides no enclosure or
//! topology guarantee after rounding. Each scalar is rounded to nearest
//! binary64, then to the requested fractional precision, with even ties
//! at both steps. The JSON token preserves the second result. A router
//! can round that decimal again when reading it into binary64.
//!
//! Import reads decimal tokens exactly relative to the returned document.
//! HyperPath validates individual primitives. Check the assembled candidate
//! against the original board for connectivity, clearance and process rules.
//! A successful import alone establishes none of those properties.

use crate::json::RawFields;
use crate::predicate::RealPredicateExt as _;
use std::{
    cmp::Ordering,
    collections::{BTreeMap, BTreeSet},
    fmt::{Display, Formatter},
    str::FromStr,
};

use hyperlattice::Point2;
use hyperlimit::{PredicateOutcome, PredicatePolicy};
use hyperpath::{
    LinePathSegment, PcbTrace, PcbViaStack, SpecctraRoute, SweptLineSegment, TraceLayer,
    ViaDrillIntent,
};
use hyperreal::Real;
use serde::Serialize;
use serde_json::value::RawValue;

use crate::{
    BoardContour, BoardSide, CircuitInstanceId, KeepoutId, KeepoutScope, NetId, PadId, PadShape,
    PcbLayout, PcbRouteSegment, Plating, RouteId, RoutingProblem, RoutingProblemReport,
    RoutingSolution, ZoneId,
};

/// Finite JSON projection policy for a ts-circuit routing problem.
#[derive(Clone, Debug, PartialEq)]
pub struct TscircuitRoutingExportOptions {
    /// Fractional digits for fixed rounding after binary64 projection, from 0 to 15.
    /// Integral results retain one fractional zero when the precision is
    /// positive. Other trailing fractional zeros are removed.
    pub decimal_places: usize,
    /// Optional positive width included in the global minimum even when rules exist.
    pub fallback_min_trace_width: Option<Real>,
}

impl Default for TscircuitRoutingExportOptions {
    /// Round to six fractional places and require at least one retained rule width.
    fn default() -> Self {
        Self {
            decimal_places: 6,
            fallback_min_trace_width: None,
        }
    }
}

/// One exact-to-finite scalar projection at the routing protocol boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TscircuitRoutingProjection {
    /// Stable semantic source field.
    pub field: String,
    /// Display of the retained scalar before projection. Keep the source model
    /// for exact replay because this text can omit opaque expression details.
    pub source_display: String,
    /// Nearest-even result before decimal rounding. Use [`f64::from_bits`]
    /// to inspect this step, including a signed zero.
    pub binary64_bits: u64,
    /// Exact token in the document, before any parsing by the router.
    pub emitted: String,
}

/// Shape, layer or rule information lost during projection to `SimpleRouteJson`.
/// A box that encloses a feature before rounding can shrink on output.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TscircuitRoutingOmission {
    /// A non-rectangular board is represented only by its exact exterior bounds.
    BoardBoundaryReducedToBounds,
    /// A non-rectangular cutout became its conservative bounding rectangle.
    CutoutBoxed {
        /// Zero-based position in the board cutout list.
        index: usize,
    },
    /// A non-rectangular keepout became its conservative bounding rectangle.
    KeepoutBoxed(
        /// Restriction replaced by its axis-aligned bounds.
        KeepoutId,
    ),
    /// A via-only or component-only keepout was widened to all routing layers.
    KeepoutScopeWidened(
        /// Restriction projected onto every conductor.
        KeepoutId,
    ),
    /// A non-rectangular pad became a conservative rectangular obstacle.
    PadShapeBoxed {
        /// Placed owner of the terminal.
        instance: CircuitInstanceId,
        /// Pad within that instance.
        pad: PadId,
    },
    /// A non-rectangular copper zone became a conservative rectangular obstacle.
    CopperZoneBoxed(
        /// Pour whose polygon was replaced by its bounds.
        ZoneId,
    ),
    /// A curved retained route became a conservative bounding obstacle.
    CurvedRouteBoxed(
        /// Owning route, repeated once for each boxed curve.
        RouteId,
    ),
    /// Distinct retained per-net widths became the protocol's one global minimum.
    PerNetWidthsCollapsed {
        /// Count of distinct rule and fallback widths under strict comparison.
        distinct_widths: usize,
    },
    /// A terminal spanning multiple layers used one protocol endpoint layer.
    MultilayerTerminalCollapsed {
        /// Placed owner of the terminal.
        instance: CircuitInstanceId,
        /// Pad within that instance.
        pad: PadId,
        /// Number of candidate conductors before selecting the first.
        layers: usize,
    },
}

/// Finite routing document with scalar receipts and recorded shape and rule reductions.
#[derive(Clone, Debug, PartialEq)]
pub struct TscircuitSimpleRouteJsonReport {
    /// Pretty-printed protocol document.
    pub json: String,
    /// Every exact scalar projected to a finite JSON number.
    pub projections: Vec<TscircuitRoutingProjection>,
    /// Reductions recorded here. Also inspect the source routing problem’s omissions.
    pub omissions: Vec<TscircuitRoutingOmission>,
}

/// Process policy absent from returned `SimpleRouteJson` via records.
#[derive(Clone, Debug, PartialEq)]
pub struct TscircuitRoutingImportOptions {
    /// Copper land diameter assigned to every returned via.
    pub via_land_diameter: Real,
    /// Finished drill diameter assigned to every returned via.
    pub via_drill_diameter: Real,
    /// Plating intent assigned to every returned via.
    pub via_plating: Plating,
}

/// One finite JSON number reconstructed as an exact decimal.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct TscircuitRoutingNumericImport {
    /// JSON field path.
    pub field: String,
    /// Source JSON numeric token.
    pub source: String,
    /// Display of the imported real. Use the source token for numeric replay.
    pub value_display: String,
}

/// Returned ts-circuit candidate mapped through HyperPath to semantic routes.
#[derive(Clone, Debug, PartialEq)]
pub struct TscircuitRoutingImportReport {
    /// Circuit-owned route and via objects.
    pub solution: RoutingSolution,
    /// Every imported finite coordinate, width, and via position.
    pub numeric_imports: Vec<TscircuitRoutingNumericImport>,
}

/// Failure at the finite `SimpleRouteJson` adapter boundary.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum TscircuitRoutingError {
    /// Precision, trace width or the via land and drill policy is invalid.
    InvalidOptions,
    /// No retained or explicitly supplied minimum trace width exists.
    MissingMinimumTraceWidth,
    /// A strictly positive dimension rounded to zero at the chosen precision.
    CollapsedDimension(
        /// Protocol field whose finite representation lost its positive extent.
        String,
    ),
    /// Construction, decimal import or checked binary64 projection failed.
    /// Projection distinguishes overflow, unresolved zero and exhaustion.
    Scalar {
        /// Input field or derived obstacle quantity that failed.
        field: String,
        /// Original scalar failure, including exhausted refinement.
        source: hyperreal::Problem,
    },
    /// A strict order or equality needed by the adapter was undecided.
    Undecided {
        /// Quantity or feature whose admission required the decision.
        field: String,
        /// Refinement requested by the predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last stage attempted by Hyperlimit.
        stage: hyperlimit::Escalation,
    },
    /// Construction of the board or its protocol bounds failed.
    BoardBoundary(
        /// Native boundary failure.
        crate::BoardBoundaryGeometryError,
    ),
    /// A required geometric feature or conductor alias is missing or invalid.
    InvalidGeometry(
        /// Feature or missing reference that prevented projection.
        String,
    ),
    /// JSON syntax or shape is invalid.
    InvalidJson(
        /// Parser or serializer diagnostic.
        String,
    ),
    /// A required protocol field is absent or has the wrong type.
    InvalidField(
        /// Path to the unusable field or list.
        String,
    ),
    /// A returned trace id is not a logical net name from the exported problem.
    UnknownNet(
        /// Unmatched logical net name.
        String,
    ),
    /// A returned layer name is not a retained physical conductor layer.
    UnknownLayer(
        /// Unmatched name on import or numeric index on export.
        String,
    ),
    /// A returned route sequence is disconnected or structurally invalid.
    InvalidRoute(
        /// Location and reason for the rejected path.
        String,
    ),
    /// HyperPath could not order a returned wire's endpoint coordinates.
    Centerline(
        /// Original line construction failure.
        hyperpath::LinePathSegmentError,
    ),
    /// The full width of a straight wire failed admission.
    WireWidth(
        /// Original sweep diameter failure.
        hyperpath::DimensionError,
    ),
    /// A via failed its layer or diameter checks.
    Via(
        /// Original construction failure with the affected via component.
        hyperpath::ViaError,
    ),
    /// The HyperPath candidate could not be restored to semantic identities.
    Semantic(
        /// Routing adapter failure with the original candidate identity or index.
        Box<crate::RoutingAdapterError>,
    ),
}

impl Display for TscircuitRoutingError {
    /// Identify the failed protocol field or preserve the underlying diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::InvalidOptions => formatter.write_str("invalid ts-circuit routing options"),
            Self::MissingMinimumTraceWidth => {
                formatter.write_str("ts-circuit routing requires an explicit minimum width")
            }
            Self::CollapsedDimension(field) => {
                write!(formatter, "routing dimension rounded to zero at {field}")
            }
            Self::Scalar { field, source } => write!(formatter, "routing field {field}: {source}"),
            Self::Undecided {
                field,
                needed,
                stage,
            } => write!(
                formatter,
                "undecided routing comparison at {field} after {stage:?}, needs {needed:?}"
            ),
            Self::BoardBoundary(source) => write!(formatter, "routing board boundary: {source}"),
            Self::InvalidGeometry(source) => {
                write!(formatter, "invalid routing geometry: {source}")
            }
            Self::InvalidJson(error) => write!(formatter, "invalid SimpleRouteJson: {error}"),
            Self::InvalidField(field) => {
                write!(formatter, "invalid SimpleRouteJson field: {field}")
            }
            Self::UnknownNet(net) => write!(formatter, "unknown returned routing net: {net}"),
            Self::UnknownLayer(layer) => write!(formatter, "unknown returned layer: {layer}"),
            Self::InvalidRoute(route) => write!(formatter, "invalid returned route: {route}"),
            Self::Centerline(error) => write!(formatter, "wire centerline: {error}"),
            Self::WireWidth(error) => write!(formatter, "wire width: {error}"),
            Self::Via(error) => write!(formatter, "via construction: {error}"),
            Self::Semantic(error) => {
                write!(formatter, "semantic route restoration failed: {error}")
            }
        }
    }
}

impl std::error::Error for TscircuitRoutingError {
    /// Preserve native geometry, arithmetic and identity failures for inspection.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::BoardBoundary(source) => Some(source),
            Self::WireWidth(source) => Some(source),
            Self::Via(source) => Some(source),
            Self::Centerline(source) => Some(source),
            Self::Semantic(source) => Some(source.as_ref()),
            Self::Scalar { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl RoutingProblemReport {
    /// Project the retained problem and its source layout to `SimpleRouteJson`.
    ///
    /// Pass the unchanged layout used to build this report. Terminal centers
    /// and resolved vias come from the report while outlines, pads, zones,
    /// keepouts and routes come from the layout. Rebuild after an edit.
    ///
    /// Reject missing or ambiguous layer aliases, unavailable or nonpositive
    /// widths, failed scalar operations and undecided required comparisons.
    /// [Checked binary64 conversion](Real::to_f64_rounded) uses a −4096
    /// refinement floor. This does not cap total work or storage. Conversion
    /// failure yields [`TscircuitRoutingError::Scalar`] with the field name.
    /// An extent that vanishes at output precision or on nearest-even
    /// binary64 reading of the resulting decimal yields
    /// [`TscircuitRoutingError::CollapsedDimension`]. Other rounding can still
    /// change clearance or connectivity. Use the result for proposals only.
    pub fn export_tscircuit_simple_route_json(
        &self,
        layout: &PcbLayout,
        options: TscircuitRoutingExportOptions,
    ) -> Result<TscircuitSimpleRouteJsonReport, TscircuitRoutingError> {
        if options.decimal_places > 15 {
            return Err(TscircuitRoutingError::InvalidOptions);
        }
        if let Some(width) = &options.fallback_min_trace_width
            && !positive(width, "fallback_min_trace_width")?
        {
            return Err(TscircuitRoutingError::InvalidOptions);
        }
        conductor_ids(&self.problem)?;
        let mut emitter = JsonEmitter::new(options.decimal_places);
        let mut omissions = Vec::new();
        let all_layers = self
            .problem
            .layer_aliases
            .iter()
            .map(|layer| layer.name.clone())
            .collect::<Vec<_>>();
        if all_layers.is_empty() {
            return Err(TscircuitRoutingError::InvalidGeometry(
                "board has no conductor layers".into(),
            ));
        }

        let (bounds_min, bounds_max) = crate::layout::certified_boundary(
            layout.outline.boundary_geometry(PredicatePolicy::STRICT),
        )
        .and_then(|boundary| boundary.exterior_bounds())
        .map_err(TscircuitRoutingError::BoardBoundary)?;
        if !is_axis_aligned_rectangle(&layout.outline.exterior) {
            omissions.push(TscircuitRoutingOmission::BoardBoundaryReducedToBounds);
        }
        let bounds = Bounds {
            min_x: emitter.real("bounds.minX", &bounds_min.x)?,
            max_x: emitter.real("bounds.maxX", &bounds_max.x)?,
            min_y: emitter.real("bounds.minY", &bounds_min.y)?,
            max_y: emitter.real("bounds.maxY", &bounds_max.y)?,
        };
        for (low, high, extent) in [
            (&bounds.min_x, &bounds.max_x, "bounds.width"),
            (&bounds.min_y, &bounds.max_y, "bounds.height"),
        ] {
            if router_value(low)? >= router_value(high)? {
                return Err(TscircuitRoutingError::CollapsedDimension(extent.into()));
            }
        }

        let min_trace_width =
            global_minimum_width(&self.problem, options.fallback_min_trace_width.as_ref())?;
        let mut distinct_widths = Vec::<Real>::new();
        for width in self
            .problem
            .rules
            .iter()
            .map(|rule| &rule.width)
            .chain(options.fallback_min_trace_width.iter())
        {
            let mut matched = false;
            for known in &distinct_widths {
                if compare(known, width, "minTraceWidth")?.is_eq() {
                    matched = true;
                    break;
                }
            }
            if !matched {
                distinct_widths.push(width.clone());
            }
        }
        if distinct_widths.len() > 1 {
            omissions.push(TscircuitRoutingOmission::PerNetWidthsCollapsed {
                distinct_widths: distinct_widths.len(),
            });
        }

        let connections = connection_json(&self.problem, &mut emitter, &mut omissions)?;
        let mut obstacles = Vec::new();
        append_pad_obstacles(
            &self.problem,
            layout,
            &mut emitter,
            &mut omissions,
            &mut obstacles,
        )?;
        append_cutout_obstacles(
            layout,
            &all_layers,
            &mut emitter,
            &mut omissions,
            &mut obstacles,
        )?;
        append_keepout_obstacles(
            &self.problem,
            layout,
            &all_layers,
            &mut emitter,
            &mut omissions,
            &mut obstacles,
        )?;
        append_zone_obstacles(
            &self.problem,
            layout,
            &mut emitter,
            &mut omissions,
            &mut obstacles,
        )?;
        append_existing_copper_obstacles(
            &self.problem,
            layout,
            &mut emitter,
            &mut omissions,
            &mut obstacles,
        )?;

        let document = RouteDocument {
            bounds,
            connections,
            layer_count: self.problem.layer_aliases.len(),
            min_trace_width: emitter.dimension("minTraceWidth", &min_trace_width)?,
            obstacles,
        };
        let json = serde_json::to_string_pretty(&document)
            .map_err(|error| TscircuitRoutingError::InvalidJson(error.to_string()))?;
        Ok(TscircuitSimpleRouteJsonReport {
            json,
            projections: emitter.projections,
            omissions,
        })
    }
}

impl TscircuitRoutingImportReport {
    /// Restore returned `pcb_trace` records using the problem’s conductor and net names.
    ///
    /// Each pair of distinct consecutive wire points contributes a straight
    /// segment with the arriving width. Coincident points add no segment.
    /// Each via spans its named conductors and all intermediate indices.
    /// Its entry must match the preceding exit, and any following feature
    /// must start at its center on the exit layer. Each trace starts independently.
    ///
    /// Require positive via dimensions and a drill strictly smaller than the
    /// land. Root, trace and route point objects must have unique decoded
    /// keys. Unknown metadata stays opaque. Missing fields, disconnected
    /// paths, unknown names and failed decisions return an error without
    /// a partial candidate. Numbers retain
    /// their JSON spelling and exact decimal value. Input size and subsequent
    /// exact arithmetic are unbounded by the export precision setting.
    pub fn from_str(
        problem: &RoutingProblem,
        source: &str,
        options: TscircuitRoutingImportOptions,
    ) -> Result<Self, TscircuitRoutingError> {
        if !positive(&options.via_land_diameter, "via_land_diameter")?
            || !positive(&options.via_drill_diameter, "via_drill_diameter")?
            || !compare(
                &options.via_drill_diameter,
                &options.via_land_diameter,
                "via_drill_diameter",
            )?
            .is_lt()
        {
            return Err(TscircuitRoutingError::InvalidOptions);
        }
        let conductors = conductor_ids(problem)?;
        let root: RawFields<'_> = serde_json::from_str(source)
            .map_err(|error| TscircuitRoutingError::InvalidJson(error.to_string()))?;
        let traces = records(&root, "traces", "traces")?;
        let mut numeric_imports = Vec::new();
        let mut route_geometry = Vec::new();
        let mut vias = Vec::new();
        for (trace_index, trace) in traces.iter().enumerate() {
            if string_field(trace, "type", &format!("traces[{trace_index}]"))? != "pcb_trace" {
                return Err(TscircuitRoutingError::InvalidField(format!(
                    "traces[{trace_index}].type"
                )));
            }
            let trace_id = string_field(trace, "pcb_trace_id", &format!("traces[{trace_index}]"))?;
            let routing_net = problem
                .aliases
                .iter()
                .find_map(|(logical, numeric)| (logical.as_str() == trace_id).then_some(numeric))
                .ok_or(TscircuitRoutingError::UnknownNet(trace_id))?;
            let route = records(trace, "route", &format!("traces[{trace_index}].route"))?;
            let mut previous: Option<Endpoint> = None;
            for (point_index, point) in route.iter().enumerate() {
                let field = format!("traces[{trace_index}].route[{point_index}]");
                match string_field(point, "route_type", &field)?.as_str() {
                    "wire" => {
                        let wire = import_wire_point(problem, point, &field, &mut numeric_imports)?;
                        if let Some(prior) = previous.take() {
                            if prior.layer != wire.layer {
                                return Err(TscircuitRoutingError::InvalidRoute(format!(
                                    "{field} changes layer without a via"
                                )));
                            }
                            let same_point =
                                routing_points_equal(&prior.point, &wire.point, &field)?;
                            if prior.after_via && !same_point {
                                return Err(TscircuitRoutingError::InvalidRoute(format!(
                                    "{field} does not continue the preceding via"
                                )));
                            }
                            if !same_point {
                                let centerline = LinePathSegment::new(
                                    prior.point,
                                    wire.point.clone(),
                                    crate::PREDICATE_POLICY,
                                )
                                .map_err(TscircuitRoutingError::Centerline)?;
                                let swept = SweptLineSegment::new(
                                    centerline,
                                    wire.width.clone(),
                                    crate::PREDICATE_POLICY,
                                )
                                .map_err(TscircuitRoutingError::WireWidth)?;
                                route_geometry.push(PcbTrace::new(
                                    routing_net,
                                    wire.layer,
                                    swept,
                                    crate::PREDICATE_POLICY,
                                ));
                            }
                        }
                        previous = Some(Endpoint {
                            point: wire.point,
                            layer: wire.layer,
                            after_via: false,
                        });
                    }
                    "via" => {
                        let center = import_point(point, &field, &mut numeric_imports)?;
                        let from_name = string_field(point, "from_layer", &field)?;
                        let to_name = string_field(point, "to_layer", &field)?;
                        let from_layer = layer_by_name(problem, &from_name)?;
                        let to_layer = layer_by_name(problem, &to_name)?;
                        if let Some(prior) = previous.take()
                            && (prior.layer != from_layer
                                || !routing_points_equal(&prior.point, &center, &field)?)
                        {
                            return Err(TscircuitRoutingError::InvalidRoute(format!(
                                "{field} is disconnected from the preceding feature"
                            )));
                        }
                        let (start_layer, end_layer) = if from_layer <= to_layer {
                            (from_layer, to_layer)
                        } else {
                            (to_layer, from_layer)
                        };
                        if !crate::layout::conductor_span_present(start_layer, end_layer, |layer| {
                            conductors.contains(&layer)
                        }) {
                            return Err(TscircuitRoutingError::InvalidRoute(format!(
                                "{field} spans an absent conductor"
                            )));
                        }
                        vias.push(
                            PcbViaStack::with_drill_intent(
                                routing_net,
                                start_layer,
                                end_layer,
                                center.clone(),
                                options.via_land_diameter.clone(),
                                options.via_drill_diameter.clone(),
                                drill_intent(options.via_plating),
                                crate::PREDICATE_POLICY,
                            )
                            .map_err(TscircuitRoutingError::Via)?,
                        );
                        previous = Some(Endpoint {
                            point: center,
                            layer: to_layer,
                            after_via: true,
                        });
                    }
                    _ => {
                        return Err(TscircuitRoutingError::InvalidField(format!(
                            "{field}.route_type"
                        )));
                    }
                }
            }
        }
        let candidate = SpecctraRoute::with_vias(route_geometry, vias);
        let solution = RoutingSolution::from_hyperpath(problem, &candidate)
            .map_err(|error| TscircuitRoutingError::Semantic(Box::new(error)))?;
        Ok(Self {
            solution,
            numeric_imports,
        })
    }
}

/// Exit of the previous route feature, including a via at the start of a path.
struct Endpoint {
    /// Exact point at which the preceding feature ends.
    point: Point2,
    /// Conductor on which the path must continue.
    layer: TraceLayer,
    /// A wire after a via must first repeat its center before moving.
    after_via: bool,
}

/// One wire vertex after exact decimal intake and layer resolution.
struct WirePoint {
    /// Board-space centerline position.
    point: Point2,
    /// Physical conductor named by this vertex.
    layer: TraceLayer,
    /// Positive width for the segment arriving at this vertex.
    width: Real,
}

/// Prevalidated numeric token. Serialize directly into the final document.
/// An intermediate JSON value tree can change the last digit on conversion.
type Decimal = Box<RawValue>;

/// Interpret the fixed decimal as a nearest-even binary64 router would.
/// Only extent validation uses this view. Serialization keeps the token.
fn router_value(token: &RawValue) -> Result<f64, TscircuitRoutingError> {
    token
        .get()
        .parse::<f64>()
        .ok()
        .filter(|n| n.is_finite())
        .ok_or_else(|| TscircuitRoutingError::InvalidJson("invalid router number".into()))
}

/// Protocol fields in stable serialization order.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct RouteDocument {
    /// Projected bounding box of the exterior.
    bounds: Bounds,
    /// Nets with at least two distinct physical pads.
    connections: Vec<Connection>,
    /// Number of named conductors.
    layer_count: usize,
    /// Least positive width among the rules and any fallback.
    min_trace_width: Decimal,
    /// Rectangles excluded from routing, subject to net ownership.
    obstacles: Vec<Obstacle>,
}

/// Rounded exterior extrema. Reject axes that collapse on router input.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Bounds {
    /// Rightmost board coordinate.
    max_x: Decimal,
    /// Upper board coordinate.
    max_y: Decimal,
    /// Leftmost board coordinate.
    min_x: Decimal,
    /// Lower board coordinate.
    min_y: Decimal,
}

/// One logical net and its physical contacts.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Connection {
    /// Logical net identifier expected on return.
    name: String,
    /// First conductor and center of each distinct pad.
    points_to_connect: Vec<Contact>,
}

/// A contact projects a possibly multilayer pad to one conductor.
#[derive(Serialize)]
struct Contact {
    /// Retained routing alias for that conductor.
    layer: String,
    /// Horizontal center coordinate.
    x: Decimal,
    /// Vertical center coordinate.
    y: Decimal,
}

/// Projected rectangle center in board coordinates.
#[derive(Serialize)]
struct Center {
    /// Horizontal center coordinate.
    x: Decimal,
    /// Vertical center coordinate.
    y: Decimal,
}

/// Rectangular obstacle, optionally rotated about its center.
#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct Obstacle {
    /// Counterclockwise orientation when the source has a direction.
    #[serde(skip_serializing_if = "Option::is_none")]
    ccw_rotation_degrees: Option<Decimal>,
    /// Rotation origin and board-space position.
    center: Center,
    /// Logical nets that own this copper.
    connected_to: Vec<String>,
    /// Positive extent along local y.
    height: Decimal,
    /// Only copper zones carry the pour flag.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    is_copper_pour: bool,
    /// Conductors on which the rectangle applies.
    layers: Vec<String>,
    /// The protocol's fixed rectangle discriminator.
    #[serde(rename = "type")]
    kind: &'static str,
    /// Positive extent along local x.
    width: Decimal,
}

/// Collect receipts in projection order, independent of the final JSON key order.
struct JsonEmitter {
    /// Fixed fractional rounding precision before JSON number serialization.
    decimal_places: usize,
    /// Source displays paired with the serialized numeric token.
    projections: Vec<TscircuitRoutingProjection>,
}

impl JsonEmitter {
    /// Begin an empty record after checking the requested precision.
    fn new(decimal_places: usize) -> Self {
        Self {
            decimal_places,
            projections: Vec::new(),
        }
    }

    /// Certify the first rounding independently of cached approximations,
    /// then round the binary64 value to a fixed decimal with even ties.
    fn real(&mut self, field: &str, value: &Real) -> Result<Decimal, TscircuitRoutingError> {
        let finite =
            value
                .to_f64_rounded(-4096)
                .map_err(|source| TscircuitRoutingError::Scalar {
                    field: field.into(),
                    source,
                })?;
        let mut emitted = format!("{:.*}", self.decimal_places, finite);
        if self.decimal_places > 0 {
            let digits = emitted.trim_end_matches('0');
            emitted.truncate(digits.len() + usize::from(digits.ends_with('.')));
        }
        let number = RawValue::from_string(emitted.clone())
            .map_err(|error| TscircuitRoutingError::InvalidJson(error.to_string()))?;
        self.projections.push(TscircuitRoutingProjection {
            field: field.into(),
            source_display: value.to_string(),
            binary64_bits: finite.to_bits(),
            emitted,
        });
        Ok(number)
    }

    /// Reject a positive width or height lost at the requested decimal scale.
    fn dimension(&mut self, field: &str, value: &Real) -> Result<Decimal, TscircuitRoutingError> {
        let number = self.real(field, value)?;
        if router_value(&number)? <= 0.0 {
            return Err(TscircuitRoutingError::CollapsedDimension(field.into()));
        }
        Ok(number)
    }
}

/// Select the least of the rule widths and optional fallback by strict order.
fn global_minimum_width(
    problem: &RoutingProblem,
    fallback: Option<&Real>,
) -> Result<Real, TscircuitRoutingError> {
    let mut widths = problem
        .rules
        .iter()
        .map(|rule| rule.width.clone())
        .chain(fallback.cloned());
    let first = widths.next();
    let Some(mut minimum) = first else {
        return Err(TscircuitRoutingError::MissingMinimumTraceWidth);
    };
    for width in widths {
        if compare(&width, &minimum, "minTraceWidth")?.is_lt() {
            minimum = width;
        }
    }
    if !positive(&minimum, "minTraceWidth")? {
        return Err(TscircuitRoutingError::InvalidOptions);
    }
    Ok(minimum)
}

/// Group terminals by logical net, keep each physical pad once and use its
/// first conductor. Nets with fewer than two distinct pads add no connection.
/// A contact without a named conductor fails the entire export.
fn connection_json(
    problem: &RoutingProblem,
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
) -> Result<Vec<Connection>, TscircuitRoutingError> {
    let mut grouped = BTreeMap::<NetId, Vec<_>>::new();
    for terminal in &problem.terminals {
        grouped
            .entry(terminal.net.clone())
            .or_default()
            .push(terminal);
    }
    let mut connections = Vec::new();
    for (net, terminals) in grouped {
        let mut physical = BTreeSet::new();
        let unique = terminals
            .into_iter()
            .filter(|terminal| physical.insert((terminal.instance.clone(), terminal.pad.clone())))
            .collect::<Vec<_>>();
        if unique.len() < 2 {
            continue;
        }
        let mut points = Vec::new();
        for terminal in unique {
            let Some(layer) = terminal.layers.first().copied() else {
                return Err(TscircuitRoutingError::InvalidGeometry(format!(
                    "terminal {}:{} has no conductor",
                    terminal.instance.as_str(),
                    terminal.pad.as_str()
                )));
            };
            if terminal.layers.len() > 1 {
                omissions.push(TscircuitRoutingOmission::MultilayerTerminalCollapsed {
                    instance: terminal.instance.clone(),
                    pad: terminal.pad.clone(),
                    layers: terminal.layers.len(),
                });
            }
            let layer = problem
                .layer_aliases
                .iter()
                .find(|alias| alias.layer == layer)
                .ok_or_else(|| {
                    TscircuitRoutingError::InvalidGeometry(format!(
                        "terminal {}:{} has an unnamed layer",
                        terminal.instance.as_str(),
                        terminal.pad.as_str()
                    ))
                })?;
            let prefix = format!(
                "connections.{}.{}.{}",
                net.as_str(),
                terminal.instance.as_str(),
                terminal.pad.as_str()
            );
            points.push(Contact {
                x: emitter.real(&format!("{prefix}.x"), &terminal.center.x)?,
                y: emitter.real(&format!("{prefix}.y"), &terminal.center.y)?,
                layer: layer.name.clone(),
            });
        }
        connections.push(Connection {
            name: net.as_str().into(),
            points_to_connect: points,
        });
    }
    Ok(connections)
}

/// Rotate each pad box about its local origin, apply component placement and
/// attach every matching logical net. Back placement reflects conductor positions.
fn append_pad_obstacles(
    problem: &RoutingProblem,
    layout: &PcbLayout,
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
    output: &mut Vec<Obstacle>,
) -> Result<(), TscircuitRoutingError> {
    for placement in &layout.placements {
        let pattern = layout
            .land_patterns
            .iter()
            .find(|pattern| pattern.id == placement.land_pattern)
            .ok_or_else(|| {
                TscircuitRoutingError::InvalidGeometry(format!(
                    "placement {} has no land pattern {}",
                    placement.instance.as_str(),
                    placement.land_pattern.as_str()
                ))
            })?;
        for pad in &pattern.pads {
            let (shape_center, width, height, boxed) = pad_box(&pad.shape)?;
            if boxed {
                omissions.push(TscircuitRoutingOmission::PadShapeBoxed {
                    instance: placement.instance.clone(),
                    pad: pad.id.clone(),
                });
            }
            let rotated_center = rotate_point(&shape_center, &pad.rotation_degrees);
            let local_center = Point2::new(
                rotated_center.x + pad.center.x.clone(),
                rotated_center.y + pad.center.y.clone(),
            );
            let center = placement.transform_point(&local_center);
            let rotation = match placement.side {
                BoardSide::Front => {
                    placement.rotation_degrees.clone() + pad.rotation_degrees.clone()
                }
                BoardSide::Back => {
                    placement.rotation_degrees.clone() - pad.rotation_degrees.clone()
                }
            };
            let layers = pad
                .copper_layers
                .iter()
                .map(|&layer| {
                    let placed = layout
                        .stackup
                        .placed_layer(layer, placement.side)
                        .ok_or_else(|| TscircuitRoutingError::UnknownLayer(layer.0.to_string()))?;
                    layer_name(problem, placed).map(str::to_owned)
                })
                .collect::<Result<Vec<_>, _>>()?;
            let connected = problem
                .terminals
                .iter()
                .filter(|terminal| {
                    terminal.instance == placement.instance && terminal.pad == pad.id
                })
                .map(|terminal| terminal.net.as_str().to_owned())
                .collect::<BTreeSet<_>>()
                .into_iter()
                .collect();
            let prefix = format!(
                "obstacle.pad.{}.{}",
                placement.instance.as_str(),
                pad.id.as_str()
            );
            output.push(rect_obstacle(
                emitter,
                &prefix,
                &center,
                &width,
                &height,
                Some(&rotation),
                layers,
                connected,
                false,
            )?);
        }
    }
    Ok(())
}

/// Exclude the full axis-aligned box of each substrate opening on every layer.
fn append_cutout_obstacles(
    layout: &PcbLayout,
    all_layers: &[String],
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
    output: &mut Vec<Obstacle>,
) -> Result<(), TscircuitRoutingError> {
    for (index, cutout) in layout.outline.cutouts.iter().enumerate() {
        let vertices = contour_points(cutout);
        let (center, width, height) = bounds_box(&vertices, &format!("cutout[{index}]"))?;
        if !is_axis_aligned_rectangle(cutout) {
            omissions.push(TscircuitRoutingOmission::CutoutBoxed { index });
        }
        output.push(rect_obstacle(
            emitter,
            &format!("obstacle.cutout[{index}]"),
            &center,
            &width,
            &height,
            None,
            all_layers.to_vec(),
            Vec::new(),
            false,
        )?);
    }
    Ok(())
}

/// Emit the bounds of each active restriction. Record shape boxing and scope
/// widening separately. Empty copper selections have no obstacle on any layer.
fn append_keepout_obstacles(
    problem: &RoutingProblem,
    layout: &PcbLayout,
    all_layers: &[String],
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
    output: &mut Vec<Obstacle>,
) -> Result<(), TscircuitRoutingError> {
    for keepout in &layout.keepouts {
        if keepout.scope.is_empty() {
            continue;
        }
        let (center, width, height) = bounds_box(&keepout.boundary, keepout.id.as_str())?;
        if !is_rectangle_points(&keepout.boundary) {
            omissions.push(TscircuitRoutingOmission::KeepoutBoxed(keepout.id.clone()));
        }
        let layers = match &keepout.scope {
            KeepoutScope::All => all_layers.to_vec(),
            KeepoutScope::Copper(layers) => layers
                .iter()
                .map(|layer| layer_name(problem, *layer).map(str::to_owned))
                .collect::<Result<Vec<_>, _>>()?,
            KeepoutScope::Vias | KeepoutScope::Components => {
                omissions.push(TscircuitRoutingOmission::KeepoutScopeWidened(
                    keepout.id.clone(),
                ));
                all_layers.to_vec()
            }
        };
        output.push(rect_obstacle(
            emitter,
            &format!("obstacle.keepout.{}", keepout.id.as_str()),
            &center,
            &width,
            &height,
            None,
            layers,
            Vec::new(),
            false,
        )?);
    }
    Ok(())
}

/// Project each source zone as one net-connected pour box on its own conductor.
fn append_zone_obstacles(
    problem: &RoutingProblem,
    layout: &PcbLayout,
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
    output: &mut Vec<Obstacle>,
) -> Result<(), TscircuitRoutingError> {
    for zone in &layout.zones {
        let (center, width, height) = bounds_box(&zone.boundary, zone.id.as_str())?;
        if !is_rectangle_points(&zone.boundary) {
            omissions.push(TscircuitRoutingOmission::CopperZoneBoxed(zone.id.clone()));
        }
        output.push(rect_obstacle(
            emitter,
            &format!("obstacle.zone.{}", zone.id.as_str()),
            &center,
            &width,
            &height,
            None,
            vec![layer_name(problem, zone.layer)?.into()],
            vec![zone.net.as_str().into()],
            true,
        )?);
    }
    Ok(())
}

/// Emit one obstacle per retained segment and resolved via. Lines use exact
/// displacement lengths and checked directions before finite projection.
/// Arcs use the whole supporting circle and cubics use their control hull box.
fn append_existing_copper_obstacles(
    problem: &RoutingProblem,
    layout: &PcbLayout,
    emitter: &mut JsonEmitter,
    omissions: &mut Vec<TscircuitRoutingOmission>,
    output: &mut Vec<Obstacle>,
) -> Result<(), TscircuitRoutingError> {
    for route in &layout.routes {
        for (index, segment) in route.segments.iter().enumerate() {
            let prefix = format!("obstacle.route.{}[{index}]", route.id.as_str());
            let layer = vec![layer_name(problem, route.layer)?.into()];
            let connected = vec![route.net.as_str().into()];
            match segment {
                PcbRouteSegment::Line(line) => {
                    let center = midpoint(line.start(), line.end(), &prefix)?;
                    let dx = &line.end().x - &line.start().x;
                    let dy = &line.end().y - &line.start().y;
                    let length = crate::routing::displacement_length(dx.clone(), dy.clone())
                        .map_err(|source| TscircuitRoutingError::Scalar {
                            field: format!("{prefix}.length"),
                            source,
                        })?
                        + &route.width;
                    let degrees = dy
                        .try_atan2(dx)
                        .map_err(|source| TscircuitRoutingError::Scalar {
                            field: format!("{prefix}.ccwRotationDegrees"),
                            source,
                        })?
                        .to_degrees();
                    output.push(rect_obstacle(
                        emitter,
                        &prefix,
                        &center,
                        &length,
                        &route.width,
                        Some(&degrees),
                        layer,
                        connected,
                        false,
                    )?);
                }
                PcbRouteSegment::CircularArc(arc) => {
                    omissions.push(TscircuitRoutingOmission::CurvedRouteBoxed(route.id.clone()));
                    let diameter = arc.radius().clone() * Real::from(2) + route.width.clone();
                    output.push(rect_obstacle(
                        emitter,
                        &prefix,
                        arc.center(),
                        &diameter,
                        &diameter,
                        None,
                        layer,
                        connected,
                        false,
                    )?);
                }
                PcbRouteSegment::CubicBezier(bezier) => {
                    omissions.push(TscircuitRoutingOmission::CurvedRouteBoxed(route.id.clone()));
                    let points = [
                        bezier.start().clone(),
                        bezier.control0().clone(),
                        bezier.control1().clone(),
                        bezier.end().clone(),
                    ];
                    let (center, width, height) = bounds_box(&points, &prefix)?;
                    output.push(rect_obstacle(
                        emitter,
                        &prefix,
                        &center,
                        &(width + route.width.clone()),
                        &(height + route.width.clone()),
                        None,
                        layer,
                        connected,
                        false,
                    )?);
                }
            }
        }
    }
    for via in &problem.existing_vias {
        let layers = problem
            .layer_aliases
            .iter()
            .filter(|alias| alias.layer >= via.start_layer && alias.layer <= via.end_layer)
            .map(|alias| alias.name.clone())
            .collect();
        output.push(rect_obstacle(
            emitter,
            &format!("obstacle.via.{}", via.id.as_str()),
            &via.center,
            &via.land_diameter,
            &via.land_diameter,
            None,
            layers,
            vec![via.net.as_str().into()],
            false,
        )?);
    }
    Ok(())
}

/// Encode a positive rectangle on at least one layer. Keep optional rotation,
/// connected net names and pour classification in the protocol object.
#[allow(clippy::too_many_arguments)]
fn rect_obstacle(
    emitter: &mut JsonEmitter,
    field: &str,
    center: &Point2,
    width: &Real,
    height: &Real,
    rotation: Option<&Real>,
    layers: Vec<String>,
    connected_to: Vec<String>,
    copper_pour: bool,
) -> Result<Obstacle, TscircuitRoutingError> {
    let rotation = rotation
        .map(|rotation| emitter.real(&format!("{field}.ccwRotationDegrees"), rotation))
        .transpose()?;
    if !positive(width, field)? || !positive(height, field)? || layers.is_empty() {
        return Err(TscircuitRoutingError::InvalidGeometry(field.into()));
    }
    Ok(Obstacle {
        kind: "rect",
        layers,
        center: Center {
            x: emitter.real(&format!("{field}.center.x"), &center.x)?,
            y: emitter.real(&format!("{field}.center.y"), &center.y)?,
        },
        width: emitter.dimension(&format!("{field}.width"), width)?,
        height: emitter.dimension(&format!("{field}.height"), height)?,
        ccw_rotation_degrees: rotation,
        connected_to,
        is_copper_pour: copper_pour,
    })
}

/// Return the local box center, dimensions and whether boxing lost shape information.
fn pad_box(shape: &PadShape) -> Result<(Point2, Real, Real, bool), TscircuitRoutingError> {
    match shape {
        PadShape::Circle { diameter } => Ok((
            Point2::new(Real::zero(), Real::zero()),
            diameter.clone(),
            diameter.clone(),
            true,
        )),
        PadShape::Rectangle { width, height } => Ok((
            Point2::new(Real::zero(), Real::zero()),
            width.clone(),
            height.clone(),
            false,
        )),
        PadShape::RoundedRectangle { width, height, .. } | PadShape::Obround { width, height } => {
            Ok((
                Point2::new(Real::zero(), Real::zero()),
                width.clone(),
                height.clone(),
                true,
            ))
        }
        PadShape::Polygon { vertices } => {
            let (center, width, height) = bounds_box(vertices, "pad polygon")?;
            Ok((center, width, height, true))
        }
    }
}

/// Bound lines by endpoints, arcs by their full circle and cubics by their controls.
fn contour_points(contour: &BoardContour) -> Vec<Point2> {
    contour
        .segments()
        .iter()
        .flat_map(|segment| match segment {
            crate::BoardContourSegment::Line(line) => {
                vec![line.start().clone(), line.end().clone()]
            }
            crate::BoardContourSegment::CircularArc(arc) => {
                let radius = arc.radius().clone();
                vec![
                    Point2::new(
                        arc.center().x.clone() - radius.clone(),
                        arc.center().y.clone() - radius.clone(),
                    ),
                    Point2::new(
                        arc.center().x.clone() + radius.clone(),
                        arc.center().y.clone() + radius,
                    ),
                ]
            }
            crate::BoardContourSegment::CubicBezier(bezier) => vec![
                bezier.start().clone(),
                bezier.control0().clone(),
                bezier.control1().clone(),
                bezier.end().clone(),
            ],
        })
        .collect()
}

/// Compute coordinate extrema in input order. Empty input and unresolved
/// comparisons cannot provide an obstacle box.
fn bounds_box(
    points: &[Point2],
    source: &str,
) -> Result<(Point2, Real, Real), TscircuitRoutingError> {
    let Some(first) = points.first() else {
        return Err(TscircuitRoutingError::InvalidGeometry(source.into()));
    };
    let mut min = first.clone();
    let mut max = first.clone();
    for point in &points[1..] {
        if compare(&point.x, &min.x, source)?.is_lt() {
            min.x = point.x.clone();
        }
        if compare(&point.x, &max.x, source)?.is_gt() {
            max.x = point.x.clone();
        }
        if compare(&point.y, &min.y, source)?.is_lt() {
            min.y = point.y.clone();
        }
        if compare(&point.y, &max.y, source)?.is_gt() {
            max.y = point.y.clone();
        }
    }
    let center = midpoint(&min, &max, source)?;
    Ok((center, max.x - min.x, max.y - min.y))
}

/// Average exact coordinates before projecting either component to binary64.
fn midpoint(left: &Point2, right: &Point2, field: &str) -> Result<Point2, TscircuitRoutingError> {
    Ok(Point2::new(
        ((left.x.clone() + right.x.clone()) / Real::from(2)).map_err(|source| {
            TscircuitRoutingError::Scalar {
                field: field.into(),
                source,
            }
        })?,
        ((left.y.clone() + right.y.clone()) / Real::from(2)).map_err(|source| {
            TscircuitRoutingError::Scalar {
                field: field.into(),
                source,
            }
        })?,
    ))
}

/// Rotate counterclockwise about the pad origin using the authored degree angle.
fn rotate_point(point: &Point2, degrees: &Real) -> Point2 {
    let radians = degrees.clone().to_radians();
    let sin = radians.clone().sin();
    let cos = radians.cos();
    Point2::new(
        point.x.clone() * cos.clone() - point.y.clone() * sin.clone(),
        point.x.clone() * sin + point.y.clone() * cos,
    )
}

/// Only a linear contour with four ordered rectangle corners avoids a boxing record.
fn is_axis_aligned_rectangle(contour: &BoardContour) -> bool {
    contour
        .linear_vertices()
        .is_some_and(|vertices| is_rectangle_points(&vertices))
}

/// Compare the two coordinates in order. An unequal X already proves separation.
fn routing_points_equal(
    first: &Point2,
    second: &Point2,
    field: &str,
) -> Result<bool, TscircuitRoutingError> {
    Ok(
        compare(&first.x, &second.x, field)?.is_eq()
            && compare(&first.y, &second.y, field)?.is_eq(),
    )
}

/// Require opposite extrema and the two remaining corners in cyclic order.
/// If the proof fails or remains undecided, record the boxing operation.
fn is_rectangle_points(points: &[Point2]) -> bool {
    let [a, b, c, d] = points else {
        return false;
    };
    if a.x.predicate_ne(&c.x) != Some(true) || a.y.predicate_ne(&c.y) != Some(true) {
        return false;
    }
    let corner = |p: &Point2, x: &Point2, y: &Point2| {
        p.x.predicate_eq(&x.x) == Some(true) && p.y.predicate_eq(&y.y) == Some(true)
    };
    (corner(b, a, c) && corner(d, c, a)) || (corner(b, c, a) && corner(d, a, c))
}

/// Require a one-to-one association between physical conductors and nonblank
/// protocol names. Return the indices available for inclusive via spans.
fn conductor_ids(problem: &RoutingProblem) -> Result<BTreeSet<TraceLayer>, TscircuitRoutingError> {
    let mut layers = BTreeSet::new();
    let mut names = BTreeSet::new();
    for alias in &problem.layer_aliases {
        if alias.name.trim().is_empty() || !names.insert(&alias.name) || !layers.insert(alias.layer)
        {
            return Err(TscircuitRoutingError::InvalidGeometry(format!(
                "invalid conductor alias {} ({})",
                alias.name, alias.layer.0
            )));
        }
    }
    Ok(layers)
}

/// Resolve a conductor index using the validated protocol aliases.
fn layer_name(problem: &RoutingProblem, layer: TraceLayer) -> Result<&str, TscircuitRoutingError> {
    problem
        .layer_aliases
        .iter()
        .find(|alias| alias.layer == layer)
        .map(|alias| alias.name.as_str())
        .ok_or_else(|| TscircuitRoutingError::UnknownLayer(format!("{}", layer.0)))
}

/// Resolve an imported name literally. The conductor order in JSON is immaterial.
fn layer_by_name(
    problem: &RoutingProblem,
    name: &str,
) -> Result<TraceLayer, TscircuitRoutingError> {
    problem
        .layer_aliases
        .iter()
        .find(|alias| alias.name == name)
        .map(|alias| alias.layer)
        .ok_or_else(|| TscircuitRoutingError::UnknownLayer(name.into()))
}

/// Decode a required array of records while keeping their numeric tokens borrowed.
fn records<'a>(
    object: &RawFields<'a>,
    name: &str,
    field: &str,
) -> Result<Vec<RawFields<'a>>, TscircuitRoutingError> {
    object
        .get(name)
        .and_then(|raw| serde_json::from_str(raw).ok())
        .ok_or_else(|| TscircuitRoutingError::InvalidField(field.into()))
}

/// Read an exact position, known layer and provably positive width.
fn import_wire_point(
    problem: &RoutingProblem,
    value: &RawFields<'_>,
    field: &str,
    numeric_imports: &mut Vec<TscircuitRoutingNumericImport>,
) -> Result<WirePoint, TscircuitRoutingError> {
    let point = import_point(value, field, numeric_imports)?;
    let layer = layer_by_name(problem, &string_field(value, "layer", field)?)?;
    let width = real_field(value, "width", field, numeric_imports)?;
    if !positive(&width, &format!("{field}.width"))? {
        return Err(TscircuitRoutingError::InvalidRoute(format!(
            "{field}.width is not positive"
        )));
    }
    Ok(WirePoint {
        point,
        layer,
        width,
    })
}

/// Consume X before Y so the import receipt follows coordinate order.
fn import_point(
    value: &RawFields<'_>,
    field: &str,
    numeric_imports: &mut Vec<TscircuitRoutingNumericImport>,
) -> Result<Point2, TscircuitRoutingError> {
    Ok(Point2::new(
        real_field(value, "x", field, numeric_imports)?,
        real_field(value, "y", field, numeric_imports)?,
    ))
}

/// Require a JSON number and parse the original validated token as an exact real.
/// Keep its spelling, including exponent and trailing zeros, alongside the display.
fn real_field(
    value: &RawFields<'_>,
    name: &str,
    field: &str,
    numeric_imports: &mut Vec<TscircuitRoutingNumericImport>,
) -> Result<Real, TscircuitRoutingError> {
    let path = format!("{field}.{name}");
    let source = value
        .get(name)
        .filter(|token| matches!(token.as_bytes().first(), Some(b'-' | b'0'..=b'9')))
        .ok_or_else(|| TscircuitRoutingError::InvalidField(path.clone()))?;
    let exact = Real::from_str(source).map_err(|source| TscircuitRoutingError::Scalar {
        field: path.clone(),
        source,
    })?;
    numeric_imports.push(TscircuitRoutingNumericImport {
        field: path,
        source: source.into(),
        value_display: exact.to_string(),
    });
    Ok(exact)
}

/// Decode a required JSON string, including any escaped name characters.
fn string_field(
    value: &RawFields<'_>,
    name: &str,
    field: &str,
) -> Result<String, TscircuitRoutingError> {
    value
        .get(name)
        .and_then(|raw| serde_json::from_str(raw).ok())
        .ok_or_else(|| TscircuitRoutingError::InvalidField(format!("{field}.{name}")))
}

/// Preserve the strict comparison receipt when validation cannot decide an order.
fn compare(left: &Real, right: &Real, field: &str) -> Result<Ordering, TscircuitRoutingError> {
    match hyperlimit::compare_reals(left, right, crate::PREDICATE_POLICY) {
        PredicateOutcome::Decided { value, .. } => Ok(value),
        PredicateOutcome::Unknown { needed, stage } => Err(TscircuitRoutingError::Undecided {
            field: field.into(),
            needed,
            stage,
        }),
    }
}

/// Test a dimension against zero with the same strict policy used for geometry.
fn positive(value: &Real, field: &str) -> Result<bool, TscircuitRoutingError> {
    Ok(compare(value, &Real::zero(), field)?.is_gt())
}

/// Preserve all three process states when constructing a HyperPath via.
fn drill_intent(plating: Plating) -> ViaDrillIntent {
    match plating {
        Plating::Plated => ViaDrillIntent::Plated,
        Plating::NonPlated => ViaDrillIntent::NonPlated,
        Plating::Unspecified => ViaDrillIntent::Unspecified,
    }
}

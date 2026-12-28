//! Review retained boards and negotiated paths in SVG and HTML.
//!
//! Each consumed source scalar rounds to nearest binary64 with ties to even.
//! Conversion uses a −4096 refinement floor, without a total work or memory
//! limit. The audit retains the bits and a separate fixed-point display.
//! Placement, trigonometry and bounds use binary64. Nonfinite results and
//! vanished required dimensions fail before publication. Nearby points
//! can still coincide. SVG and HTML give no clearance or topology guarantee.
//!
//! SVG uses the board coordinates directly. The positive Y axis points down
//! on screen, so an increasing mathematical angle appears clockwise. The
//! [SVG sweep flag](https://www.w3.org/TR/SVG2/paths.html#PathDataEllipticalArcCommands)
//! describes increasing angles in the supplied coordinates.

use std::fmt::{Display, Formatter, Write};

use hyperlattice::Point2;
use hyperpath::{ArcDirection, ExplicitArcSweepClass, ExplicitCircularArc, TraceLayer};
use hyperreal::Real;

use crate::{
    BoardSide, Circuit, CopperZoneConnection, CopperZoneFill, DrillShape, PadShape, PcbLayout,
};
use crate::{NegotiatedRouteConflictGeometry, NegotiatedRouteReport, NegotiatedRouteStatus};

/// Native PCB SVG rendering policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PcbSvgOptions {
    /// Fractional digits per projection record, from 1 through 65,535.
    /// Storage grows with this count. SVG coordinates use binary64 display formatting.
    pub decimal_places: usize,
    /// Display-space margin around the board bounds.
    pub margin: usize,
    /// Optional physical copper layer after placement. `None` overlays every layer.
    pub layer: Option<TraceLayer>,
}

impl Default for PcbSvgOptions {
    /// Overlay all conductors with a 20-unit margin and six audit decimals.
    fn default() -> Self {
        Self {
            decimal_places: 6,
            margin: 20,
            layer: None,
        }
    }
}

/// Audit record for one exact PCB scalar projected into SVG.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PcbSvgProjection {
    /// Semantic source field.
    pub field: String,
    /// Source display for inspection. Retain the native model for exact replay.
    pub source_display: String,
    /// Nearest-even input to display arithmetic, before any placement transform.
    /// Recover the signed value with [`f64::from_bits`].
    pub binary64_bits: u64,
    /// Fixed-point audit text at the requested precision. SVG attributes use
    /// binary64 display formatting and can include subsequent transforms.
    pub audit_decimal: String,
}

/// Native PCB SVG artifact and its numeric projection audit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct PcbSvgReport {
    /// Standalone SVG document.
    pub svg: String,
    /// Every consumed source projection, including angles and repeated fields.
    pub projections: Vec<PcbSvgProjection>,
}

/// Native negotiated-routing iteration SVG policy.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteSvgOptions {
    /// Zero-based pass label. A single-frame query takes the first match.
    pub iteration: usize,
    /// Fractional digits per projection record, from 1 through 65,535.
    /// Storage grows with this count. SVG coordinates use binary64 display formatting.
    pub decimal_places: usize,
    /// Display-space margin around the board bounds.
    pub margin: usize,
    /// Optional conductor layer; `None` overlays every layer.
    pub layer: Option<TraceLayer>,
}

impl Default for NegotiatedRouteSvgOptions {
    /// Show pass zero on all layers with six audit decimals and a 20-unit margin.
    fn default() -> Self {
        Self {
            iteration: 0,
            decimal_places: 6,
            margin: 20,
            layer: None,
        }
    }
}

/// Standalone negotiated-routing iteration view and projection audit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteSvgReport {
    /// Standalone SVG document.
    pub svg: String,
    /// Rendered zero-based router pass.
    pub iteration: usize,
    /// Terminal status of the complete routing run.
    pub status: NegotiatedRouteStatus,
    /// Provisional planar path edges and layer transitions rendered.
    pub rendered_edges: usize,
    /// Over-subscribed resources rendered.
    pub rendered_conflicts: usize,
    /// Typed failures retained by this pass.
    pub failures: usize,
    /// Every source projection consumed while preparing the frame.
    pub projections: Vec<PcbSvgProjection>,
}

/// Self-contained negotiated-routing replay viewer policy.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteHtmlOptions {
    /// Fractional digits per projection record, from 1 through 65,535.
    /// Storage grows with this count. SVG coordinates use binary64 display formatting.
    pub decimal_places: usize,
    /// Display-space margin around the board bounds.
    pub margin: usize,
    /// Optional conductor layer; `None` overlays every layer.
    pub layer: Option<TraceLayer>,
    /// Human-readable document title.
    pub title: String,
}

impl Default for NegotiatedRouteHtmlOptions {
    /// Title the replay and show all layers using the standard margin and audit precision.
    fn default() -> Self {
        Self {
            decimal_places: 6,
            margin: 20,
            layer: None,
            title: "HyperCircuit negotiated-route replay".into(),
        }
    }
}

/// Standalone interactive routing replay and aggregate projection audit.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct NegotiatedRouteHtmlReport {
    /// Self-contained HTML document.
    pub html: String,
    /// Terminal status of the complete routing run.
    pub status: NegotiatedRouteStatus,
    /// Number of retained passes embedded in the viewer.
    pub rendered_iterations: usize,
    /// Provisional path edges and layer transitions across every pass.
    pub rendered_edges: usize,
    /// Over-subscribed resources across every pass.
    pub rendered_conflicts: usize,
    /// Typed failures across every pass.
    pub failures: usize,
    /// Ordered source projections concatenated across retained passes.
    pub projections: Vec<PcbSvgProjection>,
}

/// Failure to render one retained negotiated-routing pass.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum NegotiatedRouteSvgError {
    /// Shared PCB projection failed.
    Pcb(
        /// Original structural or projection failure.
        PcbSvgError,
    ),
    /// The report does not retain any routing passes.
    EmptyReport,
    /// The report does not retain the requested pass.
    UnknownIteration(
        /// Requested pass number.
        usize,
    ),
}

impl Display for NegotiatedRouteSvgError {
    /// Name the missing pass or propagate the shared PCB diagnostic.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Pcb(error) => Display::fmt(error, formatter),
            Self::EmptyReport => formatter.write_str("negotiated route report has no iterations"),
            Self::UnknownIteration(iteration) => {
                write!(
                    formatter,
                    "negotiated route iteration {iteration} is absent"
                )
            }
        }
    }
}

impl std::error::Error for NegotiatedRouteSvgError {
    /// Expose the PCB rendering failure for a retained pass.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Pcb(source) => Some(source),
            _ => None,
        }
    }
}

impl From<PcbSvgError> for NegotiatedRouteSvgError {
    /// Keep the original PCB error in the iteration failure chain.
    fn from(error: PcbSvgError) -> Self {
        Self::Pcb(error)
    }
}

/// Failure while preparing a PCB review image.
#[derive(Clone, Debug, Eq, PartialEq)]
pub enum PcbSvgError {
    /// Stitching resources were denied before the complete via inventory was available.
    Stitching(
        /// Original grid limit or solver denial.
        crate::ZoneStitchingError,
    ),
    /// Structural validation failed or a placed pad referenced an absent conductor.
    InvalidLayout,
    /// The audit precision is zero or exceeds the formatter's 16-bit limit.
    InvalidPrecision(
        /// Requested fractional digits per scalar.
        usize,
    ),
    /// Checked conversion to finite binary64 failed for a source scalar.
    Projection {
        /// Source coordinate, angle or dimension being read.
        field: String,
        /// Original failure, including overflow, unresolved zero or exhaustion.
        source: hyperreal::Problem,
    },
    /// A derived coordinate, angle or dimension overflowed in display arithmetic.
    NonFinite(
        /// Derived quantity whose binary64 result was not finite.
        String,
    ),
    /// A required positive extent vanished in binary64.
    CollapsedDimension(
        /// Dimension or parent feature that would be invisible.
        String,
    ),
    /// Distinct arc endpoints became a single SVG position.
    CollapsedArc(
        /// Route or boundary segment that would disappear.
        String,
    ),
    /// A strict radial cross sign was unavailable for an unclassified arc.
    UndecidedSweep {
        /// Segment requiring the large-arc decision.
        field: String,
        /// Refinement requested by the predicate.
        needed: hyperlimit::RefinementNeed,
        /// Last stage reached by Hyperlimit.
        stage: hyperlimit::Escalation,
    },
    /// No exterior contour was available for review bounds.
    Empty,
}

impl Display for PcbSvgError {
    /// Identify the refused field or the structural, outline or stitching failure.
    fn fmt(&self, formatter: &mut Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Stitching(error) => std::fmt::Display::fmt(error, formatter),
            Self::InvalidLayout => formatter.write_str("cannot render an invalid PCB layout"),
            Self::InvalidPrecision(places) => {
                write!(
                    formatter,
                    "PCB preview requires 1 to 65535 decimal places, got {places}"
                )
            }
            Self::Projection { field, source } => {
                write!(formatter, "PCB projection {field}: {source}")
            }
            Self::CollapsedDimension(field) => {
                write!(formatter, "collapsed PCB dimension: {field}")
            }
            Self::CollapsedArc(field) => {
                write!(formatter, "coincident projected endpoints: {field}")
            }
            Self::UndecidedSweep {
                field,
                needed,
                stage,
            } => write!(
                formatter,
                "undecided sweep at {field} ({stage:?}, {needed:?})"
            ),
            Self::NonFinite(field) => write!(formatter, "non-finite PCB field: {field}"),
            Self::Empty => formatter.write_str("PCB layout has no renderable exterior"),
        }
    }
}

impl std::error::Error for PcbSvgError {
    /// Expose the scalar or stitching failure that prevented publication.
    fn source(&self) -> Option<&(dyn std::error::Error + 'static)> {
        match self {
            Self::Stitching(error) => Some(error),
            Self::Projection { source, .. } => Some(source),
            _ => None,
        }
    }
}

impl NegotiatedRouteReport {
    /// Embed an SVG per retained pass, aggregate visible counts and keep every
    /// projection in storage order, including states with repeated iteration
    /// labels. Reject empty histories or any failed frame.
    /// The caller supplies the matching board. All frames reside in memory.
    pub fn replay_html(
        &self,
        layout: &PcbLayout,
        options: NegotiatedRouteHtmlOptions,
    ) -> Result<NegotiatedRouteHtmlReport, NegotiatedRouteSvgError> {
        if self.iteration_states.is_empty() {
            return Err(NegotiatedRouteSvgError::EmptyReport);
        }
        let mut views = Vec::with_capacity(self.iteration_states.len());
        for state in &self.iteration_states {
            views.push(self.render_iteration(
                state,
                layout,
                Projector::new(options.decimal_places)?,
                options.margin,
                options.layer,
            )?);
        }
        let rendered_edges = views.iter().map(|view| view.rendered_edges).sum();
        let rendered_conflicts = views.iter().map(|view| view.rendered_conflicts).sum();
        let failures = views.iter().map(|view| view.failures).sum();
        let mut projections = Vec::new();
        for view in &mut views {
            projections.append(&mut view.projections);
        }
        let layer = options
            .layer
            .map_or_else(|| "all".into(), |layer| layer.0.to_string());
        let mut html = format!(
            "<!doctype html>\n<html lang=\"en\"><head><meta charset=\"utf-8\"><meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"><title>{}</title>\n",
            xml(&options.title)
        );
        html.push_str(
            r#"<style>
:root{color-scheme:dark;font-family:ui-monospace,SFMono-Regular,Consolas,monospace;background:#0f1117;color:#e7e9ee}
*{box-sizing:border-box}body{margin:0;min-height:100vh;display:grid;grid-template-rows:auto 1fr;background:#0f1117}
header{display:flex;flex-wrap:wrap;align-items:center;gap:.8rem;padding:.8rem 1rem;border-bottom:1px solid #343946;background:#171b24}
h1{font:600 1rem system-ui,sans-serif;margin:0 auto 0 0}.controls{display:flex;align-items:center;gap:.5rem}
button,input{accent-color:#4cc9f0}button{border:1px solid #4b5263;border-radius:.35rem;background:#262c38;color:inherit;padding:.3rem .65rem}
button:disabled{opacity:.4}.metrics{min-width:20rem;color:#b9c0ce}.stage{display:grid;place-items:center;overflow:auto;padding:1rem}
.route-frame{width:min(100%,80rem)}.route-frame[hidden]{display:none}.route-frame svg{display:block;width:100%;height:auto;max-height:calc(100vh - 7rem)}
</style></head>
"#,
        );
        writeln!(
            html,
            "<body data-status=\"{:?}\" data-layer=\"{}\"><header><h1>{}</h1><div class=\"controls\"><button id=\"previous\" type=\"button\" aria-label=\"Previous pass\">Previous</button><input id=\"pass\" type=\"range\" min=\"0\" max=\"{}\" value=\"0\" step=\"1\" aria-label=\"Routing pass\"><button id=\"next\" type=\"button\" aria-label=\"Next pass\">Next</button></div><output id=\"metrics\" class=\"metrics\"></output></header><main class=\"stage\">",
            self.status,
            layer,
            xml(&options.title),
            views.len() - 1,
        )
        .expect("writing to String cannot fail");
        for (index, view) in views.iter().enumerate() {
            writeln!(
                html,
                "<section class=\"route-frame\" data-position=\"{index}\" data-iteration=\"{}\" data-edges=\"{}\" data-conflicts=\"{}\" data-failures=\"{}\"{}>{}</section>",
                view.iteration,
                view.rendered_edges,
                view.rendered_conflicts,
                view.failures,
                if index == 0 { "" } else { " hidden" },
                view.svg,
            )
            .expect("writing to String cannot fail");
        }
        html.push_str(
            r##"</main><script>
const frames=[...document.querySelectorAll(".route-frame")];
const pass=document.querySelector("#pass");
const previous=document.querySelector("#previous");
const next=document.querySelector("#next");
const metrics=document.querySelector("#metrics");
function show(position){
  const bounded=Math.max(0,Math.min(frames.length-1,Number(position)));
  frames.forEach((frame,index)=>frame.hidden=index!==bounded);
  pass.value=String(bounded);
  previous.disabled=bounded===0;
  next.disabled=bounded===frames.length-1;
  const frame=frames[bounded];
  metrics.textContent=`pass ${frame.dataset.iteration} · ${frame.dataset.edges} edges · ${frame.dataset.conflicts} conflicts · ${frame.dataset.failures} failures`;
}
pass.addEventListener("input",event=>show(event.target.value));
previous.addEventListener("click",()=>show(Number(pass.value)-1));
next.addEventListener("click",()=>show(Number(pass.value)+1));
document.addEventListener("keydown",event=>{
  if(event.key==="ArrowLeft")show(Number(pass.value)-1);
  if(event.key==="ArrowRight")show(Number(pass.value)+1);
});
show(0);
</script></body></html>
"##,
        );
        Ok(NegotiatedRouteHtmlReport {
            html,
            status: self.status,
            rendered_iterations: views.len(),
            rendered_edges,
            rendered_conflicts,
            failures,
            projections,
        })
    }

    /// Draw the first retained state matching the requested iteration label.
    /// Filter planar edges by layer, transitions by either endpoint and via
    /// conflicts by inclusive span. Count every failure regardless of layer.
    /// Reject invalid precision before selecting the pass. Missing states,
    /// empty outlines and failed projections return errors.
    /// The caller supplies the board used for this routing run.
    pub fn iteration_svg(
        &self,
        layout: &PcbLayout,
        options: NegotiatedRouteSvgOptions,
    ) -> Result<NegotiatedRouteSvgReport, NegotiatedRouteSvgError> {
        let projector = Projector::new(options.decimal_places)?;
        let state = self
            .iteration_states
            .iter()
            .find(|state| state.iteration == options.iteration)
            .ok_or(NegotiatedRouteSvgError::UnknownIteration(options.iteration))?;
        self.render_iteration(state, layout, projector, options.margin, options.layer)
    }

    /// Render this state directly. A replay must not look it up again by
    /// label because the label need not uniquely identify a retained state.
    fn render_iteration(
        &self,
        state: &crate::NegotiatedRouteIterationState,
        layout: &PcbLayout,
        mut projector: Projector,
        margin: usize,
        layer_filter: Option<TraceLayer>,
    ) -> Result<NegotiatedRouteSvgReport, NegotiatedRouteSvgError> {
        if layout.outline.exterior.segments().is_empty() {
            return Err(PcbSvgError::Empty.into());
        }
        let exterior = projector.contour("outline.exterior", &layout.outline.exterior)?;
        let cutouts = layout
            .outline
            .cutouts
            .iter()
            .enumerate()
            .map(|(index, contour)| projector.contour(&format!("outline.cutout[{index}]"), contour))
            .collect::<Result<Vec<_>, _>>()?;
        let mut bounds = Bounds::default();
        include_contour_bounds(&mut bounds, &exterior);
        let [min_x, min_y, width, height] = bounds.view_box(margin)?;
        let mut svg = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{min_x} {min_y} {width} {height}\" data-iteration=\"{}\" data-status=\"{:?}\">\n",
            state.iteration, self.status
        );
        writeln!(
            svg,
            "<path d=\"{}\" fill=\"#171b24\" stroke=\"#8a93a5\" stroke-width=\"0.35\"/>",
            svg_contour_path(&exterior)?
        )
        .expect("writing to String cannot fail");
        for cutout in &cutouts {
            writeln!(
                svg,
                "<path d=\"{}\" fill=\"#ffffff\" stroke=\"#8a93a5\" stroke-width=\"0.35\"/>",
                svg_contour_path(cutout)?
            )
            .expect("writing to String cannot fail");
        }
        let mut rendered_edges = 0_usize;
        for (net_index, net) in state.nets.iter().enumerate() {
            for (path_index, path) in net.paths.iter().enumerate() {
                for (edge_index, edge) in path.windows(2).enumerate() {
                    let first = &edge[0];
                    let second = &edge[1];
                    if first.layer == second.layer {
                        if layer_filter.is_some_and(|layer| layer != first.layer) {
                            continue;
                        }
                        let start = projector.point(
                            &format!(
                                "iteration[{}].net[{net_index}].path[{path_index}].edge[{edge_index}].start",
                                state.iteration
                            ),
                            &first.center,
                        )?;
                        let end = projector.point(
                            &format!(
                                "iteration[{}].net[{net_index}].path[{path_index}].edge[{edge_index}].end",
                                state.iteration
                            ),
                            &second.center,
                        )?;
                        writeln!(
                            svg,
                            "<line data-net=\"{}\" data-layer=\"{}\" data-path=\"{}\" data-edge=\"{}\" x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"{}\" stroke-width=\"0.65\" stroke-linecap=\"round\"/>",
                            xml(net.net.as_str()),
                            first.layer.0,
                            path_index,
                            edge_index,
                            start.0,
                            start.1,
                            end.0,
                            end.1,
                            route_layer_color(first.layer),
                        )
                        .expect("writing to String cannot fail");
                    } else {
                        if layer_filter
                            .is_some_and(|layer| layer != first.layer && layer != second.layer)
                        {
                            continue;
                        }
                        let center = projector.point(
                            &format!(
                                "iteration[{}].net[{net_index}].path[{path_index}].via[{edge_index}]",
                                state.iteration
                            ),
                            &first.center,
                        )?;
                        writeln!(
                            svg,
                            "<circle data-net=\"{}\" data-via=\"true\" data-from-layer=\"{}\" data-to-layer=\"{}\" cx=\"{}\" cy=\"{}\" r=\"0.8\" fill=\"#f4d35e\" stroke=\"#111\" stroke-width=\"0.2\"/>",
                            xml(net.net.as_str()),
                            first.layer.0,
                            second.layer.0,
                            center.0,
                            center.1,
                        )
                        .expect("writing to String cannot fail");
                    }
                    rendered_edges = rendered_edges.saturating_add(1);
                }
            }
        }
        let mut rendered_conflicts = 0_usize;
        for (index, conflict) in state.conflicts.iter().enumerate() {
            let nets = conflict
                .nets
                .iter()
                .map(|net| net.as_str())
                .collect::<Vec<_>>()
                .join(",");
            match &conflict.geometry {
                NegotiatedRouteConflictGeometry::Node { center, layer } => {
                    if layer_filter.is_some_and(|selected| selected != *layer) {
                        continue;
                    }
                    let center = projector.point(
                        &format!("iteration[{}].conflict[{index}]", state.iteration),
                        center,
                    )?;
                    writeln!(
                        svg,
                        "<circle data-conflict=\"node\" data-nets=\"{}\" data-layer=\"{}\" cx=\"{}\" cy=\"{}\" r=\"1.25\" fill=\"#ff3b30\"/>",
                        xml(&nets), layer.0, center.0, center.1
                    )
                    .expect("writing to String cannot fail");
                }
                NegotiatedRouteConflictGeometry::Segment { start, end, layer } => {
                    if layer_filter.is_some_and(|selected| selected != *layer) {
                        continue;
                    }
                    let start = projector.point(
                        &format!("iteration[{}].conflict[{index}].start", state.iteration),
                        start,
                    )?;
                    let end = projector.point(
                        &format!("iteration[{}].conflict[{index}].end", state.iteration),
                        end,
                    )?;
                    writeln!(
                        svg,
                        "<line data-conflict=\"segment\" data-nets=\"{}\" data-layer=\"{}\" x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"#ff3b30\" stroke-width=\"1.8\"/>",
                        xml(&nets), layer.0, start.0, start.1, end.0, end.1
                    )
                    .expect("writing to String cannot fail");
                }
                NegotiatedRouteConflictGeometry::DiagonalCell {
                    lower_left,
                    upper_right,
                    layer,
                } => {
                    if layer_filter.is_some_and(|selected| selected != *layer) {
                        continue;
                    }
                    let lower_left = projector.point(
                        &format!(
                            "iteration[{}].conflict[{index}].lower_left",
                            state.iteration
                        ),
                        lower_left,
                    )?;
                    let upper_right = projector.point(
                        &format!(
                            "iteration[{}].conflict[{index}].upper_right",
                            state.iteration
                        ),
                        upper_right,
                    )?;
                    writeln!(
                        svg,
                        "<rect data-conflict=\"diagonal-cell\" data-nets=\"{}\" data-layer=\"{}\" x=\"{}\" y=\"{}\" width=\"{}\" height=\"{}\" fill=\"#ff3b3044\" stroke=\"#ff3b30\" stroke-width=\"0.5\"/>",
                        xml(&nets),
                        layer.0,
                        lower_left.0.min(upper_right.0),
                        lower_left.1.min(upper_right.1),
                        positive_extent((upper_right.0 - lower_left.0).abs(), "diagonal-cell.width")?,
                        positive_extent((upper_right.1 - lower_left.1).abs(), "diagonal-cell.height")?,
                    )
                    .expect("writing to String cannot fail");
                }
                NegotiatedRouteConflictGeometry::Via {
                    center,
                    start_layer,
                    end_layer,
                } => {
                    if layer_filter.is_some_and(|layer| layer < *start_layer || layer > *end_layer)
                    {
                        continue;
                    }
                    let center = projector.point(
                        &format!("iteration[{}].conflict[{index}]", state.iteration),
                        center,
                    )?;
                    writeln!(
                        svg,
                        "<circle data-conflict=\"via\" data-nets=\"{}\" data-from-layer=\"{}\" data-to-layer=\"{}\" cx=\"{}\" cy=\"{}\" r=\"1.5\" fill=\"none\" stroke=\"#ff3b30\" stroke-width=\"0.8\"/>",
                        xml(&nets), start_layer.0, end_layer.0, center.0, center.1
                    )
                    .expect("writing to String cannot fail");
                }
            }
            rendered_conflicts = rendered_conflicts.saturating_add(1);
        }
        for (index, failure) in state.failures.iter().enumerate() {
            writeln!(
                svg,
                "<metadata data-failure-index=\"{index}\" data-failure=\"{}\"/>",
                xml(&format!("{failure:?}"))
            )
            .expect("writing to String cannot fail");
        }
        svg.push_str("</svg>\n");
        Ok(NegotiatedRouteSvgReport {
            svg,
            iteration: state.iteration,
            status: self.status,
            rendered_edges,
            rendered_conflicts,
            failures: state.failures.len(),
            projections: projector.projections,
        })
    }
}

/// Cycle through eight display colors by conductor ID. Colors can repeat.
fn route_layer_color(layer: TraceLayer) -> &'static str {
    /// Cycle these SVG strokes by layer index for same-layer route
    /// edges. The separate `data-layer` value identifies the conductor
    /// even when two layers share a color.
    const COLORS: [&str; 8] = [
        "#4cc9f0", "#f72585", "#80ed99", "#ff9f1c", "#b5179e", "#ffd166", "#00b4d8", "#ef476f",
    ];
    COLORS[layer.0 as usize % COLORS.len()]
}

impl PcbLayout {
    /// Renders board contours, copper zones, routes, vias, placed pads, and origins.
    ///
    /// Check the audit precision before validating the board.
    /// The copper filter uses placed layers. An unknown local pad layer
    /// returns [`PcbSvgError::InvalidLayout`] even in an overlay.
    /// Include realized stitching vias.
    /// Placement origins stay visible on all layers. The projection log
    /// covers source scalars, excluding subsequent finite transforms.
    /// Reject overflow, lost positive stroke or land dimensions and partial
    /// arcs with coincident projected endpoints. Visible overlaps and small
    /// gaps can still change. The zone graphics show authored boundaries.
    pub fn to_svg(
        &self,
        circuit: &Circuit,
        options: PcbSvgOptions,
    ) -> Result<PcbSvgReport, PcbSvgError> {
        let mut projector = Projector::new(options.decimal_places)?;
        if !circuit.validate().is_valid() || !self.validate(circuit).is_valid() {
            return Err(PcbSvgError::InvalidLayout);
        }
        if self.outline.exterior.segments().is_empty() {
            return Err(PcbSvgError::Empty);
        }
        let exterior = projector.contour("outline.exterior", &self.outline.exterior)?;
        let mut bounds = Bounds::default();
        include_contour_bounds(&mut bounds, &exterior);
        let cutouts = self
            .outline
            .cutouts
            .iter()
            .enumerate()
            .map(|(index, contour)| projector.contour(&format!("outline.cutout[{index}]"), contour))
            .collect::<Result<Vec<_>, _>>()?;
        let zones = self
            .zones
            .iter()
            .filter(|zone| options.layer.is_none_or(|layer| layer == zone.layer))
            .map(|zone| {
                projector
                    .points(
                        &format!("zone.{}.boundary", zone.id.as_str()),
                        &zone.boundary,
                    )
                    .map(|points| (zone, points))
            })
            .collect::<Result<Vec<_>, _>>()?;
        let mut routes = Vec::new();
        for route in self
            .routes
            .iter()
            .filter(|route| options.layer.is_none_or(|layer| layer == route.layer))
        {
            let width =
                projector.dimension(&format!("route.{}.width", route.id.as_str()), &route.width)?;
            let segments = route
                .segments
                .iter()
                .enumerate()
                .map(|(index, segment)| match segment {
                    crate::PcbRouteSegment::Line(segment) => Ok(RenderedRouteSegment::Line {
                        start: projector.point(
                            &format!("route.{}.segment[{index}].start", route.id.as_str()),
                            segment.start(),
                        )?,
                        end: projector.point(
                            &format!("route.{}.segment[{index}].end", route.id.as_str()),
                            segment.end(),
                        )?,
                    }),
                    crate::PcbRouteSegment::CircularArc(arc) => projector.arc(
                        &format!("route.{}.segment[{index}]", route.id.as_str()),
                        arc,
                    ),
                    crate::PcbRouteSegment::CubicBezier(bezier) => {
                        Ok(RenderedRouteSegment::CubicBezier {
                            start: projector.point(
                                &format!("route.{}.segment[{index}].start", route.id.as_str()),
                                bezier.start(),
                            )?,
                            control0: projector.point(
                                &format!("route.{}.segment[{index}].control0", route.id.as_str()),
                                bezier.control0(),
                            )?,
                            control1: projector.point(
                                &format!("route.{}.segment[{index}].control1", route.id.as_str()),
                                bezier.control1(),
                            )?,
                            end: projector.point(
                                &format!("route.{}.segment[{index}].end", route.id.as_str()),
                                bezier.end(),
                            )?,
                        })
                    }
                })
                .collect::<Result<Vec<_>, PcbSvgError>>()?;
            routes.push((route, width, segments));
        }
        let stitching = self
            .realize_stitching_vias()
            .map_err(PcbSvgError::Stitching)?;
        let mut vias = Vec::new();
        for via in self.vias.iter().chain(&stitching.vias).filter(|via| {
            options
                .layer
                .is_none_or(|layer| layer >= via.start_layer && layer <= via.end_layer)
        }) {
            let center =
                projector.point(&format!("via.{}.center", via.id.as_str()), &via.center)?;
            let land_radius = projector.radius(
                &format!("via.{}.land_diameter", via.id.as_str()),
                &via.land_diameter,
            )?;
            let drill_radius = projector.radius(
                &format!("via.{}.drill_diameter", via.id.as_str()),
                &via.drill_diameter,
            )?;
            vias.push((via, center, land_radius, drill_radius));
        }
        let mut placements = Vec::new();
        let mut placed_pads = Vec::new();
        for placement in &self.placements {
            let origin = projector.point(
                &format!("placement.{}.position", placement.instance.as_str()),
                &placement.position,
            )?;
            let rotation = projector.value(
                &format!("placement.{}.rotation", placement.instance.as_str()),
                &placement.rotation_degrees,
            )?;
            let pattern = self
                .land_patterns
                .iter()
                .find(|pattern| pattern.id == placement.land_pattern)
                .expect("validated placement land pattern must exist");
            for pad in &pattern.pads {
                if !pad
                    .visible_on_layer(&self.stackup, placement.side, options.layer)
                    .ok_or(PcbSvgError::InvalidLayout)?
                {
                    continue;
                }
                let field = format!(
                    "placement.{}.pad.{}",
                    placement.instance.as_str(),
                    pad.id.as_str()
                );
                let center_field = format!("{field}.center");
                let local = projector.point(&center_field, &pad.center)?;
                let center = finite_point(
                    transform(local, origin, rotation, placement.side),
                    &center_field,
                )?;
                let pad_rotation =
                    projector.value(&format!("{field}.rotation"), &pad.rotation_degrees)?;
                let rendered_rotation = match placement.side {
                    BoardSide::Front => rotation + pad_rotation,
                    BoardSide::Back => rotation - pad_rotation,
                };
                let place_offset = |offset| {
                    let offset = rotate(offset, pad_rotation);
                    finite_point(
                        transform(
                            (local.0 + offset.0, local.1 + offset.1),
                            origin,
                            rotation,
                            placement.side,
                        ),
                        &field,
                    )
                };
                let shape = match &pad.shape {
                    PadShape::Circle { diameter } => RenderedPadShape::Circle {
                        radius: projector.radius(&format!("{field}.diameter"), diameter)?,
                    },
                    PadShape::Rectangle { width, height } => RenderedPadShape::Rectangle {
                        width: projector.dimension(&format!("{field}.width"), width)?,
                        height: projector.dimension(&format!("{field}.height"), height)?,
                        radius: 0.0,
                    },
                    PadShape::RoundedRectangle {
                        width,
                        height,
                        corner_radius,
                    } => RenderedPadShape::Rectangle {
                        width: projector.dimension(&format!("{field}.width"), width)?,
                        height: projector.dimension(&format!("{field}.height"), height)?,
                        radius: projector
                            .value(&format!("{field}.corner_radius"), corner_radius)?,
                    },
                    PadShape::Obround { width, height } => {
                        let width = projector.dimension(&format!("{field}.width"), width)?;
                        let height = projector.dimension(&format!("{field}.height"), height)?;
                        RenderedPadShape::Rectangle {
                            width,
                            height,
                            radius: positive_extent(width.min(height) / 2.0, &field)?,
                        }
                    }
                    PadShape::Polygon { vertices } => {
                        let points = vertices
                            .iter()
                            .enumerate()
                            .map(|(index, vertex)| {
                                projector
                                    .point(&format!("{field}.vertex[{index}]"), vertex)
                                    .and_then(place_offset)
                            })
                            .collect::<Result<Vec<_>, _>>()?;
                        RenderedPadShape::Polygon { points }
                    }
                };
                if let RenderedPadShape::Rectangle { width, height, .. } = &shape {
                    if !rendered_rotation.is_finite() {
                        return Err(PcbSvgError::NonFinite(format!("{field}.rotation")));
                    }
                    finite_point((center.0 - width / 2.0, center.1 - height / 2.0), &field)?;
                }
                let drill = match &pad.drill {
                    Some(DrillShape::Round { diameter }) => Some(RenderedDrill::Round {
                        radius: projector.radius(&format!("{field}.drill"), diameter)?,
                    }),
                    Some(DrillShape::Slot { start, end, width }) => {
                        let slot_start = projector.point(&format!("{field}.slot_start"), start)?;
                        let slot_end = projector.point(&format!("{field}.slot_end"), end)?;
                        Some(RenderedDrill::Slot {
                            start: place_offset(slot_start)?,
                            end: place_offset(slot_end)?,
                            width: projector.dimension(&format!("{field}.slot_width"), width)?,
                        })
                    }
                    None => None,
                };
                placed_pads.push(RenderedPad {
                    instance: placement.instance.as_str().into(),
                    pattern: pattern.id.as_str().into(),
                    pad: pad.id.as_str().into(),
                    center,
                    rotation: rendered_rotation,
                    shape,
                    drill,
                });
            }
            placements.push((placement, origin));
        }

        let [min_x, min_y, width, height] = bounds.view_box(options.margin)?;
        let mut svg = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{min_x} {min_y} {width} {height}\">\n"
        );
        svg.push_str("<defs>\n");
        for (index, (zone, _)) in zones.iter().enumerate() {
            if let CopperZoneFill::Hatched {
                line_width,
                gap,
                angle_degrees,
            } = &zone.fill
            {
                let line_width = projector.dimension(
                    &format!("zone.{}.hatch.line_width", zone.id.as_str()),
                    line_width,
                )?;
                let gap = projector.value(&format!("zone.{}.hatch.gap", zone.id.as_str()), gap)?;
                let angle = projector.value(
                    &format!("zone.{}.hatch.angle", zone.id.as_str()),
                    angle_degrees,
                )?;
                let pitch = positive_extent(
                    line_width + gap,
                    &format!("zone.{}.hatch.pitch", zone.id.as_str()),
                )?;
                writeln!(
                    svg,
                    "<pattern id=\"zone-hatch-{index}\" patternUnits=\"userSpaceOnUse\" width=\"{pitch}\" height=\"{pitch}\" patternTransform=\"rotate({angle})\"><line x1=\"0\" y1=\"0\" x2=\"{pitch}\" y2=\"0\" stroke=\"#b87333\" stroke-width=\"{line_width}\"/></pattern>"
                )
                .expect("writing to String cannot fail");
            }
        }
        svg.push_str("</defs>\n");
        svg.push_str("<g stroke-linecap=\"round\" stroke-linejoin=\"round\">\n");
        writeln!(
            svg,
            "<path d=\"{}\" fill=\"#222831\" stroke=\"#111\" stroke-width=\"0.8\"/>",
            svg_contour_path(&exterior)?
        )
        .expect("writing to String cannot fail");
        for contour in &cutouts {
            writeln!(
                svg,
                "<path d=\"{}\" fill=\"#fff\" stroke=\"#111\" stroke-width=\"0.8\"/>",
                svg_contour_path(contour)?
            )
            .expect("writing to String cannot fail");
        }
        for (index, (zone, points)) in zones.iter().enumerate() {
            let fill = match &zone.fill {
                CopperZoneFill::Solid => "#b8733355".to_owned(),
                CopperZoneFill::Hatched { .. } => format!("url(#zone-hatch-{index})"),
            };
            let connection = match &zone.connection {
                CopperZoneConnection::Solid => "solid",
                CopperZoneConnection::Isolated => "isolated",
                CopperZoneConnection::ThermalRelief { .. } => "thermal-relief",
            };
            let clearance = projector.value(
                &format!("zone.{}.clearance", zone.id.as_str()),
                &zone.clearance,
            )?;
            let island_mode = match (
                zone.islands.remove_unconnected,
                zone.islands.minimum_area.is_some(),
            ) {
                (false, false) => "retain",
                (true, false) => "remove-all-unconnected",
                (true, true) => "remove-unconnected-below-area",
                (false, true) => unreachable!("validated zone island policy"),
            };
            let minimum_area = zone
                .islands
                .minimum_area
                .as_ref()
                .map(|area| {
                    projector.value(
                        &format!("zone.{}.islands.minimum_area", zone.id.as_str()),
                        area,
                    )
                })
                .transpose()?
                .unwrap_or_default();
            writeln!(
                svg,
                "<polygon data-source=\"{}\" data-net=\"{}\" data-layer=\"{}\" data-priority=\"{}\" data-clearance=\"{}\" data-connection=\"{}\" data-island-mode=\"{}\" data-island-area-min=\"{}\" points=\"{}\" fill=\"{}\" stroke=\"#b87333\" stroke-width=\"0.4\"/>",
                xml(zone.id.as_str()),
                xml(zone.net.as_str()),
                zone.layer.0,
                zone.priority,
                clearance,
                connection,
                island_mode,
                minimum_area,
                svg_points(points),
                fill,
            )
            .expect("writing to String cannot fail");
        }
        for (route, width, segments) in &routes {
            for segment in segments {
                match segment {
                    RenderedRouteSegment::Line { start, end } => writeln!(
                        svg,
                        "<line data-source=\"{}\" data-net=\"{}\" data-layer=\"{}\" x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"#f4a261\" stroke-width=\"{width}\"/>",
                        xml(route.id.as_str()),
                        xml(route.net.as_str()),
                        route.layer.0,
                        start.0,
                        start.1,
                        end.0,
                        end.1
                    ),
                    RenderedRouteSegment::Arc {
                        center,
                        radius,
                        sweep_class: ExplicitArcSweepClass::FullCircle,
                        ..
                    } => writeln!(
                        svg,
                        "<circle data-source=\"{}\" data-net=\"{}\" data-layer=\"{}\" cx=\"{}\" cy=\"{}\" r=\"{radius}\" fill=\"none\" stroke=\"#f4a261\" stroke-width=\"{width}\"/>",
                        xml(route.id.as_str()),
                        xml(route.net.as_str()),
                        route.layer.0,
                        center.0,
                        center.1
                    ),
                    RenderedRouteSegment::Arc {
                        radius,
                        start,
                        end,
                        sweep,
                        sweep_class,
                        ..
                    } => writeln!(
                        svg,
                        "<path data-source=\"{}\" data-net=\"{}\" data-layer=\"{}\" d=\"M {} {} A {radius} {radius} 0 {} {} {} {}\" fill=\"none\" stroke=\"#f4a261\" stroke-width=\"{width}\"/>",
                        xml(route.id.as_str()),
                        xml(route.net.as_str()),
                        route.layer.0,
                        start.0,
                        start.1,
                        usize::from(*sweep_class == ExplicitArcSweepClass::GreaterThanHalfTurn),
                        usize::from(*sweep),
                        end.0,
                        end.1
                    ),
                    RenderedRouteSegment::CubicBezier {
                        start,
                        control0,
                        control1,
                        end,
                    } => writeln!(
                        svg,
                        "<path data-source=\"{}\" data-net=\"{}\" data-layer=\"{}\" d=\"M {} {} C {} {}, {} {}, {} {}\" fill=\"none\" stroke=\"#f4a261\" stroke-width=\"{width}\"/>",
                        xml(route.id.as_str()),
                        xml(route.net.as_str()),
                        route.layer.0,
                        start.0,
                        start.1,
                        control0.0,
                        control0.1,
                        control1.0,
                        control1.1,
                        end.0,
                        end.1
                    ),
                }
                .expect("writing to String cannot fail");
            }
        }
        for (via, (x, y), land_radius, drill_radius) in &vias {
            writeln!(
                svg,
                "<circle data-source=\"{}\" data-net=\"{}\" cx=\"{x}\" cy=\"{y}\" r=\"{}\" fill=\"#f4a261\" stroke=\"#111\" stroke-width=\"0.3\"/>",
                xml(via.id.as_str()),
                xml(via.net.as_str()),
                land_radius
            )
            .expect("writing to String cannot fail");
            writeln!(
                svg,
                "<circle cx=\"{x}\" cy=\"{y}\" r=\"{}\" fill=\"#fff\"/>",
                drill_radius
            )
            .expect("writing to String cannot fail");
        }
        for pad in &placed_pads {
            let attributes = format!(
                "data-instance=\"{}\" data-land-pattern=\"{}\" data-pad=\"{}\"",
                xml(&pad.instance),
                xml(&pad.pattern),
                xml(&pad.pad)
            );
            match &pad.shape {
                RenderedPadShape::Circle { radius } => writeln!(
                    svg,
                    "<circle {attributes} cx=\"{}\" cy=\"{}\" r=\"{}\" fill=\"#f4a261\" stroke=\"#111\" stroke-width=\"0.25\"/>",
                    pad.center.0,
                    pad.center.1,
                    radius
                ),
                RenderedPadShape::Rectangle {
                    width,
                    height,
                    radius,
                } => writeln!(
                    svg,
                    "<rect {attributes} x=\"{}\" y=\"{}\" width=\"{width}\" height=\"{height}\" rx=\"{radius}\" transform=\"rotate({} {} {})\" fill=\"#f4a261\" stroke=\"#111\" stroke-width=\"0.25\"/>",
                    pad.center.0 - width / 2.0,
                    pad.center.1 - height / 2.0,
                    pad.rotation,
                    pad.center.0,
                    pad.center.1
                ),
                RenderedPadShape::Polygon { points } => writeln!(
                    svg,
                    "<polygon {attributes} points=\"{}\" fill=\"#f4a261\" stroke=\"#111\" stroke-width=\"0.25\"/>",
                    svg_points(points)
                ),
            }
            .expect("writing to String cannot fail");
            if let Some(drill) = &pad.drill {
                match drill {
                    RenderedDrill::Round { radius } => writeln!(
                        svg,
                        "<circle cx=\"{}\" cy=\"{}\" r=\"{}\" fill=\"#fff\"/>",
                        pad.center.0,
                        pad.center.1,
                        radius
                    ),
                    RenderedDrill::Slot { start, end, width } => writeln!(
                        svg,
                        "<line x1=\"{}\" y1=\"{}\" x2=\"{}\" y2=\"{}\" stroke=\"#fff\" stroke-width=\"{width}\"/>",
                        start.0, start.1, end.0, end.1
                    ),
                }
                .expect("writing to String cannot fail");
            }
        }
        for (placement, (x, y)) in &placements {
            writeln!(
                svg,
                "<g data-instance=\"{}\" stroke=\"#63c5da\" stroke-width=\"0.5\"><line x1=\"{}\" y1=\"{y}\" x2=\"{}\" y2=\"{y}\"/><line x1=\"{x}\" y1=\"{}\" x2=\"{x}\" y2=\"{}\"/></g>",
                xml(placement.instance.as_str()),
                x - 2.0,
                x + 2.0,
                y - 2.0,
                y + 2.0
            )
            .expect("writing to String cannot fail");
        }
        svg.push_str("</g>\n</svg>\n");
        Ok(PcbSvgReport {
            svg,
            projections: projector.projections,
        })
    }
}

/// Finite path data shared by board contours and routed traces.
enum RenderedRouteSegment {
    /// Straight stroke or edge between projected endpoints.
    Line {
        /// Traversal origin.
        start: (f64, f64),
        /// Traversal destination.
        end: (f64, f64),
    },
    /// Circular support and traversal data for SVG arcs or a complete route circle.
    Arc {
        /// Projected center used by bounds and full route circles.
        center: (f64, f64),
        /// Support radius in board units.
        radius: f64,
        /// First point along the selected sweep.
        start: (f64, f64),
        /// Last point along the selected sweep.
        end: (f64, f64),
        /// Positive-angle flag in the unchanged board coordinate system.
        sweep: bool,
        /// Source sweep after resolving any missing radial sign.
        sweep_class: ExplicitArcSweepClass,
    },
    /// Cubic path with its two original control handles projected separately.
    CubicBezier {
        /// Point at parameter zero.
        start: (f64, f64),
        /// Handle adjacent to the start.
        control0: (f64, f64),
        /// Handle adjacent to the end.
        control1: (f64, f64),
        /// Point at parameter one.
        end: (f64, f64),
    },
}

/// Projected pad outline before adding its drill and source attributes.
enum RenderedPadShape {
    /// Disk centered on the placed pad.
    Circle {
        /// Half the projected diameter.
        radius: f64,
    },
    /// Oriented rectangle, including rounded and obround pads.
    Rectangle {
        /// Local extent along the first pad axis.
        width: f64,
        /// Local extent along the second pad axis.
        height: f64,
        /// Zero for a square corner and half the shorter side for an obround.
        radius: f64,
    },
    /// Explicit polygon whose vertices already include local rotation and placement.
    Polygon {
        /// Projected board vertices in authored sequence.
        points: Vec<(f64, f64)>,
    },
}

/// One visible land with stable identifiers for SVG data attributes.
struct RenderedPad {
    /// Component instance owning this occurrence.
    instance: String,
    /// Reusable land pattern identifier.
    pattern: String,
    /// Pad identifier within the pattern.
    pad: String,
    /// Board-space pivot for rectangles, circles and round drills.
    center: (f64, f64),
    /// Degrees for rectangle rotation, subtracting the pad angle on the back.
    rotation: f64,
    /// Finite outline selected from the authored pad family.
    shape: RenderedPadShape,
    /// Optional opening drawn over this land.
    drill: Option<RenderedDrill>,
}

/// Finite drill graphics for a visible pad.
enum RenderedDrill {
    /// Concentric circular hole.
    Round {
        /// Opening radius in board units.
        radius: f64,
    },
    /// Round-ended stroke between transformed slot centers.
    Slot {
        /// First cap center after pad rotation and placement.
        start: (f64, f64),
        /// Last cap center after pad rotation and placement.
        end: (f64, f64),
        /// Stroke width and cap diameter.
        width: f64,
    },
}

/// Require finite board coordinates after composing display transforms.
fn finite_point(point: (f64, f64), field: &str) -> Result<(f64, f64), PcbSvgError> {
    if !point.0.is_finite() || !point.1.is_finite() {
        return Err(PcbSvgError::NonFinite(field.into()));
    }
    Ok(point)
}

/// A finite source diameter can halve to zero, and a sum can overflow.
fn positive_extent(value: f64, field: &str) -> Result<f64, PcbSvgError> {
    if !value.is_finite() {
        return Err(PcbSvgError::NonFinite(field.into()));
    }
    if value <= 0.0 {
        return Err(PcbSvgError::CollapsedDimension(field.into()));
    }
    Ok(value)
}

/// Reflect local X on the back, then rotate and translate in binary64 board space.
fn transform(
    local: (f64, f64),
    origin: (f64, f64),
    rotation_degrees: f64,
    side: BoardSide,
) -> (f64, f64) {
    let local_x = match side {
        BoardSide::Front => local.0,
        BoardSide::Back => -local.0,
    };
    let angle = rotation_degrees.to_radians();
    let cosine = angle.cos();
    let sine = angle.sin();
    (
        origin.0 + local_x * cosine - local.1 * sine,
        origin.1 + local_x * sine + local.1 * cosine,
    )
}

/// Rotate a local pad vertex or drill endpoint about the pad origin in degrees.
fn rotate(point: (f64, f64), rotation_degrees: f64) -> (f64, f64) {
    let angle = rotation_degrees.to_radians();
    let cosine = angle.cos();
    let sine = angle.sin();
    (
        point.0 * cosine - point.1 * sine,
        point.0 * sine + point.1 * cosine,
    )
}

/// Collect scalar projections for one board or routing frame, in consumption order.
struct Projector {
    /// Fixed fractional precision for the audit text only.
    decimal_places: usize,
    /// One record per successful conversion, including repeated fields.
    projections: Vec<PcbSvgProjection>,
}

impl Projector {
    /// Check the audit precision before formatting. Rust panics when a
    /// dynamic precision exceeds the range of its 16-bit argument.
    fn new(decimal_places: usize) -> Result<Self, PcbSvgError> {
        if !(1..=usize::from(u16::MAX)).contains(&decimal_places) {
            return Err(PcbSvgError::InvalidPrecision(decimal_places));
        }
        Ok(Self {
            decimal_places,
            projections: Vec::new(),
        })
    }

    /// Project a vertex list in order, indexing field names for diagnostics.
    fn points(&mut self, field: &str, points: &[Point2]) -> Result<Vec<(f64, f64)>, PcbSvgError> {
        points
            .iter()
            .enumerate()
            .map(|(index, point)| self.point(&format!("{field}[{index}]"), point))
            .collect()
    }

    /// Project each native path segment, keeping its traversal and sweep classification.
    fn contour(
        &mut self,
        field: &str,
        contour: &crate::BoardContour,
    ) -> Result<Vec<RenderedRouteSegment>, PcbSvgError> {
        contour
            .segments()
            .iter()
            .enumerate()
            .map(|(index, segment)| match segment {
                crate::BoardContourSegment::Line(line) => Ok(RenderedRouteSegment::Line {
                    start: self.point(&format!("{field}[{index}].start"), line.start())?,
                    end: self.point(&format!("{field}[{index}].end"), line.end())?,
                }),
                crate::BoardContourSegment::CircularArc(arc) => {
                    self.arc(&format!("{field}[{index}]"), arc)
                }
                crate::BoardContourSegment::CubicBezier(bezier) => {
                    Ok(RenderedRouteSegment::CubicBezier {
                        start: self.point(&format!("{field}[{index}].start"), bezier.start())?,
                        control0: self
                            .point(&format!("{field}[{index}].control0"), bezier.control0())?,
                        control1: self
                            .point(&format!("{field}[{index}].control1"), bezier.control1())?,
                        end: self.point(&format!("{field}[{index}].end"), bezier.end())?,
                    })
                }
            })
            .collect()
    }

    /// SVG uses the same coordinate pairs. Increasing the angle selects
    /// the positive sweep even though the Y axis points down on screen.
    /// Use the source chord and cross, never rounded endpoints, to choose
    /// the full, large or small arc. Preserve the source construction's
    /// endpoint policy without claiming a new incidence certificate.
    fn arc(
        &mut self,
        field: &str,
        arc: &ExplicitCircularArc,
    ) -> Result<RenderedRouteSegment, PcbSvgError> {
        let center = self.point(&format!("{field}.center"), arc.center())?;
        let radius = self.dimension(&format!("{field}.radius"), arc.radius())?;
        let start = self.point(&format!("{field}.start"), arc.start())?;
        let end = self.point(&format!("{field}.end"), arc.end())?;
        let sweep = arc.direction() == ArcDirection::Ccw;
        let facts = arc.facts();
        let sweep_class = match facts.sweep_class {
            ExplicitArcSweepClass::Unknown => {
                let sign = crate::predicate::required_sign(&facts.radial_cross).map_err(|why| {
                    PcbSvgError::UndecidedSweep {
                        field: field.into(),
                        needed: why.needed,
                        stage: why.stage,
                    }
                })?;
                if sign == hyperlimit::Sign::Zero {
                    ExplicitArcSweepClass::HalfTurn
                } else if (sign == hyperlimit::Sign::Positive) == sweep {
                    ExplicitArcSweepClass::LessThanHalfTurn
                } else {
                    ExplicitArcSweepClass::GreaterThanHalfTurn
                }
            }
            class => class,
        };
        if start == end && sweep_class != ExplicitArcSweepClass::FullCircle {
            return Err(PcbSvgError::CollapsedArc(field.into()));
        }
        Ok(RenderedRouteSegment::Arc {
            center,
            radius,
            start,
            end,
            sweep,
            sweep_class,
        })
    }

    /// Project X before Y and propagate the first missing finite coordinate.
    fn point(&mut self, field: &str, point: &Point2) -> Result<(f64, f64), PcbSvgError> {
        Ok((
            self.value(&format!("{field}.x"), &point.x)?,
            self.value(&format!("{field}.y"), &point.y)?,
        ))
    }

    /// Reject a required positive size lost in the first rounding.
    fn dimension(&mut self, field: &str, value: &Real) -> Result<f64, PcbSvgError> {
        positive_extent(self.value(field, value)?, field)
    }

    /// Audit the source diameter and check the radius that SVG consumes.
    fn radius(&mut self, field: &str, diameter: &Real) -> Result<f64, PcbSvgError> {
        positive_extent(self.value(field, diameter)? / 2.0, field)
    }

    /// Round from the native definition independently of cached approximations.
    /// Keep the bits even when the fixed-point display would round to zero.
    fn value(&mut self, field: &str, value: &Real) -> Result<f64, PcbSvgError> {
        let finite = value
            .to_f64_rounded(-4096)
            .map_err(|source| PcbSvgError::Projection {
                field: field.into(),
                source,
            })?;
        self.projections.push(PcbSvgProjection {
            field: field.into(),
            source_display: value.to_string(),
            binary64_bits: finite.to_bits(),
            audit_decimal: format!("{:.*}", self.decimal_places, finite),
        });
        Ok(finite)
    }
}

/// Include line endpoints, full support-circle boxes and cubic control hulls.
/// These finite bounds can exceed the visible span.
fn include_contour_bounds(bounds: &mut Bounds, contour: &[RenderedRouteSegment]) {
    for segment in contour {
        match segment {
            RenderedRouteSegment::Line { start, end } => {
                bounds.include(start.0, start.1);
                bounds.include(end.0, end.1);
            }
            RenderedRouteSegment::Arc { center, radius, .. } => {
                bounds.include(center.0 - radius, center.1 - radius);
                bounds.include(center.0 + radius, center.1 + radius);
            }
            RenderedRouteSegment::CubicBezier {
                start,
                control0,
                control1,
                end,
            } => {
                for point in [start, control0, control1, end] {
                    bounds.include(point.0, point.1);
                }
            }
        }
    }
}

/// Emit one closed path in traversal order or an empty string for no segments.
/// A full turn needs two commands because SVG skips a coincident endpoint.
/// Structurally validated board contours already exclude single-edge circles.
fn svg_contour_path(contour: &[RenderedRouteSegment]) -> Result<String, PcbSvgError> {
    let Some(first) = contour.first() else {
        return Ok(String::new());
    };
    let start = match first {
        RenderedRouteSegment::Line { start, .. }
        | RenderedRouteSegment::Arc { start, .. }
        | RenderedRouteSegment::CubicBezier { start, .. } => start,
    };
    let mut path = format!("M {} {}", start.0, start.1);
    for segment in contour {
        match segment {
            RenderedRouteSegment::Line { end, .. } => {
                path.push_str(&format!(" L {} {}", end.0, end.1));
            }
            RenderedRouteSegment::Arc {
                center,
                radius,
                start,
                end,
                sweep,
                sweep_class,
            } => {
                if *sweep_class == ExplicitArcSweepClass::FullCircle {
                    let opposite = finite_point(
                        (
                            center.0 + (center.0 - start.0),
                            center.1 + (center.1 - start.1),
                        ),
                        "contour.antipode",
                    )?;
                    if opposite == *start {
                        return Err(PcbSvgError::CollapsedArc("contour".into()));
                    }
                    path.push_str(&format!(
                        " A {radius} {radius} 0 0 {} {} {}",
                        usize::from(*sweep),
                        opposite.0,
                        opposite.1
                    ));
                }
                path.push_str(&format!(
                    " A {radius} {radius} 0 {} {} {} {}",
                    usize::from(*sweep_class == ExplicitArcSweepClass::GreaterThanHalfTurn),
                    usize::from(*sweep),
                    end.0,
                    end.1
                ));
            }
            RenderedRouteSegment::CubicBezier {
                control0,
                control1,
                end,
                ..
            } => {
                path.push_str(&format!(
                    " C {} {}, {} {}, {} {}",
                    control0.0, control0.1, control1.0, control1.1, end.0, end.1
                ));
            }
        }
    }
    path.push_str(" Z");
    Ok(path)
}

/// Axis-aligned review bounds initialized by the first included point.
#[derive(Default)]
struct Bounds {
    /// Leftmost included coordinate before the margin.
    min_x: f64,
    /// Smallest included vertical coordinate.
    min_y: f64,
    /// Rightmost included coordinate before the margin.
    max_x: f64,
    /// Largest included vertical coordinate.
    max_y: f64,
    /// Whether a point has initialized all four extrema.
    valid: bool,
}

impl Bounds {
    /// Expand the exterior by the display margin. Subtraction can overflow
    /// even when all four extrema fit individually.
    fn view_box(&self, margin: usize) -> Result<[f64; 4], PcbSvgError> {
        let margin = margin as f64;
        let x = self.min_x - margin;
        let y = self.min_y - margin;
        let width = self.max_x - self.min_x + 2.0 * margin;
        let height = self.max_y - self.min_y + 2.0 * margin;
        finite_point((x, y), "viewBox")?;
        positive_extent(width, "viewBox")?;
        positive_extent(height, "viewBox")?;
        Ok([x, y, width, height])
    }

    /// Seed or extend each component range with a projected point.
    fn include(&mut self, x: f64, y: f64) {
        if self.valid {
            self.min_x = self.min_x.min(x);
            self.min_y = self.min_y.min(y);
            self.max_x = self.max_x.max(x);
            self.max_y = self.max_y.max(y);
        } else {
            self.min_x = x;
            self.min_y = y;
            self.max_x = x;
            self.max_y = y;
            self.valid = true;
        }
    }
}

/// Format projected coordinate pairs as a space-separated SVG point list.
fn svg_points(points: &[(f64, f64)]) -> String {
    points
        .iter()
        .map(|(x, y)| format!("{x},{y}"))
        .collect::<Vec<_>>()
        .join(" ")
}

/// Escape the five markup characters for text or quoted attributes.
fn xml(value: &str) -> String {
    value
        .replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
        .replace('\'', "&apos;")
}

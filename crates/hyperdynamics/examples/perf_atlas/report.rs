//! Resource readers and completion receipts for the concrete results returned by dynamics jobs.
use super::{
    AdaptiveTaylorEvolution, BoxN, ClockEvolution, CoordinateField, DyadicInterval,
    EvolutionReport, ExpressionField, FieldTaylorModel, FlowNoiseEvolution, FlowNoiseReport,
    FlowSensitivity, FlowTaylorEvolution, FlowTaylorProgram, FlowTaylorReport, IntervalMatrix,
    IntervalVector, PicardReport, QrEvolution, ReachabilityReport, Shaped,
};
use hyperdynamics::field::EnclosedVectorField;

/// Structure of a result: `nodes` counts pieces (segments, windows, cells,
/// graph nodes), `depth` a Taylor order, subdivision depth or graph depth, and
/// `bits` the largest endpoint mantissa of the reported enclosure.
pub(super) trait Measure {
    /// Read shape from the returned object after the measured call.
    fn measure(&self) -> Option<perf_atlas::Shape>;
}

/// Largest absolute endpoint mantissa bit count, zero for an empty set.
fn interval_bits(x: &DyadicInterval) -> u64 {
    x.bounds().map_or(0, |(lo, hi, _)| lo.bits().max(hi.bits()))
}

/// Maximum stored mantissa across all state coordinates.
fn box_bits<const N: usize>(b: &BoxN<DyadicInterval, N>) -> u64 {
    b.lanes().map_or(0, |lanes| {
        lanes.iter().map(interval_bits).max().unwrap_or(0)
    })
}

/// Convert the fixture-sized counts to atlas storage units.
fn shape(nodes: usize, depth: usize, bits: u64) -> Option<perf_atlas::Shape> {
    Some(perf_atlas::Shape {
        nodes: nodes as u64,
        depth: depth as u64,
        bits,
    })
}

/// Expression graph: `nodes`, longest output path and largest constant.
fn definition_shape(
    definition: &hypersolve::expression_program::ExpressionDefinition,
) -> Option<perf_atlas::Shape> {
    use hypersolve::expression_program::ExpressionNode;
    let mut depth = vec![0u64; definition.nodes.len()];
    let mut bits = 0;
    for (index, node) in definition.nodes.iter().enumerate() {
        depth[index] = match node {
            ExpressionNode::Constant(value) => {
                bits = bits.max(
                    perf_atlas::Shape::from_scalars(
                        [value],
                        1 << 16,
                        perf_atlas::ScalarNodes::Maximum,
                    )?
                    .bits,
                );
                0
            }
            ExpressionNode::Variable(_) => 0,
            ExpressionNode::Unary { input, .. } => depth[*input] + 1,
            ExpressionNode::Binary { left, right, .. } => depth[*left].max(depth[*right]) + 1,
        };
    }
    Some(perf_atlas::Shape {
        nodes: definition.nodes.len() as u64,
        depth: definition
            .outputs
            .iter()
            .map(|&o| depth[o])
            .max()
            .unwrap_or(0),
        bits,
    })
}

impl<T: Measure, E> Measure for Result<T, E> {
    /// Forward a successful result to its owning reader and omit shape on error.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        self.as_ref().ok()?.measure()
    }
}
impl<const N: usize> Measure for IntervalVector<DyadicInterval, N> {
    /// Count stored state lanes and the largest endpoint mantissa.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.lanes().map_or(0, |lanes| lanes.len()),
            0,
            box_bits(self),
        )
    }
}
impl<const N: usize> Measure for IntervalMatrix<DyadicInterval, N, N> {
    /// Count stored matrix entries and the largest endpoint mantissa.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        let bits = self.rows().map_or(0, |rows| {
            rows.iter().flatten().map(interval_bits).max().unwrap_or(0)
        });
        shape(self.rows().map_or(0, |_| N * N), 0, bits)
    }
}
impl<const N: usize> Measure for ExpressionField<N> {
    /// Describe the source graph, including its stored constants.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        definition_shape(self.identity().source())
    }
}
impl<const N: usize> Measure for CoordinateField<N> {
    /// Describe the graph of the transformed derivative field.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        self.transformed_field().measure()
    }
}
impl<const N: usize> Measure for FieldTaylorModel<N> {
    /// Count output lanes and report polynomial order and range bits.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        Some(perf_atlas::Shape {
            depth: self.request().order as u64,
            ..self.image().measure()?
        })
    }
}
/// `nodes`: graph nodes over every stage; `depth`: the deepest stage graph.
impl<const N: usize> Measure for FlowTaylorProgram<N> {
    /// Sum all stage nodes and take independent maxima of depth and constant size.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        self.stages()
            .iter()
            .try_fold(perf_atlas::Shape::default(), |a, stage| {
                let b = definition_shape(stage.program().definition())?;
                Some(perf_atlas::Shape {
                    nodes: a.nodes.checked_add(b.nodes)?,
                    depth: a.depth.max(b.depth),
                    bits: a.bits.max(b.bits),
                })
            })
    }
}
impl<const N: usize> Measure for PicardReport<N> {
    /// Report one first-order proof and the end-enclosure bits.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(1, 1, self.end_enclosure().map_or(0, box_bits))
    }
}
impl<const N: usize> Measure for FlowTaylorReport<N> {
    /// Report one step at its prepared order and the certified endpoint bits.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            1,
            self.program().order(),
            self.end_enclosure().map_or(0, box_bits),
        )
    }
}
/// `nodes`: affine noise columns of the end state.
impl<const N: usize> Measure for FlowNoiseReport<N> {
    /// Count retained columns and use the exact order from the step evidence.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        let end = self.end_state()?;
        shape(
            end.columns().map_or(0, <[_]>::len),
            self.evidence().program().order(),
            box_bits(end.enclosure()),
        )
    }
}
impl<const N: usize> Measure for EvolutionReport<N> {
    /// Count accepted first-order segments and measure the final enclosure.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.segments().len(),
            1,
            self.end_enclosure().map_or(0, box_bits),
        )
    }
}
impl<const N: usize> Measure for FlowTaylorEvolution<N> {
    /// Count certified segments and report their fixed Taylor order.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.segments().len(),
            self.program().order(),
            self.end_enclosure().map_or(0, box_bits),
        )
    }
}
impl<const N: usize> Measure for FlowNoiseEvolution<N> {
    /// Count completed affine segments and measure the final state enclosure.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.segments().len(),
            self.program().order(),
            self.end_state().map_or(0, |end| box_bits(end.enclosure())),
        )
    }
}
/// `nodes`: completed frame windows.
impl<const N: usize> Measure for QrEvolution<N> {
    /// Count completed windows with their configured Taylor order or Picard depth one.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.completed_windows().len(),
            self.options().taylor_order.unwrap_or(1),
            self.source_end_enclosure().map_or(0, box_bits),
        )
    }
}
/// `depth`: the highest Taylor order any segment selected.
impl<const N: usize> Measure for AdaptiveTaylorEvolution<N> {
    /// Use the maximum order selected across retained segments.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.segments().len(),
            self.segments()
                .map(|s| s.program().order())
                .max()
                .unwrap_or(0),
            self.end_enclosure().map_or(0, box_bits),
        )
    }
}
/// `nodes`: subdivision cells; `depth`: the deepest cell.
impl<const N: usize> Measure for ReachabilityReport<N> {
    /// Count retained cells, maximum subdivision depth and endpoint-cover bits.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        let bits = self
            .end_cover()
            .map_or(0, |cover| cover.boxes().map(box_bits).max().unwrap_or(0));
        shape(
            self.cells().len(),
            self.cells()
                .iter()
                .map(|c| c.depth() as usize)
                .max()
                .unwrap_or(0),
            bits,
        )
    }
}
impl<const N: usize> Measure for ClockEvolution<N> {
    /// Count completed normalized-clock segments and their endpoint bits.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.segments().len(),
            1,
            self.end_enclosure().map_or(0, box_bits),
        )
    }
}

impl<const N: usize, S> Measure for FlowSensitivity<N, S> {
    /// Count derivative steps and the largest number of nonconstant terms
    /// retained by any step. Every series starts with the identity. A zero
    /// term can end it early. With no steps the depth is zero. Read bits
    /// from the whole-horizon derivative matrix.
    fn measure(&self) -> Option<perf_atlas::Shape> {
        shape(
            self.steps().len(),
            self.steps()
                .iter()
                .map(|step| step.terms().len() - 1)
                .max()
                .unwrap_or(0),
            self.end_matrix()?.measure()?.bits,
        )
    }
}

/// The operation's own return value, erased across the fixture dimensions.
pub(super) type JobResult = perf_atlas::Checked<Option<Box<dyn Measure>>>;

/// A prepared callback. The harness reads any returned shape after measurement.
pub(super) type Job = Box<dyn Fn() -> Shaped<JobResult>>;

/// Read only the object retained by this execution.
fn read_shape(value: &JobResult) -> Option<perf_atlas::Shape> {
    value.as_ref().ok()?.as_ref()?.measure()
}

/// Preserve native preparation or evaluation diagnostics in the report.
pub(super) fn checked<T, E: std::fmt::Debug>(result: Result<T, E>) -> Result<T, String> {
    result.map_err(|error| format!("{error:?}"))
}

/// A successful kernel result can supply a shape. Keep the original error for failures.
pub(super) fn result_status<T, E: std::fmt::Debug>(value: &Result<T, E>) -> Result<(), String> {
    checked(value.as_ref()).map(|_| ())
}

/// Record completion after inspecting the report and retain successful results for the resource reader.
pub(super) fn measured<T: Measure + 'static>(
    run: impl Fn() -> T + 'static,
    status: impl Fn(&T) -> Result<(), String> + 'static,
) -> Job {
    Box::new(move || {
        let value = run();
        let result = status(&value).map(|()| Some(Box::new(value) as Box<dyn Measure>));
        Shaped::new(result, read_shape)
    })
}

/// Run an operation whose result has no registered shape, retaining failure diagnostics.
pub(super) fn status_only(run: impl Fn() -> Result<(), String> + 'static) -> Job {
    Box::new(move || Shaped::new(run().map(|()| None), read_shape))
}

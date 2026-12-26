//! Bounded parameter correspondences for coincident spatial curve segments.
use super::*;

/// A closed overlap with increasing bounds on both operands and its exact parameter map.
/// Cloning retains the shared correspondence, including the planar span evidence when present.
#[derive(Clone, Debug)]
pub struct CurveCurveOverlap {
    /// Closed interval in the first spatial chart.
    first: ParameterRange,
    /// Closed interval in the second spatial chart.
    second: ParameterRange,
    /// The original map, shared across clones and operand swaps.
    map: OverlapMap,
    /// Whether the current first operand was the original map's target.
    swapped: bool,
}

/// Native lines and angular sweeps use affine maps. Lifted planar and UV spans
/// retain the source correspondence, which may be nonlinear.
#[derive(Clone, Debug)]
enum OverlapMap {
    /// Map from first to second spatial parameter.
    Affine(
        /// Shared slope and translation for native line or angular parameters.
        Arc<AffineChart>,
    ),
    /// Map between original span-local parameters, with a chart on each side.
    Planar(
        /// Shared planar evidence and span charts for both spatial operands.
        Arc<PlanarOverlap>,
    ),
}

/// The selected planar component and the two charts needed to lift it to space.
#[derive(Debug)]
struct PlanarOverlap {
    /// Original oriented span correspondence.
    component: hypercurve::CurveIntersectionOverlap2,
    /// Affine maps from each local parameter to its spatial parameter.
    charts: [AffineChart; 2],
}

/// An invertible affine parameter map carried by a validated curve chart.
#[derive(Debug)]
struct AffineChart {
    /// Nonzero signed derivative of the spatial parameter with respect to the source parameter.
    scale: Real,
    /// Spatial parameter at source zero.
    offset: Real,
}

impl AffineChart {
    /// Evaluate the affine map without extracting selected coordinates.
    fn apply(&self, value: &Parameter) -> GeometryResult<Parameter> {
        value.affine_image(&self.scale, &self.offset)
    }

    /// Return the source parameter for a value in the target chart.
    fn inverse(&self, value: &Parameter) -> GeometryResult<Parameter> {
        let scale = (Real::one() / &self.scale).map_err(GeometryError::Numeric)?;
        value.affine_image(&scale, &(-&self.offset * &scale))
    }

    /// Compose the local span chart with the planar view's spatial chart.
    fn from_span(view: &PlanarView, index: usize) -> GeometryResult<Self> {
        let chart = view.curve.span_parameter_chart(index)?;
        let (start, end) = chart.endpoints();
        let scale = &view.scale * (end - start);
        let offset = &view.scale * start + &view.offset;
        Ok(Self { scale, offset })
    }

    /// Move the two oriented local bounds into increasing spatial order.
    fn spatial_range(
        &self,
        local: &hypercurve::CurveParameterRange2,
    ) -> GeometryResult<ParameterRange> {
        let a = self.apply(&local.start().clone().into())?;
        let b = self.apply(&local.end().clone().into())?;
        if a.compare(&b)? == Ordering::Greater {
            ParameterRange::new(b, a)
        } else {
            ParameterRange::new(a, b)
        }
    }
}

impl CurveCurveOverlap {
    /// Keep a proved affine spatial correspondence and its two ascending ranges.
    pub(super) fn affine(
        first: ParameterRange,
        second: ParameterRange,
        scale: Real,
        offset: Real,
    ) -> Self {
        Self {
            first,
            second,
            map: OverlapMap::Affine(Arc::new(AffineChart { scale, offset })),
            swapped: false,
        }
    }

    /// Lift a closed planar overlap with the affine embedding of each source span.
    pub(super) fn planar(
        component: &hypercurve::CurveIntersectionOverlap2,
        a: &PlanarView,
        b: &PlanarView,
    ) -> GeometryResult<Self> {
        let charts = [
            AffineChart::from_span(a, component.first_span_index())?,
            AffineChart::from_span(b, component.second_span_index())?,
        ];
        let first = charts[0].spatial_range(component.first_range())?;
        let second = charts[1].spatial_range(component.second_range())?;
        Ok(Self {
            first,
            second,
            map: OverlapMap::Planar(Arc::new(PlanarOverlap {
                component: component.clone(),
                charts,
            })),
            swapped: false,
        })
    }

    /// Exchange the operands and reverse the direction in which the retained map is used.
    pub(super) fn swap(&mut self) {
        std::mem::swap(&mut self.first, &mut self.second);
        self.swapped = !self.swapped;
    }

    /// Inclusive increasing bounds on the first curve.
    pub fn first_range(&self) -> &ParameterRange {
        &self.first
    }

    /// Inclusive increasing bounds on the second curve.
    pub fn second_range(&self) -> &ParameterRange {
        &self.second
    }

    /// Return the exact second parameter paired with a first parameter. An
    /// input outside the closed range gives `None`. Predicate, arithmetic
    /// and correspondence failures propagate under the strict geometry policy.
    pub fn second_parameter(&self, first: &Parameter) -> GeometryResult<Option<Parameter>> {
        self.paired_parameter(first, true)
    }

    /// Return the exact first parameter paired with a second parameter under
    /// the same range and failure contract as [`Self::second_parameter`].
    pub fn first_parameter(&self, second: &Parameter) -> GeometryResult<Option<Parameter>> {
        self.paired_parameter(second, false)
    }

    /// Bound the query in the caller's chart, then replay the native map or
    /// transport through the two planar charts in the requested direction.
    fn paired_parameter(
        &self,
        value: &Parameter,
        forward: bool,
    ) -> GeometryResult<Option<Parameter>> {
        crate::context::strict(|| {
            let range = if forward { &self.first } else { &self.second };
            if !range.contains(value)? {
                return Ok(None);
            }
            let forward = forward != self.swapped;
            let target = match &self.map {
                OverlapMap::Affine(chart) => {
                    if forward {
                        chart.apply(value)?
                    } else {
                        chart.inverse(value)?
                    }
                }
                OverlapMap::Planar(planar) => {
                    let PlanarOverlap { component, charts } = planar.as_ref();
                    let (src, dst) = if forward {
                        (&charts[0], &charts[1])
                    } else {
                        (&charts[1], &charts[0])
                    };
                    let mapped = src.inverse(value)?;
                    let local = mapped.curve_parameter();
                    let paired = if forward {
                        component.second_parameter(local)?
                    } else {
                        component.first_parameter(local)?
                    }
                    .ok_or(GeometryError::UnsupportedIntersection)?;
                    dst.apply(&paired.into())?
                }
            };
            Ok(Some(target))
        })
    }
}

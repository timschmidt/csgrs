//! Exact edge and pcurve parameter correspondence.

use super::*;

/// Exact relation from a face-local pcurve parameterization to an edge curve.
///
/// A BREP edge has one canonical 3D parameterization while each incident face
/// owns a pcurve parameterization. Those parameterizations need not be
/// affinely related: a native rational circular pcurve on a planar cap and an
/// angle-parameterized spatial circle are the canonical example.
#[derive(Clone, Debug)]
pub enum ParameterCorrespondence {
    /// `edge_parameter = scale * coordinate(pcurve(t)) + offset`.
    /// Whole-image admission proves an injective straight pcurve and its
    /// surface image; its parameter may be a retained point-order parameter.
    /// A regular plane chart also admits rational progress with isolated
    /// stationary parameters, retaining the authored chart while the spatial
    /// line uses its canonical parameter.
    Coordinate {
        /// Face-local coordinate used by the relation.
        axis: hypercurve::Axis2,
        /// Nonzero exact scale.
        scale: Real,
        /// Exact offset.
        offset: Real,
    },
    /// `edge_parameter = scale * pcurve_parameter + offset`.
    Affine {
        /// Nonzero exact scale.
        scale: Real,
        /// Exact offset.
        offset: Real,
    },
    /// The pcurve's directed angular sweep fraction spans the directed edge
    /// domain.
    ///
    /// This relation is valid only for a native circular-arc pcurve and a
    /// spatial circular arc. ArenaModel validation certifies the complete image,
    /// support frame, orientation, and sweep before publication.
    AngularSweep,
}

impl ParameterCorrespondence {
    /// Relate an edge parameter to a scaled chart coordinate on an iso pcurve.
    /// Reject a proved zero scale and propagate an unresolved strict comparison.
    /// The builder must still prove the other coordinate is constant and the
    /// complete directed image agrees with the edge. A planar rational Bézier
    /// can have nonlinear progress even when its image is a straight line.
    pub fn coordinate(
        axis: hypercurve::Axis2,
        scale: Real,
        offset: Real,
    ) -> Result<Self, BuildError> {
        Self::affine(scale.clone(), offset.clone())?;
        Ok(Self::Coordinate {
            axis,
            scale,
            offset,
        })
    }
    /// Construct `edge_parameter = scale * pcurve_parameter + offset`.
    /// Either sign is valid. A proved zero gives a degenerate correspondence
    /// error. An undecided strict sign preserves the predicate failure.
    /// This constructor has no trims to check for endpoint agreement.
    pub fn affine(scale: Real, offset: Real) -> Result<Self, BuildError> {
        crate::context::strict(|| {
            match compare_reals(&scale, &Real::zero(), crate::STRICT_PREDICATES) {
                PredicateOutcome::Decided {
                    value: std::cmp::Ordering::Equal,
                    ..
                } => Err(BuildError::DegenerateParameterCorrespondence),
                PredicateOutcome::Decided { .. } => Ok(Self::Affine { scale, offset }),
                PredicateOutcome::Unknown { needed, stage } => {
                    Err(BuildError::Geometry(GeometryError::PredicateUnresolved {
                        needed,
                        stage,
                    }))
                }
            }
        })
    }

    /// Returns the identity parameter correspondence.
    pub fn identity() -> Self {
        Self::Affine {
            scale: Real::one(),
            offset: Real::zero(),
        }
    }

    /// Relates a native circular pcurve's directed sweep to the edge domain.
    pub const fn angular_sweep() -> Self {
        Self::AngularSweep
    }

    /// Borrow the scale and offset stored by the affine variant. Coordinate
    /// relations store coefficients of a chart coordinate, which can itself
    /// have nonlinear dependence on the pcurve parameter.
    pub const fn affine_coefficients(&self) -> Option<(&Real, &Real)> {
        match self {
            Self::Affine { scale, offset, .. } => Some((scale, offset)),
            Self::AngularSweep | Self::Coordinate { .. } => None,
        }
    }

    /// Evaluate the relation on a pcurve parameter. Coordinate relations use
    /// the selected point's affine form. Affine relations act directly on the
    /// parameter. Angular sweeps preserve directed endpoints and require
    /// represented parameters and a decided sweep fraction in the interior.
    pub(in crate::topology) fn edge_parameter(
        &self,
        pcurve: &Pcurve,
        edge_domain: &ParameterRange,
        direction: Direction,
        pcurve_parameter: &Parameter,
    ) -> Result<Parameter, GeometryError> {
        if let Self::Coordinate {
            axis,
            scale,
            offset,
        } = self
        {
            let point = pcurve.point_at(pcurve_parameter)?;
            let (a, b) = match axis {
                hypercurve::Axis2::X => (scale.clone(), Real::zero()),
                hypercurve::Axis2::Y => (Real::zero(), scale.clone()),
            };
            return Ok(Parameter::from(
                point.affine_form(a, b, offset.clone()).parameter()?,
            ));
        }
        if let Self::Affine { scale, offset } = self {
            if let Some(value) = pcurve_parameter.try_real() {
                return Ok(Parameter::from(scale * value + offset));
            }
            return pcurve_parameter.affine_image(scale, offset);
        }
        let (directed_start, directed_end) = match direction {
            Direction::Forward => (edge_domain.start(), edge_domain.end()),
            Direction::Reversed => (edge_domain.end(), edge_domain.start()),
        };
        if pcurve_parameter.compare(&pcurve.start_parameter())? == std::cmp::Ordering::Equal {
            return Ok(directed_start.clone());
        }
        if pcurve_parameter.compare(&pcurve.end_parameter())? == std::cmp::Ordering::Equal {
            return Ok(directed_end.clone());
        }
        let arc = pcurve
            .circular_arc()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let value = pcurve_parameter
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let point = pcurve.evaluate_real(value)?;
        let point = CurvePoint2::new(point.x, point.y);
        let fraction = match crate::error::classified(arc.sweep_fraction(&point))? {
            Classification::Decided(fraction) => fraction,
            Classification::Uncertain(reason) => {
                return Err(GeometryError::PlanarClassificationUnresolved(reason));
            }
        };
        let start = directed_start
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let end = directed_end
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        Ok(Parameter::from(start + &((end - start) * fraction)))
    }

    /// Invert a validated relation at a parameter supplied on the edge trim.
    /// Affine inversion does no range check. Coordinate inversion needs a
    /// scalar for at least one chart coordinate to construct the point, then
    /// requires exactly one pcurve location. Angular sweeps map the directed
    /// endpoints directly and invert interior fractions on the native arc.
    /// Unsupported selected evaluation or undecided incidence can fail.
    pub(in crate::topology) fn pcurve_parameter(
        &self,
        pcurve: &Pcurve,
        edge_domain: &ParameterRange,
        direction: Direction,
        edge_parameter: &Parameter,
    ) -> Result<Parameter, GeometryError> {
        if let Self::Coordinate {
            axis,
            scale,
            offset,
        } = self
        {
            let inverse = (Real::one() / scale).map_err(GeometryError::Numeric)?;
            let value = edge_parameter.affine_image(&inverse, &(-offset * &inverse))?;
            let first = pcurve.curve().start();
            let last = pcurve.curve().end();
            let (a, b) = match axis {
                hypercurve::Axis2::X => (Real::zero(), Real::one()),
                hypercurve::Axis2::Y => (Real::one(), Real::zero()),
            };
            let constant = first
                .affine_form(a.clone(), b.clone(), Real::zero())
                .parameter()?;
            if constant.compare(&last.affine_form(a, b, Real::zero()).parameter()?)?
                != std::cmp::Ordering::Equal
            {
                return Err(GeometryError::UnsupportedPcurveContour);
            }
            let point = match (axis, value.try_real(), constant.scalar()) {
                (hypercurve::Axis2::X, _, Some(v)) => value.curve_parameter().affine_point(
                    Real::one(),
                    Real::zero(),
                    Real::zero(),
                    v.clone(),
                )?,
                (hypercurve::Axis2::Y, Some(v), _) => {
                    constant.affine_point(Real::one(), Real::zero(), Real::zero(), v.clone())?
                }
                (hypercurve::Axis2::Y, _, Some(u)) => value.curve_parameter().affine_point(
                    Real::zero(),
                    u.clone(),
                    Real::one(),
                    Real::zero(),
                )?,
                (hypercurve::Axis2::X, Some(u), _) => {
                    constant.affine_point(Real::zero(), u.clone(), Real::one(), Real::zero())?
                }
                _ => return Err(GeometryError::UnsupportedSelectedEvaluation),
            };
            return match pcurve.curve().point_locations(&point)? {
                hypercurve::CurvePointLocations2::Locations(locations) if locations.len() == 1 => {
                    Ok(Parameter::from(locations[0].parameter()?))
                }
                _ => Err(GeometryError::ParameterOutsideDomain),
            };
        }
        if let Self::Affine { scale, offset } = self {
            if let Some(value) = edge_parameter.try_real() {
                return ((value - offset) / scale)
                    .map(Parameter::from)
                    .map_err(GeometryError::Numeric);
            }
            let inverse = (Real::one() / scale).map_err(GeometryError::Numeric)?;
            return edge_parameter.affine_image(&inverse, &(-offset * &inverse));
        }
        let (directed_start, directed_end) = match direction {
            Direction::Forward => (edge_domain.start(), edge_domain.end()),
            Direction::Reversed => (edge_domain.end(), edge_domain.start()),
        };
        if edge_parameter.compare(directed_start)? == std::cmp::Ordering::Equal {
            return Ok(pcurve.start_parameter());
        }
        if edge_parameter.compare(directed_end)? == std::cmp::Ordering::Equal {
            return Ok(pcurve.end_parameter());
        }
        let arc = pcurve
            .circular_arc()
            .ok_or(GeometryError::UnsupportedPcurveContour)?;
        let value = edge_parameter
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let start = directed_start
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let end = directed_end
            .try_real()
            .ok_or(GeometryError::UnrepresentableParameter)?;
        let fraction = ((value - start) / (end - start)).map_err(GeometryError::Numeric)?;
        match crate::error::classified(arc.parameter_at_sweep_fraction(&fraction))? {
            Classification::Decided(parameter) => Ok(parameter.into()),
            Classification::Uncertain(reason) => {
                Err(GeometryError::PlanarClassificationUnresolved(reason))
            }
        }
    }

    /// Transport through chart reflection x′ = sum − x and traversal reversal.
    /// An x-coordinate relation absorbs the reflection in its scale and offset.
    pub(crate) fn reflected_and_reversed_pcurve(
        &self,
        pcurve: &Pcurve,
        sum: &Real,
    ) -> Result<Self, GeometryError> {
        if let Self::Coordinate {
            axis: hypercurve::Axis2::X,
            scale,
            offset,
        } = self
        {
            return Ok(Self::Coordinate {
                axis: hypercurve::Axis2::X,
                scale: -scale,
                offset: offset + scale * sum,
            });
        }
        self.reversed_pcurve(pcurve)
    }

    /// Compose an affine relation with the source chart's reversal map.
    /// Coordinate relations use the point image and angular sweeps use directed
    /// endpoints, so those two forms retain their stored coefficients or tag.
    pub(crate) fn reversed_pcurve(&self, pcurve: &Pcurve) -> Result<Self, GeometryError> {
        let (reversal_scale, reversal_offset) = pcurve.curve().reversal_parameter_affine_map()?;
        Ok(match self {
            Self::Affine { scale, offset } => Self::Affine {
                scale: scale * reversal_scale,
                offset: scale * reversal_offset + offset,
            },
            Self::AngularSweep => Self::AngularSweep,
            Self::Coordinate { .. } => self.clone(),
        })
    }

    /// Composes the proved affine transport from the source edge chart to
    /// the transferred canonical edge. Selected domain ends are not scalars.
    pub(crate) fn remapped_edge(
        &self,
        factor: &Real,
        translation: &Real,
    ) -> Result<Self, GeometryError> {
        Ok(match self {
            Self::Affine { scale, offset } => Self::Affine {
                scale: factor * scale,
                offset: factor * offset + translation,
            },
            Self::Coordinate {
                axis,
                scale,
                offset,
            } => Self::Coordinate {
                axis: *axis,
                scale: factor * scale,
                offset: factor * offset + translation,
            },
            Self::AngularSweep => Self::AngularSweep,
        })
    }
}

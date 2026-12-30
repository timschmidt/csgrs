//! Checked planar source definitions embedded in the selected-parameter DAG.

use super::parallel::RawParallelSource;
use super::selection::RawSelection;
use super::*;
use crate::reservation::{collect_geometry, push_geometry};
use hypercurve::{CurvePointDefinition2, Similarity2};

/// Bivariate quotient defining two output coordinates over one source point.
/// Coefficient rows index powers of x, and entries in each row index powers of y.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawRationalMap {
    /// Horizontal and vertical numerator coefficients in source coordinates.
    numerators: [Vec<Vec<Real>>; 2],
    /// Common denominator whose original nonzero condition must hold at the source.
    denominator: Vec<Vec<Real>>,
}

impl RawRationalMap {
    /// Copy a borrowed branch map, checking each grid and row before
    /// cloning its entries. Preserve padding and the original pole guard.
    pub(super) fn copy_map(map: &hypercurve::RationalMap2) -> crate::GeometryResult<Self> {
        use crate::geometry::copy_net;
        let [x, y] = map.numerators();
        Ok(Self {
            numerators: [copy_net(&x.coefficients)?, copy_net(&y.coefficients)?],
            denominator: copy_net(&map.denominator().coefficients)?,
        })
    }

    /// Transfer the coefficient buffers of an owned point definition.
    fn from_map(map: hypercurve::RationalMap2) -> Self {
        let (numerators, denominator) = map.into_parts();
        Self {
            numerators: numerators.map(|p| p.coefficients),
            denominator: denominator.coefficients,
        }
    }

    /// Rebuild the map for evaluation and pole checking on its decoded source.
    pub(super) fn into_map(self) -> hypercurve::RationalMap2 {
        hypercurve::RationalMap2::new(
            self.numerators.map(hypersolve::BivariatePolynomial::new),
            hypersolve::BivariatePolynomial::new(self.denominator),
        )
    }
}

/// A planar point recipe or an index into the shared selection graph.
/// Replay delegates incidence, pole and root-selection checks to Hypercurve.
#[derive(Clone, Debug, Deserialize, Serialize)]
pub(super) enum RawPlanarPoint {
    /// Index of a previously decoded planar-point node.
    Reference(
        /// Selection table slot with planar-point type.
        usize,
    ),
    /// Authored affine coordinates of a point.
    Coordinates(
        /// Exact x and y in model order.
        [Real; 2],
    ),
    /// Point (r, 0) for one real root of a polynomial with selected coefficients.
    SelectedPolynomialRoot {
        /// Parameter recipes for the coefficients in ascending power order.
        coefficients: Vec<RawParameter>,
        /// Lower and upper endpoints of the root selector.
        interval: [Real; 2],
        /// Optional singleton value to validate against the interval and equation.
        exact_root: Option<Real>,
    },
    /// Image of one retained planar point under a guarded rational map.
    RationalImage {
        /// Input point shared by both coordinate quotients.
        source: Box<RawPlanarPoint>,
        /// Coordinate polynomials and common denominator.
        map: RawRationalMap,
    },
    /// Point assembled from two independently sourced rational coordinates.
    RationalQueryPair {
        /// Source point for each coordinate, in x and y order.
        sources: Box<[RawPlanarPoint; 2]>,
        /// Numerator tables evaluated on the corresponding source.
        numerators: [Vec<Vec<Real>>; 2],
        /// Original denominator guards for the two source queries.
        denominators: [Vec<Vec<Real>>; 2],
    },
    /// Point (t, y) on one selected ordinate of the fiber equation.
    PolynomialFiber {
        /// Coefficient table for the equation in t and y.
        equation: Vec<Vec<Real>>,
        /// Selected abscissa specializing the fiber.
        parameter: RawParameter,
        /// Ordinate bounds identifying the intended root.
        interval: [Real; 2],
        /// Optional exact ordinate rechecked on the selected fiber.
        exact_root: Option<Real>,
    },
    /// Evaluation of a rational Bézier curve at a retained parameter.
    Rational {
        /// Weighted x, weighted y and weight of each control in traversal order.
        homogeneous_controls: Vec<[Real; 3]>,
        /// Source parameter at which to evaluate the homogeneous controls.
        parameter: RawParameter,
    },
    /// Two univariate rational functions evaluated at the same Bézier parameter.
    RationalExpression {
        /// Shared parameter in the Bézier source chart.
        parameter: RawParameter,
        /// Ascending coefficients of the horizontal numerator.
        x_numerator: Vec<Real>,
        /// Ascending coefficients of the vertical numerator.
        y_numerator: Vec<Real>,
        /// Shared polynomial whose value must be nonzero.
        denominator: Vec<Real>,
    },
    /// Point on a signed normal parallel of a retained Bézier source.
    Parallel {
        /// Bézier source supporting the parallel.
        source: RawParallelSource,
        /// Signed normal offset from that source.
        distance: Real,
        /// Parameter of the source at the evaluation point.
        parameter: RawParameter,
    },
    /// Affine similarity applied to a selected point.
    Similarity {
        /// Point before the transform.
        source: Box<RawPlanarPoint>,
        /// Linear matrix entries in row order followed by x and y translations.
        coefficients: [Real; 6],
    },
    /// Intersection of the two infinite lines through the given endpoint pairs.
    SupportingLineIntersection {
        /// Points defining the first supporting line.
        first: Box<[RawPlanarPoint; 2]>,
        /// Points defining the second supporting line.
        second: Box<[RawPlanarPoint; 2]>,
    },
    /// Point offset from a chord origin along its unit tangent or left normal.
    ChordDisplacement {
        /// Curve defining the straight displacement frame.
        source: Box<RawPcurve>,
        /// Explicit origin when the displacement starts away from the selected endpoint.
        origin: Option<Box<RawPlanarPoint>>,
        /// Select the final endpoint as the implicit origin.
        at_end: bool,
        /// Signed distance in the chosen unit direction.
        distance: Real,
        /// Final x and y translation after the displacement.
        translation: [Real; 2],
        /// Choose the left normal when true and the forward tangent otherwise.
        left_normal: bool,
    },
}

impl GraphEncoder {
    /// Encode a planar point as a shared selection reference on the archive traversal stack.
    pub(super) fn planar_point(
        &mut self,
        point: &hypercurve::CurvePoint2,
    ) -> Result<RawPlanarPoint, PersistenceError> {
        super::grow_stack(|| self.planar_point_unbounded(point))
    }

    /// Reuse a previously encoded point or emit its dependencies before its recipe.
    /// Move owned coefficient rows directly into the archive. Definition
    /// failures retain the planar operation and cause. The caller provides
    /// stack growth for recursive point traversal.
    fn planar_point_unbounded(
        &mut self,
        point: &hypercurve::CurvePoint2,
    ) -> Result<RawPlanarPoint, PersistenceError> {
        // This call-local encoder owns the immutable identities in its memo.
        // Identity only reuses an encoded definition; it proves no new equality.
        if let Some((_, index)) = self
            .planar_points
            .iter()
            .rev()
            .find(|(source, _)| source == point)
        {
            return Ok(RawPlanarPoint::Reference(*index));
        }
        // Each recursive definition is encoded in its own non-inlined frame:
        // unoptimized builds otherwise reserve every arm's temporaries in one
        // frame per dependency level, exhausting small stacks well inside the
        // archive's logical depth limit.
        let definition = point.definition().map_err(GeometryError::from)?;
        let index = match definition {
            CurvePointDefinition2::RationalImage { ref source, map } => {
                self.encode_rational_image(source, map)?
            }
            CurvePointDefinition2::RationalQueryPair {
                ref sources,
                numerators,
                denominators,
            } => self.encode_rational_query_pair(sources, numerators, denominators)?,
            CurvePointDefinition2::SelectedPolynomialRoot {
                ref coefficients,
                ref root,
            } => self.encode_selected_polynomial_root(coefficients, root)?,
            CurvePointDefinition2::PolynomialFiber {
                equation,
                ref parameter,
                ref root,
            } => self.encode_polynomial_fiber(equation, parameter, root)?,
            CurvePointDefinition2::Coordinates(ref point) => {
                self.planar_selection(RawPlanarPoint::Coordinates(curve_point_array(point)))?
            }
            CurvePointDefinition2::Rational {
                ref source,
                ref parameter,
            } => self.encode_rational(source, parameter)?,
            CurvePointDefinition2::RationalExpression {
                ref parameter,
                x_numerator,
                y_numerator,
                denominator,
            } => {
                self.encode_rational_expression(parameter, x_numerator, y_numerator, denominator)?
            }
            CurvePointDefinition2::Parallel {
                ref source,
                ref parameter,
            } => self.encode_parallel(source, parameter)?,
            CurvePointDefinition2::Similarity {
                ref source,
                ref transform,
            } => self.encode_similarity(source, transform)?,
            CurvePointDefinition2::SupportingLineIntersection {
                ref first,
                ref second,
            } => self.encode_supporting_line_intersection(first, second)?,
            CurvePointDefinition2::ChordDisplacement {
                ref source,
                origin,
                at_end,
                ref distance,
                ref translation,
                left_normal,
            } => self.encode_chord_displacement(
                source,
                origin.as_ref(),
                at_end,
                distance,
                translation,
                left_normal,
            )?,
        };
        push_geometry(&mut self.planar_points, (point.clone(), index))?;
        Ok(RawPlanarPoint::Reference(index))
    }

    /// Registers one encoded planar definition in the shared selection graph.
    fn planar_selection(&mut self, raw: RawPlanarPoint) -> Result<usize, PersistenceError> {
        self.selection(RawSelection::PlanarPoint(Box::new(raw)))
    }

    /// Register the source point before storing its map with the original denominator.
    #[inline(never)]
    fn encode_rational_image(
        &mut self,
        source: &hypercurve::CurvePoint2,
        map: hypercurve::RationalMap2,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::RationalImage {
            source: Box::new(self.planar_point(source)?),
            map: RawRationalMap::from_map(map),
        };
        self.planar_selection(raw)
    }

    /// Register both source points and store their coordinate-specific pole guards.
    #[inline(never)]
    fn encode_rational_query_pair(
        &mut self,
        sources: &[hypercurve::CurvePoint2; 2],
        numerators: [hypersolve::BivariatePolynomial; 2],
        denominators: [hypersolve::BivariatePolynomial; 2],
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::RationalQueryPair {
            sources: Box::new([
                self.planar_point(&sources[0])?,
                self.planar_point(&sources[1])?,
            ]),
            numerators: numerators.map(|p| p.coefficients),
            denominators: denominators.map(|p| p.coefficients),
        };
        self.planar_selection(raw)
    }

    /// Encode ascending coefficients as shared parameter recipes and retain the root selector.
    #[inline(never)]
    fn encode_selected_polynomial_root(
        &mut self,
        coefficients: &[hypercurve::CurvePointRationalForm2],
        root: &hypersolve::IsolatedRootInterval,
    ) -> Result<usize, PersistenceError> {
        let coefficients = collect_geometry(coefficients.iter().map(|coefficient| {
            // Reuse the selected-parameter graph instead of expanding
            // repeated coefficient dependencies into an archive tree.
            self.curve_parameter(&coefficient.parameter().map_err(GeometryError::from)?)
        }))?;
        let raw = RawPlanarPoint::SelectedPolynomialRoot {
            coefficients,
            interval: [root.lower.clone(), root.upper.clone()],
            exact_root: root.exact_root.clone(),
        };
        self.planar_selection(raw)
    }

    /// Store the equation with its selected abscissa and ordinate isolator.
    #[inline(never)]
    fn encode_polynomial_fiber(
        &mut self,
        equation: hypersolve::BivariatePolynomial,
        parameter: &hypercurve::CurveParameter2,
        root: &hypersolve::IsolatedRootInterval,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::PolynomialFiber {
            equation: equation.coefficients,
            parameter: self.curve_parameter(parameter)?,
            interval: [root.lower.clone(), root.upper.clone()],
            exact_root: root.exact_root.clone(),
        };
        self.planar_selection(raw)
    }

    /// Reserve the homogeneous Bézier row before encoding its selected parameter.
    /// A refused row leaves the parameter graph untouched.
    #[inline(never)]
    fn encode_rational(
        &mut self,
        source: &hypercurve::RationalBezier2,
        parameter: &hypercurve::CurveParameter2,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::Rational {
            homogeneous_controls: raw_planar_controls(source.homogeneous_controls())?,
            parameter: self.curve_parameter(parameter)?,
        };
        self.planar_selection(raw)
    }

    /// Register the common parameter before moving both power-basis numerators
    /// and the unmodified denominator into the graph.
    #[inline(never)]
    fn encode_rational_expression(
        &mut self,
        parameter: &hypercurve::BezierParameter2,
        x_numerator: Vec<Real>,
        y_numerator: Vec<Real>,
        denominator: Vec<Real>,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::RationalExpression {
            parameter: self.curve_parameter(&parameter.clone().into())?,
            x_numerator,
            y_numerator,
            denominator,
        };
        self.planar_selection(raw)
    }

    /// Record the source, signed normal distance and evaluation parameter.
    /// Propagate rational control exhaustion before registering the parameter.
    #[inline(never)]
    fn encode_parallel(
        &mut self,
        source: &hypercurve::BezierParallel2,
        parameter: &hypercurve::CurveParameter2,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::Parallel {
            source: raw_parallel_source(source.source())?,
            distance: source.distance().clone(),
            parameter: self.curve_parameter(parameter)?,
        };
        self.planar_selection(raw)
    }

    /// Register the source point and store the exact affine coefficients for replay validation.
    #[inline(never)]
    fn encode_similarity(
        &mut self,
        source: &hypercurve::CurvePoint2,
        transform: &Similarity2,
    ) -> Result<usize, PersistenceError> {
        let (a, b, c, d, x, y) = transform.affine_components();
        let raw = RawPlanarPoint::Similarity {
            source: Box::new(self.planar_point(source)?),
            coefficients: [
                a.clone(),
                b.clone(),
                c.clone(),
                d.clone(),
                x.clone(),
                y.clone(),
            ],
        };
        self.planar_selection(raw)
    }

    /// Register both pairs of defining points before serializing their intersection.
    #[inline(never)]
    fn encode_supporting_line_intersection(
        &mut self,
        first: &[hypercurve::CurvePoint2; 2],
        second: &[hypercurve::CurvePoint2; 2],
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::SupportingLineIntersection {
            first: Box::new([self.planar_point(&first[0])?, self.planar_point(&first[1])?]),
            second: Box::new([
                self.planar_point(&second[0])?,
                self.planar_point(&second[1])?,
            ]),
        };
        self.planar_selection(raw)
    }

    /// Encode the chord, optional origin, directed step and translation as one point recipe.
    #[inline(never)]
    fn encode_chord_displacement(
        &mut self,
        source: &Curve2,
        origin: Option<&hypercurve::CurvePoint2>,
        at_end: bool,
        distance: &Real,
        translation: &[Real; 2],
        left_normal: bool,
    ) -> Result<usize, PersistenceError> {
        let raw = RawPlanarPoint::ChordDisplacement {
            source: Box::new(self.pcurve(source)?),
            origin: origin
                .map(|point| self.planar_point(point).map(Box::new))
                .transpose()?,
            at_end,
            distance: distance.clone(),
            translation: translation.clone(),
            left_normal,
        };
        self.planar_selection(raw)
    }
}

impl SelectionGraph {
    /// Reconstruct a planar point in the validated selection table, allowing stack growth.
    pub(super) fn planar_point(
        &self,
        raw: RawPlanarPoint,
    ) -> Result<hypercurve::CurvePoint2, PersistenceError> {
        super::grow_stack(|| self.planar_point_unbounded(raw))
    }

    /// Resolve typed references and rebuild the original Hypercurve point definition.
    /// Selectors, map denominators and geometric preconditions are checked on reconstruction.
    fn planar_point_unbounded(
        &self,
        raw: RawPlanarPoint,
    ) -> Result<hypercurve::CurvePoint2, PersistenceError> {
        let definition = match raw {
            RawPlanarPoint::Reference(index) => return self.point_reference(index),
            RawPlanarPoint::RationalImage { source, map } => CurvePointDefinition2::RationalImage {
                source: self.planar_point(*source)?,
                map: map.into_map(),
            },
            RawPlanarPoint::RationalQueryPair {
                sources,
                numerators,
                denominators,
            } => {
                let [first, second] = *sources;
                CurvePointDefinition2::RationalQueryPair {
                    sources: [self.planar_point(first)?, self.planar_point(second)?],
                    numerators: numerators.map(hypersolve::BivariatePolynomial::new),
                    denominators: denominators.map(hypersolve::BivariatePolynomial::new),
                }
            }
            RawPlanarPoint::SelectedPolynomialRoot {
                coefficients,
                interval: [lower, upper],
                exact_root,
            } => {
                let coefficients = collect_geometry(coefficients.into_iter().map(|coefficient| {
                    let RawParameter::Selected(index) = coefficient else {
                        return Err(GeometryError::UnrepresentableParameter.into());
                    };
                    self.curve_parameter(RawParameter::Selected(index))?
                        .retained_rational_form()
                        .map_err(GeometryError::from)?
                        .ok_or(PersistenceError::InvalidReference {
                            kind: "selected polynomial coefficient",
                            index,
                        })
                }))?;
                CurvePointDefinition2::SelectedPolynomialRoot {
                    coefficients,
                    root: hypersolve::IsolatedRootInterval {
                        lower,
                        upper,
                        exact_root,
                        distinct_root_count: 1,
                    },
                }
            }
            RawPlanarPoint::PolynomialFiber {
                equation,
                parameter,
                interval: [lower, upper],
                exact_root,
            } => CurvePointDefinition2::PolynomialFiber {
                equation: hypersolve::BivariatePolynomial::new(equation),
                parameter: self.curve_parameter(parameter)?,
                root: hypersolve::IsolatedRootInterval {
                    lower,
                    upper,
                    exact_root,
                    distinct_root_count: 1,
                },
            },
            RawPlanarPoint::Coordinates(point) => {
                CurvePointDefinition2::Coordinates(curve_point2(point))
            }
            RawPlanarPoint::Rational {
                homogeneous_controls,
                parameter,
            } => CurvePointDefinition2::Rational {
                source: decode_rational_source(homogeneous_controls)?,
                parameter: self.curve_parameter(parameter)?,
            },
            RawPlanarPoint::RationalExpression {
                parameter,
                x_numerator,
                y_numerator,
                denominator,
            } => CurvePointDefinition2::RationalExpression {
                parameter: self.bezier_parameter(parameter)?,
                x_numerator,
                y_numerator,
                denominator,
            },
            RawPlanarPoint::Parallel {
                source,
                distance,
                parameter,
            } => CurvePointDefinition2::Parallel {
                source: hypercurve::BezierParallel2::from_source(source.into_source()?, distance)
                    .map_err(GeometryError::from)?,
                parameter: self.curve_parameter(parameter)?,
            },
            RawPlanarPoint::Similarity {
                source,
                coefficients: [a, b, c, d, x, y],
            } => CurvePointDefinition2::Similarity {
                source: self.planar_point(*source)?,
                transform: Similarity2::try_from_real_affine(a, b, c, d, x, y)
                    .map_err(GeometryError::from)?,
            },
            RawPlanarPoint::SupportingLineIntersection { first, second } => {
                let [a, b] = *first;
                let [c, d] = *second;
                CurvePointDefinition2::SupportingLineIntersection {
                    first: [self.planar_point(a)?, self.planar_point(b)?],
                    second: [self.planar_point(c)?, self.planar_point(d)?],
                }
            }
            RawPlanarPoint::ChordDisplacement {
                source,
                origin,
                at_end,
                distance,
                translation,
                left_normal,
            } => CurvePointDefinition2::ChordDisplacement {
                source: pcurve(*source, self)?,
                origin: origin.map(|point| self.planar_point(*point)).transpose()?,
                at_end,
                distance,
                translation,
                left_normal,
            },
        };
        Ok(definition.into_point().map_err(GeometryError::from)?)
    }
}

#[cfg(test)]
/// Local admission witnesses for selected polynomial fibers.
mod tests {
    use super::*;

    #[test]
    /// Round-trip the positive cube root over √2 and reject an invalid exact ordinate or disjoint selector.
    fn polynomial_fiber_archive_replays_and_rejects_forged_witnesses() {
        let base = hypercurve::BezierParameter2::Algebraic(
            hypercurve::BezierAlgebraicParameter2::try_isolate(
                hypercurve::BezierParameterPolynomial::try_new_power_basis(vec![
                    (-2).into(),
                    0.into(),
                    1.into(),
                ])
                .unwrap(),
                hypercurve::BezierParameterInterval::try_new(1.into(), 2.into()).unwrap(),
            )
            .unwrap(),
        );
        let point = CurvePointDefinition2::PolynomialFiber {
            equation: hypersolve::BivariatePolynomial::new(vec![
                vec![0.into(), 0.into(), 0.into(), 1.into()],
                vec![(-1).into()],
            ]),
            parameter: base.into(),
            root: hypersolve::IsolatedRootInterval {
                lower: 1.into(),
                upper: (Real::from(3) / Real::from(2)).unwrap(),
                exact_root: None,
                distinct_root_count: 1,
            },
        }
        .into_point()
        .unwrap();
        let mut encoder = GraphEncoder::default();
        let raw = encoder.planar_point(&point).unwrap();
        let bytes = serde_json::to_string(&raw).unwrap();
        let graph_bytes = serde_json::to_string(&encoder.finish()).unwrap();
        let graph = SelectionGraph::validate(serde_json::from_str(&graph_bytes).unwrap()).unwrap();
        let replay = graph
            .planar_point(serde_json::from_str(&bytes).unwrap())
            .unwrap();
        assert!(point.coincides_with(&replay).unwrap());
        let mut encoder = GraphEncoder::default();
        assert_eq!(
            bytes,
            serde_json::to_string(&encoder.planar_point(&replay).unwrap()).unwrap()
        );
        assert_eq!(
            graph_bytes,
            serde_json::to_string(&encoder.finish()).unwrap()
        );
        let RawPlanarPoint::Reference(index) = raw else {
            panic!("shared planar point reference")
        };
        let graph_raw: serde_json::Value = serde_json::from_str(&graph_bytes).unwrap();
        let raw =
            serde_json::from_value(graph_raw["parameters"][index]["PlanarPoint"].clone()).unwrap();
        let RawPlanarPoint::PolynomialFiber {
            equation,
            parameter,
            interval,
            ..
        } = raw
        else {
            panic!("native polynomial point evidence was discarded")
        };
        assert!(
            graph
                .planar_point(RawPlanarPoint::PolynomialFiber {
                    equation: equation.clone(),
                    parameter: parameter.clone(),
                    interval,
                    exact_root: Some(Real::one()),
                })
                .is_err()
        );
        assert!(
            graph
                .planar_point(RawPlanarPoint::PolynomialFiber {
                    equation,
                    parameter,
                    interval: [3.into(), 4.into()],
                    exact_root: None,
                })
                .is_err()
        );
    }
}

//! Whole polynomial branch definitions; connectivity is always reconstructed.

use super::planar_points::RawRationalMap;
use super::*;
use hypercurve::{PolynomialCurveBranch2, PolynomialCurveSet2, Similarity2};
use hypersolve::AlgebraicFiberRootIsolationConfig;
use hypersolve::bivariate_topology::{
    BivariateCurveDomain, BivariateTopologyConfig, decompose_bivariate_curve,
};

/// Recorded limits for isolating ordinates over a selected abscissa.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawFiberConfig {
    /// Maximum dyadic subdivision depth for separating roots in one fiber.
    max_subdivision_depth: usize,
    /// Additional dyadic refinements requested after a root has been isolated.
    refinement_steps: usize,
}

impl From<AlgebraicFiberRootIsolationConfig> for RawFiberConfig {
    /// Copy isolation settings from the exact fiber solver.
    fn from(value: AlgebraicFiberRootIsolationConfig) -> Self {
        Self {
            max_subdivision_depth: value.max_subdivision_depth,
            refinement_steps: value.refinement_steps,
        }
    }
}

impl From<RawFiberConfig> for AlgebraicFiberRootIsolationConfig {
    /// Restore both dyadic isolation limits for replay.
    fn from(value: RawFiberConfig) -> Self {
        Self {
            max_subdivision_depth: value.max_subdivision_depth,
            refinement_steps: value.refinement_steps,
        }
    }
}

/// Construction limits used to recompute slabs, event fibers and incidence.
#[derive(Clone, Copy, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawTopologyConfig {
    /// Largest allowed stored power on either input axis.
    max_axis_degree: usize,
    /// Bound on the projection resultant and combined event-polynomial degree.
    max_projection_degree: usize,
    /// Maximum refinements per separation or strip search.
    max_refinement_rounds: usize,
    /// Root isolation controls used during topology construction.
    fiber: RawFiberConfig,
}

impl From<BivariateTopologyConfig> for RawTopologyConfig {
    /// Record the degree, search and fiber controls of the decomposition.
    fn from(value: BivariateTopologyConfig) -> Self {
        Self {
            max_axis_degree: value.max_axis_degree,
            max_projection_degree: value.max_projection_degree,
            max_refinement_rounds: value.max_refinement_rounds,
            fiber: value.fiber.into(),
        }
    }
}

impl From<RawTopologyConfig> for BivariateTopologyConfig {
    /// Restore the original limits when rebuilding topology.
    fn from(value: RawTopologyConfig) -> Self {
        Self {
            max_axis_degree: value.max_axis_degree,
            max_projection_degree: value.max_projection_degree,
            max_refinement_rounds: value.max_refinement_rounds,
            fiber: value.fiber.into(),
        }
    }
}

/// Shared definition of a zero set on a closed parameter rectangle, with its solver controls.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawPolynomialSource {
    /// Power coefficients indexed first by the first parameter, then by the second.
    equation: Vec<Vec<Real>>,
    /// Lower and upper bounds on the first and second parameters, respectively.
    domain: [[Real; 2]; 2],
    /// Limits that governed the original decomposition.
    construction: RawTopologyConfig,
    /// Fiber controls for subsequent evaluation of individual branches.
    evaluation: RawFiberConfig,
}

impl RawPolynomialSource {
    /// Extract the defining polynomial, rectangle and both control sets from a retained branch.
    fn from_branch(branch: &PolynomialCurveBranch2) -> Self {
        let topology = branch.topology();
        Self {
            equation: topology.equation().coefficients.clone(),
            domain: [
                topology.domain().first.clone(),
                topology.domain().second.clone(),
            ],
            construction: topology.config().into(),
            evaluation: branch.evaluation_config().into(),
        }
    }

    /// Recompute complete topology and construct its curve set, propagating topology and branch errors.
    pub(super) fn into_curves(self) -> Result<PolynomialCurveSet2, PersistenceError> {
        let [first, second] = self.domain;
        let topology = decompose_bivariate_curve(
            &hypersolve::BivariatePolynomial::new(self.equation),
            &BivariateCurveDomain { first, second },
            self.construction.into(),
        )
        .map_err(GeometryError::PolynomialTopology)?;
        Ok(
            PolynomialCurveSet2::from_topology(topology, self.evaluation.into())
                .map_err(GeometryError::from)?,
        )
    }
}

/// Selection of one graph arc from a reconstructed source with its trim and image maps.
#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub(super) struct RawPolynomialBranch {
    /// Index in the selection graph’s polynomial source table.
    source: usize,
    /// Index of the open slab in the source’s projection chart.
    slab: usize,
    /// Ordinal of the graph arc in that slab.
    root: usize,
    /// Increasing parameter limits on the graph before traversal reversal.
    range: [RawParameter; 2],
    /// Whether traversal runs from the upper parameter to the lower.
    reversed: bool,
    /// Optional final similarity as two matrix rows (a,b), (c,d) and a translation (x,y).
    transform: Option<[Real; 6]>,
    /// Rational images applied in order before the final similarity.
    maps: Vec<RawRationalMap>,
}

impl GraphEncoder {
    /// Intern the serialized source definition and store the branch selector, parameter range and image chain.
    pub(super) fn polynomial_branch(
        &mut self,
        curve: &Curve2,
        branch: &PolynomialCurveBranch2,
    ) -> Result<RawPcurve, PersistenceError> {
        let raw = RawPolynomialSource::from_branch(branch);
        let key = serde_json::to_string(&raw)
            .map_err(|error| PersistenceError::Json(error.to_string()))?;
        let source = *self.polynomial_sources.entry(key).or_insert_with(|| {
            let index = self.raw.polynomial_sources.len();
            self.raw.polynomial_sources.push(raw);
            index
        });
        let range = curve.parameter_domain();
        Ok(RawPcurve::PolynomialBranch(Box::new(RawPolynomialBranch {
            source,
            slab: branch.slab_index(),
            root: branch.root_index(),
            range: [
                self.curve_parameter(range.start())?,
                self.curve_parameter(range.end())?,
            ],
            reversed: branch.is_reversed(),
            maps: branch
                .rational_maps()
                .iter()
                .map(RawRationalMap::from_map)
                .collect(),
            transform: branch.image_transform().map(|map| {
                let (a, b, c, d, x, y) = map.affine_components();
                [
                    a.clone(),
                    b.clone(),
                    c.clone(),
                    d.clone(),
                    x.clone(),
                    y.clone(),
                ]
            }),
        })))
    }
}

impl RawPolynomialBranch {
    /// Look up the source, slab and root, restrict the rebuilt arc, then replay images and traversal in order.
    pub(super) fn into_curve(self, graph: &SelectionGraph) -> Result<Curve2, PersistenceError> {
        let source = graph.polynomial_sources.get(self.source).ok_or(
            PersistenceError::InvalidReference {
                kind: "polynomial source",
                index: self.source,
            },
        )?;
        let slab =
            source
                .topology()
                .slabs()
                .get(self.slab)
                .ok_or(PersistenceError::InvalidReference {
                    kind: "polynomial slab",
                    index: self.slab,
                })?;
        if self.root >= slab.arcs().len() {
            return Err(PersistenceError::InvalidReference {
                kind: "polynomial branch",
                index: self.root,
            });
        }
        let curve = source.graph_branch(self.slab, self.root).ok_or(
            PersistenceError::InvalidReference {
                kind: "polynomial branch",
                index: self.root,
            },
        )?;
        let [start, end] = self.range;
        let mut curve = curve
            .subcurve(graph.curve_parameter(start)?, graph.curve_parameter(end)?)
            .map_err(GeometryError::from)?;
        for map in self.maps {
            curve = curve
                .rational_image(&map.into_map())
                .map_err(GeometryError::from)?;
        }
        if let Some([a, b, c, d, x, y]) = self.transform {
            let transform =
                Similarity2::try_from_real_affine(a, b, c, d, x, y).map_err(GeometryError::from)?;
            curve = curve
                .transform_similarity(&transform)
                .map_err(GeometryError::from)?;
        }
        if self.reversed {
            curve = curve.reversed().map_err(GeometryError::from)?;
        }
        Ok(curve)
    }
}

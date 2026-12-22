//! Measure the longest construction path in a serialized selected-definition graph.
//!
//! Admission visits definitions in archive order and retains one depth per entry.
//! Reading a reference reuses the earlier depth. Reading parallel-fidelity geometry
//! uses its own reported dependency depth. A failed inspection has no depth
//! and stops this traversal before an enclosing quota can mask the cause.
//! Exact scalar decoding follows metadata admission. Typed references are
//! checked during validation.
use super::*;

/// Metadata view of a field expected to contain a definition index. Admission
/// can continue counting other records when the full decoder must diagnose this field.
#[derive(Deserialize)]
#[serde(untagged)]
pub(in crate::persistence::admission) enum Index {
    /// A nonnegative integer representable on this target.
    Valid(
        /// Position in the selected-definition array.
        usize,
    ),
    /// A value of another shape, consumed by the metadata pass.
    Invalid(
        /// Its contents have no dependency index to look up.
        IgnoredAny,
    ),
}

/// Only an explicit selected reference contributes a prior definition’s depth.
#[derive(Default)]
pub(in crate::persistence::admission) struct Parameter(
    /// Index carried by the parameter’s `Selected` field, if present.
    Option<usize>,
);
impl<'de> Deserialize<'de> for Parameter {
    /// Consume the parameter payload and retain its selected index, if any.
    fn deserialize<D: Deserializer<'de>>(decoder: D) -> Result<Self, D::Error> {
        /// Serde visitor for the dependency-bearing portion of a parameter.
        struct Reference;
        impl<'de> Visitor<'de> for Reference {
            /// Metadata passed to the longest-path calculation.
            type Value = Parameter;
            /// Describe the metadata payload in a deserializer error.
            fn expecting(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str("a parameter record, admitted without scalar decoding")
            }
            /// Inspect the Selected field and consume unrelated values without constructing scalars.
            fn visit_map<A: MapAccess<'de>>(self, mut map: A) -> Result<Parameter, A::Error> {
                let mut selected = None;
                while let Some(key) = map.next_key::<String>()? {
                    if key == "Selected" {
                        if let Index::Valid(index) = map.next_value()? {
                            selected = Some(index);
                        }
                    } else {
                        map.next_value::<IgnoredAny>()?;
                    }
                }
                Ok(Parameter(selected))
            }
            /// Drain the sequence and return an inline parameter with no reference.
            fn visit_seq<A: SeqAccess<'de>>(self, mut seq: A) -> Result<Parameter, A::Error> {
                while seq.next_element::<IgnoredAny>()?.is_some() {}
                Ok(Parameter::default())
            }
            /// A boolean supplies no selected reference.
            fn visit_bool<E: Error>(self, _: bool) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
            /// An untagged signed number supplies no selected reference.
            fn visit_i64<E: Error>(self, _: i64) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
            /// An untagged unsigned number supplies no selected reference.
            fn visit_u64<E: Error>(self, _: u64) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
            /// An untagged floating-point number supplies no selected reference.
            fn visit_f64<E: Error>(self, _: f64) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
            /// Inline scalar text contributes no selected reference.
            fn visit_str<E: Error>(self, _: &str) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
            /// An empty payload contributes no selected reference.
            fn visit_unit<E: Error>(self) -> Result<Parameter, E> {
                Ok(Parameter::default())
            }
        }
        decoder.deserialize_any(Reference)
    }
}
/// Look up an earlier definition. An unavailable index contributes zero here
/// and remains subject to full reference validation before admission as geometry.
fn referenced(index: usize, depths: &[usize]) -> usize {
    // Forward/missing/wrongly typed references are rejected during replay.
    // They cannot hide an accepted dependency from this backwards DAG pass.
    depths.get(index).copied().unwrap_or(0)
}
impl Parameter {
    /// Return the prior depth verbatim, or zero for an inline parameter.
    fn depth(&self, depths: &[usize]) -> usize {
        self.0.map_or(0, |index| referenced(index, depths))
    }
}
/// Use the deepest parameter dependency, with zero for an empty collection.
fn parameters(parameters: &[Parameter], depths: &[usize]) -> usize {
    parameters
        .iter()
        .map(|p| p.depth(depths))
        .max()
        .unwrap_or(0)
}
/// Measure both trim parameters of an optional range.
fn range(range: &Option<[Parameter; 2]>, depths: &[usize]) -> usize {
    range.as_ref().map_or(0, |range| parameters(range, depths))
}

/// Longest path or the failure of a native graph needed to measure it.
type Depth<'a> = Result<usize, &'a hypercurve::SvgError>;

/// Measure a group of point inputs, stopping at the first unreadable graph.
fn deepest<'a>(points: impl IntoIterator<Item = &'a PlanarPoint>, depths: &[usize]) -> Depth<'a> {
    let mut depth = 0;
    for point in points {
        depth = depth.max(point.depth(depths)?);
    }
    Ok(depth)
}

impl Selection {
    /// Compute this graph entry’s depth from already visited definitions. A base
    /// root contributes zero, a planar point uses its construction depth, and a
    /// chord, parameter image or point query adds one level to its deepest input.
    pub(super) fn dependency_depth(&self, depths: &[usize]) -> Depth<'_> {
        Ok(match self {
            Self::PlanarPoint(point) => point.depth(depths)?,
            Self::Chord(points) => 1 + deepest(points.iter(), depths)?,
            Self::PointOnChord { chord, point } => {
                let source = match chord {
                    Index::Valid(index) => referenced(*index, depths),
                    _ => 0,
                };
                1 + source.max(point.depth(depths)?)
            }
            Self::RationalForm { point, .. } | Self::AffineForm { point } => {
                1 + point.depth(depths)?
            }
            Self::Root { .. } => 0,
            Self::Image { root } => {
                1 + match root {
                    Some(Index::Valid(index)) => referenced(*index, depths),
                    _ => 0,
                }
            }
        })
    }
}
impl PlanarPoint {
    /// Reuse direct reference depth, count coordinates as leaves and add one
    /// level for a constructed point above its deepest curve, point or parameter.
    fn depth(&self, depths: &[usize]) -> Depth<'_> {
        let child = match self {
            Self::Reference(index) => return Ok(referenced(*index, depths)),
            Self::Coordinates(_) => return Ok(0),
            Self::RationalImage { source, .. } | Self::Similarity { source } => {
                source.depth(depths)?
            }
            Self::RationalQueryPair { sources, .. } => deepest(sources.iter(), depths)?,
            Self::SelectedPolynomialRoot { coefficients } => parameters(coefficients, depths),
            Self::PolynomialFiber { parameter, .. }
            | Self::Rational { parameter, .. }
            | Self::RationalExpression { parameter, .. }
            | Self::Parallel { parameter, .. } => parameter.as_ref().map_or(0, |p| p.depth(depths)),
            Self::SupportingLineIntersection { first, second } => {
                deepest(first.iter().chain(second.iter()), depths)?
            }
            Self::ChordDisplacement { source, origin } => source
                .depth(depths)?
                .max(origin.as_ref().map_or(Ok(0), |p| p.depth(depths))?),
        };
        Ok(1 + child)
    }
}
impl Pcurve {
    /// Measure a curve used as a point dependency. A chord reference reuses its
    /// selected definition. An inline chord or ranged source adds a level, and
    /// parallel-fidelity data carries its nested definition’s measured depth.
    fn depth(&self, depths: &[usize]) -> Depth<'_> {
        Ok(match self {
            Self::ParallelFidelity { definition, .. } => definition.0.as_ref()?.dependency_depth,
            Self::ChordReference(index) => referenced(*index, depths),
            Self::Chord { start, end } => 1 + start.depth(depths)?.max(end.depth(depths)?),
            Self::PolynomialBranch { range: r, .. }
            | Self::AnalyticParallel { range: r, .. }
            | Self::SourceRange { range: r } => 1 + range(r, depths),
            _ => 0,
        })
    }
}

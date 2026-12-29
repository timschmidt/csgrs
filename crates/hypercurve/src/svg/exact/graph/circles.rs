//! Source-preserving selected-circle supports, contacts and finite ranges.

use super::*;
use crate::bezier_offset::{
    BezierAlgebraicCuspSemicircle2, BezierAlgebraicCuspSemicircleContactLocation2,
    BezierAlgebraicCuspSemicircleFragment2, BezierAlgebraicCuspSemicircleParameter2,
    CircleChordNormalDefinition2, CircleParallelNormalDefinition2, CircleParameterDefinition2,
};

/// Wire tag for a center and directed chord defining a signed semicircle frame.
pub(super) const CHORD_NORMAL_CIRCLE: u8 = 20;
/// Wire tag for a unit-interval chart coordinate on an earlier circle.
pub(super) const SCALAR_CIRCLE_PARAMETER: u8 = 21;
/// Wire tag for a cut defined by a point and a signed chord-normal displacement.
pub(super) const CHORD_NORMAL_CONTACT: u8 = 22;
/// Wire tag for ascending cuts on one support and an independent traversal bit.
pub(super) const CIRCLE_RANGE: u8 = 23;
/// Wire tag for chart inversion of a separately defined point on the selected half.
pub(super) const INCIDENT_CIRCLE_POINT: u8 = 24;
/// Wire tag for a frame centered at a selected parameter of a parallel.
pub(super) const PARALLEL_NORMAL_CIRCLE: u8 = 41;
/// Wire tag for a second parallel whose source normal reaches the same center.
pub(super) const PARALLEL_NORMAL_CONTACT: u8 = 42;

impl GraphWriter {
    /// Write a strict-compatible chord or parallel frame one level above
    /// its deepest input. A refused support slot blocks construction
    /// before any range can reference this frame.
    pub(super) fn circle(&mut self, circle: &BezierAlgebraicCuspSemicircle2) -> SvgResult<u32> {
        let key = circle.replay_storage_key();
        if let Some((_, index)) = self.circles.get(&key) {
            return Ok(*index);
        }
        let Some(definition) = circle.native_chord_normal_definition() else {
            let definition = circle.native_parallel_normal_definition().ok_or_else(|| {
                SvgError::Unsupported("exact circle replay requires a retained normal frame".into())
            })?;
            let support = self.parallel(&definition.center_support)?;
            let parameter = self.scalar_parameter(&definition.center_parameter)?;
            let depth = points::next_depth(
                self.point_depths[support as usize].max(self.point_depths[parameter as usize]),
                self.max_point_depth,
            )?;
            let index = self.begin(PARALLEL_NORMAL_CIRCLE)?;
            self.writer.write_u32(support)?;
            self.writer.write_u32(parameter)?;
            self.writer.write_real(&definition.radial_distance)?;
            self.writer.write_bool(definition.clockwise)?;
            self.point_depths[index as usize] = depth;
            remember(&mut self.circles, key, (circle.clone(), index))?;
            return Ok(index);
        };
        let center = self.point(&definition.center)?;
        let anchor = self.curve(&retained_curve(definition.anchor)?)?;
        let depth = points::next_depth(
            self.point_depths[center as usize].max(self.point_depths[anchor as usize]),
            self.max_point_depth,
        )?;
        let index = self.begin(CHORD_NORMAL_CIRCLE)?;
        self.writer.write_u32(center)?;
        self.writer.write_u32(anchor)?;
        self.writer.write_real(&definition.radial_distance)?;
        self.writer.write_bool(definition.clockwise)?;
        self.point_depths[index as usize] = depth;
        remember(&mut self.circles, key, (circle.clone(), index))?;
        Ok(index)
    }

    /// Emits the cut under its owning support and inherits the deepest referenced record.
    /// Only mapped cuts on the same support share a record. Scalar cuts
    /// need no table slot. A missing definition is unsupported, while
    /// refusal of a mapped cut's slot blocks construction.
    fn circle_parameter(
        &mut self,
        circle: &BezierAlgebraicCuspSemicircle2,
        parameter: &BezierAlgebraicCuspSemicircleParameter2,
    ) -> SvgResult<u32> {
        let support = self.circle(circle)?;
        let key = parameter.replay_storage_key().map(|key| (support, key));
        if let Some((_, index)) = key.and_then(|key| self.circle_parameters.get(&key)) {
            return Ok(*index);
        }
        let definition =
            certified(circle.native_parameter_definition(parameter))?.ok_or_else(|| {
                SvgError::Unsupported(
                    "exact circle replay requires a retained angular contact definition".into(),
                )
            })?;
        let mut depth = self.point_depths[support as usize];
        let index = match definition {
            CircleParameterDefinition2::IncidentPoint(point) => {
                let point = self.point(&point)?;
                depth = depth.max(self.point_depths[point as usize]);
                points::check_depth(depth, self.max_point_depth)?;
                let index = self.begin(INCIDENT_CIRCLE_POINT)?;
                self.writer.write_u32(support)?;
                self.writer.write_u32(point)?;
                index
            }
            CircleParameterDefinition2::Exact(value) => {
                let index = self.begin(SCALAR_CIRCLE_PARAMETER)?;
                self.writer.write_u32(support)?;
                self.writer.write_real(&value)?;
                index
            }
            CircleParameterDefinition2::ChordNormal {
                chord,
                point,
                radial_distance,
            } => {
                let chord = self.curve(&retained_curve(chord)?)?;
                let point = self.point(&point)?;
                depth = depth
                    .max(self.point_depths[chord as usize])
                    .max(self.point_depths[point as usize]);
                points::check_depth(depth, self.max_point_depth)?;
                let index = self.begin(CHORD_NORMAL_CONTACT)?;
                for reference in [support, chord, point] {
                    self.writer.write_u32(reference)?;
                }
                self.writer.write_real(&radial_distance)?;
                index
            }
            CircleParameterDefinition2::ParallelNormal {
                parallel,
                parameter,
                radial_distance,
                location,
            } => {
                let parallel = self.parallel(&parallel)?;
                let parameter = self.scalar_parameter(&parameter)?;
                depth = depth
                    .max(self.point_depths[parallel as usize])
                    .max(self.point_depths[parameter as usize]);
                points::check_depth(depth, self.max_point_depth)?;
                let index = self.begin(PARALLEL_NORMAL_CONTACT)?;
                for reference in [support, parallel, parameter] {
                    self.writer.write_u32(reference)?;
                }
                self.writer.write_real(&radial_distance)?;
                self.writer.write_u8(match location {
                    BezierAlgebraicCuspSemicircleContactLocation2::Start => 0,
                    BezierAlgebraicCuspSemicircleContactLocation2::Interior => 1,
                    BezierAlgebraicCuspSemicircleContactLocation2::End => 2,
                })?;
                index
            }
        };
        self.point_depths[index as usize] = depth;
        if let Some(key) = key {
            remember(&mut self.circle_parameters, key, (parameter.clone(), index))?;
        }
        Ok(index)
    }

    /// Writes the two cuts and traversal of a strict-compatible fragment, retaining the
    /// maximum dependency depth of the three referenced records.
    pub(super) fn circle_fragment(
        &mut self,
        fragment: &BezierAlgebraicCuspSemicircleFragment2,
    ) -> SvgResult<u32> {
        certified(
            fragment
                .validate_policy(&CurveContext::STRICT)
                .map(Classification::Decided),
        )?;
        let circle = self.circle(fragment.semicircle())?;
        let start = self.circle_parameter(fragment.semicircle(), fragment.start_parameter())?;
        let end = self.circle_parameter(fragment.semicircle(), fragment.end_parameter())?;
        let index = self.begin(CIRCLE_RANGE)?;
        for reference in [circle, start, end] {
            self.writer.write_u32(reference)?;
        }
        self.writer.write_bool(fragment.is_reversed())?;
        self.point_depths[index as usize] = [circle, start, end]
            .into_iter()
            .map(|index| self.point_depths[index as usize])
            .max()
            .unwrap_or(0);
        Ok(index)
    }
}

/// Resolves an earlier circle support or reports a malformed reference.
fn circle_reference(
    definitions: &[Definition],
    index: usize,
) -> SvgResult<&BezierAlgebraicCuspSemicircle2> {
    match definitions.get(index) {
        Some(Definition::Circle(circle)) => Ok(circle),
        _ => Err(malformed("exact circle has an invalid support reference")),
    }
}

/// Requires an earlier parallel record for a center frame or normal contact.
fn parallel_reference(definitions: &[Definition], index: usize) -> SvgResult<&BezierParallel2> {
    match definitions.get(index) {
        Some(Definition::Parallel(parallel)) => Ok(parallel),
        _ => Err(malformed("exact circle has an invalid parallel reference")),
    }
}

/// Requires a retained algebraic chord among previously decoded curves.
fn chord_reference(
    definitions: &[Definition],
    index: usize,
) -> SvgResult<&crate::BezierAlgebraicChord2> {
    match curve_reference(definitions, index)?.retained_fragment() {
        Some(crate::BezierSplitFragment2::AlgebraicChord(chord)) => Ok(chord),
        _ => Err(malformed("exact circle must reference a retained chord")),
    }
}

/// Resolves an angular cut only if its recorded support index matches the requested circle.
fn parameter_reference(
    definitions: &[Definition],
    index: usize,
    support: usize,
) -> SvgResult<&BezierAlgebraicCuspSemicircleParameter2> {
    match definitions.get(index) {
        Some(Definition::CircleParameter { circle, parameter }) if *circle as usize == support => {
            Ok(parameter)
        }
        _ => Err(malformed(
            "exact circle has an invalid angular parameter reference",
        )),
    }
}

/// Decodes a dispatched circle record against previously validated definitions.
/// Checks reference types, ownership and depth, then re-establishes the geometry
/// under strict policy before returning the definition and its dependency depth.
pub(super) fn read_definition(
    tag: u8,
    reader: &mut ExactReader<'_>,
    definitions: &[Definition],
    point_depths: &[usize],
    max_point_depth: usize,
) -> SvgResult<(Definition, usize)> {
    match tag {
        PARALLEL_NORMAL_CIRCLE => {
            let support_index = reader.read_len()?;
            let support = parallel_reference(definitions, support_index)?.clone();
            let parameter_index = reader.read_len()?;
            let parameter = scalar_parameter_reference(definitions, parameter_index)?;
            let depth = points::next_depth(
                point_depths[support_index].max(point_depths[parameter_index]),
                max_point_depth,
            )?;
            certified(
                BezierAlgebraicCuspSemicircle2::replay_parallel_normal_definition(
                    CircleParallelNormalDefinition2 {
                        center_support: support,
                        center_parameter: parameter,
                        radial_distance: reader.read_real()?,
                        clockwise: reader.read_bool()?,
                    },
                    &CurveContext::STRICT,
                ),
            )
            .map(|circle| (Definition::Circle(circle), depth))
        }
        CHORD_NORMAL_CIRCLE => {
            let center_index = reader.read_len()?;
            let center = points::point_reference(definitions, center_index)?.clone();
            let anchor_index = reader.read_len()?;
            let anchor = chord_reference(definitions, anchor_index)?.clone();
            let depth = points::next_depth(
                point_depths[center_index].max(point_depths[anchor_index]),
                max_point_depth,
            )?;
            let definition = CircleChordNormalDefinition2 {
                center,
                anchor,
                radial_distance: reader.read_real()?,
                clockwise: reader.read_bool()?,
            };
            certified(
                BezierAlgebraicCuspSemicircle2::replay_chord_normal_definition(
                    definition,
                    &CurveContext::STRICT,
                ),
            )
            .map(|circle| (Definition::Circle(circle), depth))
        }
        SCALAR_CIRCLE_PARAMETER
        | CHORD_NORMAL_CONTACT
        | INCIDENT_CIRCLE_POINT
        | PARALLEL_NORMAL_CONTACT => {
            let support = reader.read_len()?;
            let circle = circle_reference(definitions, support)?;
            let mut depth = point_depths[support];
            let definition = if tag == PARALLEL_NORMAL_CONTACT {
                let parallel_index = reader.read_len()?;
                let parallel = parallel_reference(definitions, parallel_index)?.clone();
                let parameter_index = reader.read_len()?;
                let parameter = scalar_parameter_reference(definitions, parameter_index)?;
                depth = depth
                    .max(point_depths[parallel_index])
                    .max(point_depths[parameter_index]);
                let radial_distance = reader.read_real()?;
                let location = match reader.read_u8()? {
                    0 => BezierAlgebraicCuspSemicircleContactLocation2::Start,
                    1 => BezierAlgebraicCuspSemicircleContactLocation2::Interior,
                    2 => BezierAlgebraicCuspSemicircleContactLocation2::End,
                    _ => return Err(malformed("exact circle has an invalid contact location")),
                };
                CircleParameterDefinition2::ParallelNormal {
                    parallel,
                    parameter,
                    radial_distance,
                    location,
                }
            } else if tag == INCIDENT_CIRCLE_POINT {
                let point_index = reader.read_len()?;
                let point = points::point_reference(definitions, point_index)?.clone();
                depth = depth.max(point_depths[point_index]);
                CircleParameterDefinition2::IncidentPoint(point)
            } else if tag == SCALAR_CIRCLE_PARAMETER {
                CircleParameterDefinition2::Exact(reader.read_real()?)
            } else {
                let chord_index = reader.read_len()?;
                let chord = chord_reference(definitions, chord_index)?.clone();
                let point_index = reader.read_len()?;
                let point = points::point_reference(definitions, point_index)?.clone();
                depth = depth
                    .max(point_depths[chord_index])
                    .max(point_depths[point_index]);
                CircleParameterDefinition2::ChordNormal {
                    chord,
                    point,
                    radial_distance: reader.read_real()?,
                }
            };
            points::check_depth(depth, max_point_depth)?;
            certified(circle.replay_parameter_definition(definition, &CurveContext::STRICT)).map(
                |parameter| {
                    (
                        Definition::CircleParameter {
                            circle: support as u32,
                            parameter,
                        },
                        depth,
                    )
                },
            )
        }
        CIRCLE_RANGE => {
            let support = reader.read_len()?;
            let circle = circle_reference(definitions, support)?.clone();
            let start_index = reader.read_len()?;
            let start = parameter_reference(definitions, start_index, support)?.clone();
            let end_index = reader.read_len()?;
            let end = parameter_reference(definitions, end_index, support)?.clone();
            let reversed = reader.read_bool()?;
            let depth = points::check_depth(
                point_depths[support]
                    .max(point_depths[start_index])
                    .max(point_depths[end_index]),
                max_point_depth,
            )?;
            // Range and contact authority is reconstructed. Construction-time
            // adjacency flags are not serialized as trusted proof.
            certified(BezierAlgebraicCuspSemicircleFragment2::try_new(
                circle,
                start,
                end,
                reversed,
                &CurveContext::STRICT,
            ))
            .and_then(|fragment| Ok((Definition::Curve(retained_curve(fragment)?), depth)))
        }
        _ => unreachable!("caller selected a circle definition tag"),
    }
}

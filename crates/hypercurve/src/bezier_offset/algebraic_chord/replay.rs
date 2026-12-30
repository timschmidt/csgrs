//! Strict reconstruction of a selected chord's support and parameter chart.

use super::*;

impl BezierAlgebraicChord2 {
    /// Return the stored unit-vector definition when replay needs its exact scalar
    /// expressions. For coordinate endpoints the ordinary constructor can omit
    /// this record if it reconstructs both components byte for byte. A cardinal
    /// direction inferred solely from axis alignment needs no stored vector.
    /// An interrupted reconstruction stops encoding before the record is omitted.
    pub(crate) fn native_replay_unit_tangent(&self) -> CurveResult<Option<[Real; 2]>> {
        let Some((tx, ty)) = self
            .data
            .certified_tangent
            .as_deref()
            .and_then(ChordTangent2::unit)
        else {
            return Ok(None);
        };
        if self.start().coordinates().is_some()
            && self.end().coordinates().is_some()
            && let Some((x, y)) = strict_common_retained_line_tangent(
                self.start(),
                self.end(),
                self.data.parameter_axis,
                &CurveContext::STRICT,
            )?
            .and_then(|direction| direction.unit())
            && x.to_bytes() == tx.to_bytes()
            && y.to_bytes() == ty.to_bytes()
        {
            // Definition equality is an encoding optimization only. Equal
            // values can use different exact expressions and project through
            // different finite enclosures, so value equality cannot omit the
            // transported definition needed for deterministic replay.
            return Ok(None);
        }
        Ok(Some([tx, ty]))
    }

    /// Prove unit length, then reuse a matching direction or check that the
    /// endpoints have equal normal projections and increasing tangent projections.
    /// An inconsistent vector is invalid. An undecided comparison propagates
    /// its uncertainty. Retain the supplied expressions after successful validation.
    pub(crate) fn replay_unit_tangent(
        &self,
        tangent: [Real; 2],
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        let [x, y] = &tangent;
        match real_sign(&(x * x + y * y - Real::one()), policy) {
            Some(RealSign::Zero) => {}
            Some(_) => return Err(CurveError::InvalidCurveParameter),
            None => return Ok(Classification::Uncertain(UncertaintyReason::RealSign)),
        }
        let already_proved = self
            .certified_unit_tangent()
            .is_some_and(|(known_x, known_y)| {
                compare_reals(x, &known_x, policy) == Some(std::cmp::Ordering::Equal)
                    && compare_reals(y, &known_y, policy) == Some(std::cmp::Ordering::Equal)
            });
        if !already_proved {
            for (a, b, expected) in [
                (-y.clone(), x.clone(), std::cmp::Ordering::Equal),
                (x.clone(), y.clone(), std::cmp::Ordering::Less),
            ] {
                match algebraic_chord_points_linear_order(self.start(), self.end(), &a, &b, policy)?
                {
                    Classification::Decided(order) if order == expected => {}
                    Classification::Decided(_) => return Err(CurveError::InvalidCurveParameter),
                    Classification::Uncertain(reason) => {
                        return Ok(Classification::Uncertain(reason));
                    }
                }
            }
        }
        let mut chord = self.clone();
        chord.exclusive_data()?.certified_tangent =
            Some(storage::share(ChordTangent2::Unit(tangent))?);
        Ok(Classification::Decided(chord))
    }

    /// Auxiliary contact definitions need their own replay records. A chart
    /// and two points cannot replace those relations merely by fitting a line.
    pub(crate) fn native_replay_chart(&self) -> Option<(Axis2, bool)> {
        (self.data.certified_circle_transverse_endpoints == 0
            && self.parallel_tangent_contacts().is_empty())
        .then_some((
            self.data.parameter_axis.axis,
            self.data.parameter_axis.coordinate_increases,
        ))
    }

    /// Re-establishes the serialized monotone coordinate before retaining it.
    /// The ordinary constructor owns all other endpoint and direction proofs.
    pub(crate) fn try_from_replay_definition(
        start: CurvePoint2,
        end: CurvePoint2,
        axis: Axis2,
        coordinate_increases: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        let expected = if coordinate_increases {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        };
        match algebraic_chord_point_coordinate_order(&start, &end, axis, policy)? {
            Classification::Decided(order) if order == expected => {}
            Classification::Decided(_) => return Err(CurveError::InvalidCurveParameter),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        let mut chord = decided!(Self::try_new(start, end, policy)?, Ok);
        chord.exclusive_data()?.parameter_axis = BezierAlgebraicChordParameterAxis2 {
            axis,
            coordinate_increases,
        };
        Ok(Classification::Decided(chord))
    }

    /// The support witness supplies an infinite line chart. Endpoint points
    /// may extend beyond that witness, but must prove support incidence and
    /// strict order in its original chart before forming the retained chord.
    pub(crate) fn replay_selected_range(
        &self,
        start: CurvePoint2,
        end: CurvePoint2,
        axis: Axis2,
        coordinate_increases: bool,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Self>> {
        self.validate_policy(policy)?;
        for point in [&start, &end] {
            match self.oriented_side_by_refinement(point, policy)? {
                Classification::Decided(crate::classify::LineSide::On) => {}
                Classification::Decided(_) => return Err(CurveError::InvalidCurveParameter),
                Classification::Uncertain(reason) => {
                    return Ok(Classification::Uncertain(reason));
                }
            }
        }
        let start = self.parameter_at_certified_support_point(start, policy)?;
        let end = self.parameter_at_certified_support_point(end, policy)?;
        let reversed = match start.cmp_by_refinement(&end, policy)? {
            Classification::Decided(std::cmp::Ordering::Less) => false,
            Classification::Decided(std::cmp::Ordering::Equal) => {
                return Err(CurveError::ZeroLengthLine);
            }
            Classification::Decided(std::cmp::Ordering::Greater) => true,
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        };
        let (start, end) = if reversed { (end, start) } else { (start, end) };
        let chord = Self::from_certified_ordered_parameter_range(self, &start, &end, policy)?;
        let mut chord = if reversed { chord.reversed()? } else { chord };
        let expected = if coordinate_increases {
            std::cmp::Ordering::Less
        } else {
            std::cmp::Ordering::Greater
        };
        match algebraic_chord_point_coordinate_order(chord.start(), chord.end(), axis, policy)? {
            Classification::Decided(order) if order == expected => {}
            Classification::Decided(_) => return Err(CurveError::InvalidCurveParameter),
            Classification::Uncertain(reason) => return Ok(Classification::Uncertain(reason)),
        }
        chord.exclusive_data()?.parameter_axis = BezierAlgebraicChordParameterAxis2 {
            axis,
            coordinate_increases,
        };
        Ok(Classification::Decided(chord))
    }
}

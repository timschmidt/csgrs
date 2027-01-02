//! Contact points selected by a circle and a chord, and affine images of
//! selected contacts. Keep the branch and chart shared with the mapped
//! parameter. A cut proved interior on one finite chord can be exterior
//! on another piece of the same supporting line.

use super::*;
use crate::policy::{
    classify_result_with_work, classify_with_work, decided_after_work, optional_predicate,
};
use std::cmp::Ordering;

impl BezierAlgebraicCuspChordPoint2 {
    /// Admit both construction policies carried by the map before relying
    /// on a contact, even through shared storage or a constant projection.
    pub(crate) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        decided!(decided_after_work(()));
        policy.consume_retained_policy(self.map_contact().0.data.policy)
    }

    /// Borrow the support pair and selected branch from the shared parameter
    /// record. Only the chord variant can construct this point.
    pub(in crate::bezier_offset) fn map_contact(
        &self,
    ) -> (
        &BezierAlgebraicCuspSemicircleChordParameterMap2,
        &BezierAlgebraicCuspSemicircleChordContact2,
    ) {
        let BezierAlgebraicCuspSemicircleMappedParameterData2::Chord { map, contact } =
            self.data.as_ref()
        else {
            unreachable!("cusp/chord point must retain a cusp/chord parameter map")
        };
        (map, contact)
    }

    /// Proves another point distinct from this circle/chord contact whenever
    /// it lies strictly off the retained contact support. The contact itself
    /// is on that support by construction, so no point equality or coordinate
    /// compositum is required.
    pub(in crate::bezier_offset) fn contact_support_separates_point(
        &self,
        point: &CurvePoint2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<bool>> {
        classify_result_with_work(|| {
            let (map, _) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            let support = decided!(
                BezierAlgebraicChordSupportPredicate2::try_new(&map.data.chord, policy)?,
                Ok
            );
            Ok(support
                .oriented_side(point, policy)?
                .map(|side| side != crate::classify::LineSide::On))
        })
    }

    /// Reuse the projective point of the selected contact frame. A decided
    /// `None` leaves this map without a recursive embedding. A refused
    /// selection, invalid branch or failed predicate remains explicit.
    pub(in crate::bezier_offset) fn recursive_projective_point(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Option<BezierRecursiveQuadraticProjectivePoint2>>> {
        classify_result_with_work(|| {
            let (map, contact) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            Ok(map
                .recursive_contact_frame(contact, policy)?
                .map(|frame| frame.map(|frame| frame.point)))
        })
    }

    /// Check whether both points borrow one contact allocation. Independent
    /// solves can name the same point without sharing that allocation.
    pub(crate) fn shares_storage(&self, other: &Self) -> bool {
        Arc::ptr_eq(&self.data, &other.data)
    }

    /// Returns the affine-line parameter retained by the authoritative
    /// recursive quadratic contact map. A native line promoted to a chord
    /// cell can reuse this same scalar on its source support, so final region
    /// trimming neither reconstructs the contact nor projects a global norm.
    pub(crate) fn recursive_quadratic_line_parameter(
        &self,
    ) -> Option<BezierRecursiveProjectiveParameter2> {
        let (map, contact) = self.map_contact();
        map.recursive_quadratic_line_system()
            .and_then(|system| system.contact(contact.branch).ok())
            .map(|contact| contact.parameter.clone())
    }

    /// Retain the original point and an additive vector. Translation changes
    /// neither the source branch nor the two coefficients of its radial basis.
    /// Refused storage or interrupted work prevents publication.
    pub(in crate::bezier_offset) fn translated(
        &self,
        translation_x: &Real,
        translation_y: &Real,
    ) -> CurveResult<BezierAlgebraicCuspChordDerivedPoint2> {
        BezierAlgebraicCuspChordDerivedPoint2::try_new(BezierAlgebraicCuspChordDerivedPointData2 {
            source: BezierAlgebraicCuspDerivedPointSource2::Chord(self.clone()),
            radial_scale: Real::one(),
            perpendicular_scale: Real::zero(),
            translation_x: translation_x.clone(),
            translation_y: translation_y.clone(),
        })
    }

    /// Store `C + k(P-C)` for the original contact `P` and center `C`. Zero
    /// selects the center and a negative scale reverses the radius.
    /// Refused storage or interrupted work prevents publication.
    pub(in crate::bezier_offset) fn radial_scaled(
        &self,
        radial_scale: Real,
    ) -> CurveResult<BezierAlgebraicCuspChordDerivedPoint2> {
        BezierAlgebraicCuspChordDerivedPoint2::try_new(BezierAlgebraicCuspChordDerivedPointData2 {
            source: BezierAlgebraicCuspDerivedPointSource2::Chord(self.clone()),
            radial_scale,
            perpendicular_scale: Real::zero(),
            translation_x: Real::zero(),
            translation_y: Real::zero(),
        })
    }

    /// Enclose the selected branch at the requested refinement depth. Policy
    /// incompatibility or work refusal blocks even a cached enclosure.
    pub(crate) fn conservative_bounds_refined(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
    ) -> Classification<Aabb2> {
        let (map, contact) = self.map_contact();
        decided!(self.consume_policy(policy));
        crate::policy::classification_after_work(
            map.contact_bounds_refined(contact, refinement_steps),
        )
    }

    /// Request two independent scalar witnesses only where the contact map
    /// supports them. Reuse represented oblique or recursive point data and
    /// otherwise use the owning axis, oblique or projective map. A retained
    /// offset or selected radial map can decline this representation.
    /// A refused polynomial copy withholds both coordinates.
    pub(in crate::bezier_offset) fn represented_coordinates(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<Classification<[AlgebraicRootRepresentation; 2]>> {
        classify_result_with_work(|| {
            let (map, contact) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            if map.represented_oblique_system().is_some() {
                let [x, y] = &map.represented_oblique_contact(contact)?.point;
                Ok(Classification::Decided([
                    decided!(
                        coefficient_storage(hypersolve::copy_represented_root(x)),
                        Ok
                    ),
                    decided!(
                        coefficient_storage(hypersolve::copy_represented_root(y)),
                        Ok
                    ),
                ]))
            } else if map.oblique_system().is_some() {
                map.oblique_represented_contact_coordinates(contact)
            } else if map.axis_system().is_some() {
                map.axis_represented_coordinates(contact)
            } else if let Some(system) = map.recursive_quadratic_line_system() {
                // The recursive line map already owns the authoritative selected
                // contact point. Publish its two standalone coordinates only for
                // this cold consumer instead of rebuilding an obsolete dense
                // circle/chord system.
                system
                    .contact(contact.branch)?
                    .point
                    .represented_coordinates(policy)
            } else if map.chord_normal_projective_system().is_some() {
                map.chord_normal_dense_represented_coordinates(contact)
            } else {
                #[cfg(feature = "dispatch-trace")]
                hyperreal::dispatch_trace::record(
                    "hypercurve",
                    "represented-cusp-chord-blocker",
                    match &map.data.system {
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::Axis(_) => "axis",
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::Oblique(_) => "oblique",
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::RepresentedOblique(_) => {
                            "represented-oblique"
                        }
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::RetainedOffset(_) => {
                            "retained-offset"
                        }
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::RecursiveQuadraticLine(
                            _,
                        ) => "recursive-quadratic-line",
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::SelectedRadial(_) => {
                            "selected-radial"
                        }
                        BezierAlgebraicCuspSemicircleChordParameterMapSystem2::ChordNormalProjective(
                            _,
                        ) => "chord-normal-projective",
                    },
                );
                Ok(Classification::Uncertain(UncertaintyReason::Unsupported))
            }
        })
    }

    /// Compare one coordinate with `value` by selecting its unit covector
    /// in the contact map, keeping the correlated coordinates together.
    pub(in crate::bezier_offset) fn axis_coordinate_order_to_real(
        &self,
        axis: Axis2,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        let (x_factor, y_factor) = match axis {
            Axis2::X => (Real::one(), Real::zero()),
            Axis2::Y => (Real::zero(), Real::one()),
        };
        self.linear_order_to_real(&x_factor, &y_factor, value, policy)
    }

    /// Order `x_factor * P.x + y_factor * P.y` against `value`. The map
    /// checks the selected branch and supplies the sign or its blocker.
    pub(in crate::bezier_offset) fn linear_order_to_real(
        &self,
        x_factor: &Real,
        y_factor: &Real,
        value: &Real,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        classify_result_with_work(|| {
            let (map, contact) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            let zero = Real::zero();
            map.affine_order(
                contact,
                [x_factor, y_factor],
                [&zero, &zero],
                &(-value),
                policy,
            )
        })
    }

    /// Use admitted structural identity, then collinear branch order, then
    /// separating enclosures. A tie after valid 512-step bounds requires an
    /// observed provisional decision. Strict replay can remain undecided.
    pub(in crate::bezier_offset) fn same_point(
        &self,
        other: &Self,
        policy: &CurveContext,
    ) -> Classification<bool> {
        classify_with_work(|| {
            decided!(self.consume_policy(policy));
            decided!(other.consume_policy(policy));
            if self == other {
                return Classification::Decided(true);
            }
            let (map, _) = self.map_contact();
            if let Some(order) = decided!(optional_coordinate_proof(
                self.collinear_semicircle_contact_order(
                    other,
                    map.data.chord.data.parameter_axis,
                    policy,
                )
            )) {
                return Classification::Decided(order == Ordering::Equal);
            }
            let mut terminal_refined = false;
            for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
                let first = decided!(optional_predicate(
                    self.conservative_bounds_refined(refinement_steps, policy)
                ));
                let second = decided!(optional_predicate(
                    other.conservative_bounds_refined(refinement_steps, policy)
                ));
                let (Some(first), Some(second)) = (first, second) else {
                    continue;
                };
                terminal_refined |= refinement_steps == 512;
                if decided!(optional_predicate(
                    first.overlaps_with_policy(&second, policy)
                )) == Some(false)
                {
                    return Classification::Decided(false);
                }
            }
            decided!(decided_after_work(()));
            if terminal_refined && policy.permits_approximate_512() {
                policy.observe_approximate_512();
                Classification::Decided(true)
            } else {
                Classification::Uncertain(UncertaintyReason::Predicate)
            }
        })
    }

    /// Order branches on one circle and collinear supporting lines in the
    /// requested traversal. Represented and projective parameters require a
    /// shared chart. A different chart can decline to interval separation.
    fn collinear_semicircle_contact_order(
        &self,
        other: &Self,
        target_axis: BezierAlgebraicChordParameterAxis2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        let (a, first) = self.map_contact();
        let (b, second) = other.map_contact();
        let axis_a = a.data.chord.data.parameter_axis;
        let axis_b = b.data.chord.data.parameter_axis;
        if a.data.semicircle != b.data.semicircle
            || axis_a.axis != target_axis.axis
            || axis_b.axis != target_axis.axis
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        if !a.data.chord.shares_retained_support(&b.data.chord)
            && !decided!(
                a.data.chord.support_collinearity(&b.data.chord, policy)?,
                Ok
            )
        {
            return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
        }
        let orient_order = |order: Ordering| {
            if axis_a.coordinate_increases == target_axis.coordinate_increases {
                order
            } else {
                order.reverse()
            }
        };
        if a.represented_oblique_system().is_some() || b.represented_oblique_system().is_some() {
            if !triomphe::Arc::ptr_eq(&a.data, &b.data) {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            let left = &a.represented_oblique_contact(first)?.chord_parameter;
            let right = &b.represented_oblique_contact(second)?.chord_parameter;
            let difference = decided!(
                represented_affine_coordinate(
                    &[(left, &Real::one()), (right, &Real::from(-1_i8))],
                    &Real::zero(),
                ),
                Ok
            );
            return Ok(represented_policy_sign(&difference, policy)
                .map(crate::classify::sign_order)
                .map(orient_order));
        }
        if a.has_chord_normal_projective_system() || b.has_chord_normal_projective_system() {
            if !triomphe::Arc::ptr_eq(&a.data, &b.data) {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            }
            return Ok(a
                .chord_normal_projective_parameter(first)?
                .cmp_by_refinement_with_policy(
                    b.chord_normal_projective_parameter(second)?,
                    policy,
                )?
                .map(orient_order));
        }
        let orient = |axis: BezierAlgebraicChordParameterAxis2, branch: i8| {
            if axis.coordinate_increases == target_axis.coordinate_increases {
                branch
            } else {
                -branch
            }
        };
        Ok(Classification::Decided(
            orient(axis_a, first.branch).cmp(&orient(axis_b, second.branch)),
        ))
    }

    /// Compare the selected component by strict separation of refined boxes.
    /// Shared evidence proves equality immediately. Otherwise a tie requires
    /// both final enclosures and permission to consume a 512-bit terminal.
    pub(in crate::bezier_offset) fn cmp_on_axis_by_refinement(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Classification<Ordering> {
        classify_with_work(|| {
            decided!(self.consume_policy(policy));
            decided!(other.consume_policy(policy));
            if self == other {
                return Classification::Decided(Ordering::Equal);
            }
            let mut terminal_refined = false;
            for refinement_steps in [0, 2, 4, 8, 16, 32, 64, 128, 256, 512] {
                let first = decided!(optional_predicate(
                    self.conservative_bounds_refined(refinement_steps, policy)
                ));
                let second = decided!(optional_predicate(
                    other.conservative_bounds_refined(refinement_steps, policy)
                ));
                let (Some(first), Some(second)) = (first, second) else {
                    continue;
                };
                terminal_refined |= refinement_steps == 512;
                let (first_min, first_max, second_min, second_max) = match axis {
                    Axis2::X => (
                        first.min().x(),
                        first.max().x(),
                        second.min().x(),
                        second.max().x(),
                    ),
                    Axis2::Y => (
                        first.min().y(),
                        first.max().y(),
                        second.min().y(),
                        second.max().y(),
                    ),
                };
                if compare_reals(first_max, second_min, &CurveContext::STRICT)
                    == Some(Ordering::Less)
                {
                    return Classification::Decided(Ordering::Less);
                }
                if compare_reals(second_max, first_min, &CurveContext::STRICT)
                    == Some(Ordering::Less)
                {
                    return Classification::Decided(Ordering::Greater);
                }
            }
            decided!(decided_after_work(()));
            if terminal_refined && policy.permits_approximate_512() {
                policy.observe_approximate_512();
                Classification::Decided(Ordering::Equal)
            } else {
                Classification::Uncertain(UncertaintyReason::Predicate)
            }
        })
    }

    /// Compare with another point carrier. Prefer retained evidence, then
    /// contact-specific comparisons. For an axis contact, check the fixed
    /// coordinate as well as branch position before accepting an exact hit.
    pub(crate) fn same_point_evidence(
        &self,
        other: &CurvePoint2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        classify_with_work(|| {
            decided!(self.consume_policy(policy));
            if let Some(point) = self.data.retained_point_evidence() {
                return point.same_point(other, policy);
            }
            match other {
                CurvePoint2(CurvePointData2::AlgebraicCuspChord(other)) => {
                    self.same_point(other, policy)
                }
                CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(other)) => {
                    other.same_point_evidence(&CurvePoint2::from(self.clone()), policy)
                }
                CurvePoint2(CurvePointData2::Exact(point)) => {
                    let (map, contact) = self.map_contact();
                    if let Some(direction) = map.axis_direction() {
                        let exact = CurvePoint2::from(point.clone());
                        if let Some(contact_delta) = decided!(optional_coordinate_proof(
                            map.data.semicircle.axis_chord_contact_minus_point_sign(
                                &exact,
                                direction,
                                contact.branch,
                                policy,
                            )
                        )) {
                            if contact_delta != RealSign::Zero {
                                return Classification::Decided(false);
                            }
                            let constant_axis = match direction.axis() {
                                Axis2::X => Axis2::Y,
                                Axis2::Y => Axis2::X,
                            };
                            if let Some(support_order) = decided!(optional_coordinate_proof(
                                self.axis_coordinate_order_to_real(
                                    constant_axis,
                                    match constant_axis {
                                        Axis2::X => point.x(),
                                        Axis2::Y => point.y(),
                                    },
                                    policy,
                                )
                            )) {
                                return Classification::Decided(support_order == Ordering::Equal);
                            }
                        }
                    }
                    exact_point_matches_axes(point, |axis, value| {
                        self.axis_coordinate_order_to_real(axis, value, policy)
                    })
                }
                CurvePoint2(CurvePointData2::Algebraic(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordPair(_))
                | CurvePoint2(CurvePointData2::AlgebraicChordParallel(_))
                | CurvePoint2(CurvePointData2::AnalyticParallel(_))
                | CurvePoint2(
                    CurvePointData2::Similarity(_)
                    | CurvePointData2::Endpoint(_)
                    | CurvePointData2::Polynomial(_)
                    | CurvePointData2::RationalImage(_),
                ) => retained_point_evidence_equality_by_refinement(
                    &CurvePoint2::from(self.clone()),
                    other,
                    policy,
                ),
            }
        })
    }

    /// Compare in the requested chord traversal. Only a matching finite
    /// chart can reuse endpoint placement. A descendant or reversal uses
    /// branch, translation or coordinate evidence. Unrelated supports are
    /// a topology error when no common chart can be established.
    pub(in crate::bezier_offset) fn cmp_on_chord_to_parameter(
        &self,
        chord: &BezierAlgebraicChord2,
        other: &BezierAlgebraicChordParameter2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<Ordering>> {
        classify_result_with_work(|| {
            let (map, contact) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            let shared_domain = map.data.chord.shares_retained_support(chord)
                && map.data.chord.shares_retained_support(other.chord());
            if shared_domain {
                // A support may have been trimmed or extended. Only the original
                // finite chart owns this location, including endpoint equality.
                if map.data.finite_chord_domain
                    && triomphe::Arc::ptr_eq(&map.data.chord.data, &chord.data)
                    && let Some(at_end) = other.endpoint_of(chord)
                {
                    use BezierAlgebraicCuspSemicircleContactLocation2::{End, Start};
                    return Ok(Classification::Decided(
                        match (contact.chord_location, at_end) {
                            (Start, false) | (End, true) => Ordering::Equal,
                            (_, true) => Ordering::Less,
                            (_, false) => Ordering::Greater,
                        },
                    ));
                }
                if let CurvePoint2(CurvePointData2::AlgebraicCuspChord(other_point)) = other.point()
                {
                    decided!(other_point.consume_policy(policy), Ok);
                    if self == other_point {
                        return Ok(Classification::Decided(Ordering::Equal));
                    }
                    if let Some(order) = decided!(
                        optional_predicate(self.collinear_semicircle_contact_order(
                            other_point,
                            chord.data.parameter_axis,
                            policy
                        )?),
                        Ok
                    ) {
                        return Ok(Classification::Decided(order));
                    }
                    let axis = chord.data.parameter_axis;
                    let order = self.cmp_on_axis_by_refinement(other_point, axis.axis, policy);
                    if let Some(order) = decided!(optional_predicate(order), Ok) {
                        return Ok(Classification::Decided(if axis.coordinate_increases {
                            order
                        } else {
                            order.reverse()
                        }));
                    }
                }
                if let CurvePoint2(CurvePointData2::AlgebraicCuspChordDerived(other_point)) =
                    other.point()
                    && let BezierAlgebraicCuspDerivedPointSource2::Chord(source) =
                        &other_point.data.source
                    && source == self
                    && other_point.data.radial_scale == Real::one()
                    && other_point.data.perpendicular_scale == Real::zero()
                {
                    let axis = chord.data.parameter_axis;
                    let (delta, perpendicular) = match axis.axis {
                        Axis2::X => (
                            &other_point.data.translation_x,
                            &other_point.data.translation_y,
                        ),
                        Axis2::Y => (
                            &other_point.data.translation_y,
                            &other_point.data.translation_x,
                        ),
                    };
                    if perpendicular.zero_status() == ZeroKnowledge::Zero {
                        let sign = match real_sign(delta, policy) {
                            Some(sign) => sign,
                            None => {
                                return Ok(Classification::Uncertain(UncertaintyReason::RealSign));
                            }
                        };
                        let coordinate_order = match sign {
                            RealSign::Negative => Ordering::Greater,
                            RealSign::Zero => Ordering::Equal,
                            RealSign::Positive => Ordering::Less,
                        };
                        return Ok(Classification::Decided(if axis.coordinate_increases {
                            coordinate_order
                        } else {
                            coordinate_order.reverse()
                        }));
                    }
                }
                if let Some(direction) = map.axis_direction()
                    && let Some(sign) = decided!(
                        optional_predicate(
                            map.data.semicircle.axis_chord_contact_minus_point_sign(
                                other.point(),
                                direction,
                                contact.branch,
                                policy,
                            )?
                        ),
                        Ok
                    )
                {
                    let order = crate::classify::sign_order(sign);
                    return Ok(Classification::Decided(
                        if direction.parameter_axis().coordinate_increases
                            == chord.data.parameter_axis.coordinate_increases
                        {
                            order
                        } else {
                            order.reverse()
                        },
                    ));
                }
                // The source contact's correlated axis predicate is a fast path,
                // not the only authority for the shared support. A derived
                // fillet/chamfer point can retain a different exact field and
                // still be ordered by the monotone coordinate below.
            }
            if chord.shares_retained_support(other.chord()) {
                let axis = chord.data.parameter_axis;
                let point = CurvePoint2::from(self.clone());
                let order = algebraic_chord_point_coordinate_order(
                    &point,
                    other.point(),
                    axis.axis,
                    policy,
                )?;
                return Ok(if axis.coordinate_increases {
                    order
                } else {
                    order.map(Ordering::reverse)
                });
            }
            Err(CurveError::Topology(
                "cusp/chord point was compared on an unrelated chord".into(),
            ))
        })
    }

    /// Return `On` for the shared support. Otherwise evaluate the oriented
    /// line determinant as a linear form. A chord with no exact line view
    /// blocks this route. No segment clipping is performed.
    pub(in crate::bezier_offset) fn oriented_side_to_chord(
        &self,
        chord: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> CurveResult<Classification<crate::classify::LineSide>> {
        classify_result_with_work(|| {
            let (map, _) = self.map_contact();
            map.validate_policy(policy)?;
            decided!(self.consume_policy(policy), Ok);
            if map.data.chord.shares_retained_support(chord) {
                return Ok(Classification::Decided(crate::classify::LineSide::On));
            }
            let Some(line) = chord.exact_line() else {
                return Ok(Classification::Uncertain(UncertaintyReason::Unsupported));
            };
            let delta_x = line.end().x() - line.start().x();
            let delta_y = line.end().y() - line.start().y();
            let x_factor = -delta_y;
            let y_factor = delta_x;
            let value = &x_factor * line.start().x() + &y_factor * line.start().y();
            Ok(self
                .linear_order_to_real(&x_factor, &y_factor, &value, policy)?
                .map(|order| {
                    crate::classify::LineSide::from_real_sign(match order {
                        Ordering::Less => RealSign::Negative,
                        Ordering::Equal => RealSign::Zero,
                        Ordering::Greater => RealSign::Positive,
                    })
                }))
        })
    }
}

impl BezierAlgebraicCuspChordDerivedPoint2 {
    /// Consume the original selection before using an affine image as a
    /// geometric witness. Translation and radial scaling retain that source.
    pub(crate) fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        self.data.source.consume_policy(policy)
    }
}

impl BezierAlgebraicCuspDerivedPointSource2 {
    /// Check the mapped selection even when a previously constructed point
    /// can answer the query without revisiting the source parameter.
    fn consume_policy(&self, policy: &CurveContext) -> Classification<()> {
        decided!(decided_after_work(()));
        match self {
            Self::Chord(point) => point.consume_policy(policy),
            Self::Mapped { parameter, .. } => {
                let source = BezierAlgebraicCuspSemicircleParameter2::Mapped(parameter.clone());
                if source.validate_policy(policy).is_err() {
                    return Classification::Uncertain(UncertaintyReason::Unsupported);
                }
                if let Some(retained) = source.evidence_policy() {
                    decided!(policy.consume_retained_policy(retained));
                }
                Classification::Decided(())
            }
        }
    }

    /// Returns whether two affine derivations start from the same exact mapped
    /// point.  The optional point field is only an alternate evaluation cache;
    /// mapped-parameter evidence remains the geometric authority.
    pub(in crate::bezier_offset) fn shares_exact_evidence(&self, other: &Self) -> bool {
        match (self, other) {
            (Self::Chord(first), Self::Chord(second)) => first == second,
            (
                Self::Mapped {
                    parameter: first, ..
                },
                Self::Mapped {
                    parameter: second, ..
                },
            ) => BezierAlgebraicCuspSemicircleParameter2::Mapped(first.clone())
                .shares_exact_evidence(&BezierAlgebraicCuspSemicircleParameter2::Mapped(
                    second.clone(),
                )),
            (Self::Chord(_), Self::Mapped { .. }) | (Self::Mapped { .. }, Self::Chord(_)) => false,
        }
    }

    /// Recover the original chord map and branch directly or through
    /// coincident circle transports. Other source families return `None`.
    pub(in crate::bezier_offset) fn chord_map_contact(
        &self,
    ) -> Option<(
        &BezierAlgebraicCuspSemicircleChordParameterMap2,
        &BezierAlgebraicCuspSemicircleChordContact2,
    )> {
        match self {
            Self::Chord(point) => Some(point.map_contact()),
            Self::Mapped { parameter, .. } => parameter
                .coincident_chord_source()
                .map(|(map, contact, _)| (map, contact)),
        }
    }

    /// Borrow an immediate pair contact and its first-carrier flag. A
    /// transported parameter needs the separate coincident lookup.
    pub(in crate::bezier_offset) fn direct_pair_map_contact(
        &self,
    ) -> Option<(
        &BezierAlgebraicCuspSemicirclePairParameterMap2,
        &BezierAlgebraicCuspSemicirclePairContact2,
        bool,
    )> {
        let Self::Mapped { parameter, .. } = self else {
            return None;
        };
        let BezierAlgebraicCuspSemicircleMappedParameterData2::Pair {
            map,
            contact,
            first,
        } = parameter.as_ref()
        else {
            return None;
        };
        Some((map, contact, *first))
    }

    /// Recovers the pair contact below exact coincident-circle transports.
    /// Those wrappers change only the selected chart, so the represented
    /// Cartesian point remains the pair map's existing contact point.
    pub(in crate::bezier_offset) fn coincident_pair_map_contact(
        &self,
    ) -> Option<(
        &BezierAlgebraicCuspSemicirclePairParameterMap2,
        &BezierAlgebraicCuspSemicirclePairContact2,
        bool,
    )> {
        let Self::Mapped { parameter, .. } = self else {
            return None;
        };
        let (map, contact, first, _) = parameter.coincident_pair_source()?;
        Some((map, contact, first))
    }

    /// Return the circle whose center defines the radial basis of this image.
    pub(in crate::bezier_offset) fn semicircle(&self) -> &BezierAlgebraicCuspSemicircle2 {
        match self {
            Self::Chord(point) => &point.map_contact().0.data.semicircle,
            Self::Mapped { parameter, .. } => parameter.semicircle_carrier(),
        }
    }

    /// Check compatibility of the underlying chord or mapped selection.
    /// Use `consume_policy` before relying on a qualified decision.
    pub(in crate::bezier_offset) fn validate_policy(
        &self,
        policy: &CurveContext,
    ) -> CurveResult<()> {
        match self {
            Self::Chord(point) => point.map_contact().0.validate_policy(policy),
            Self::Mapped { parameter, .. } => {
                BezierAlgebraicCuspSemicircleParameter2::Mapped(parameter.clone())
                    .validate_policy(policy)
            }
        }
    }

    /// Look through coincident charts for the original rational carrier and
    /// its map policy. Both ordinary and selected-fiber maps can supply it.
    pub(in crate::bezier_offset) fn rational_contact_source(
        &self,
    ) -> Option<(&RationalBezier2, CurveContext)> {
        let Self::Mapped { parameter, .. } = self else {
            return None;
        };
        match parameter.coincident_base_data() {
            BezierAlgebraicCuspSemicircleMappedParameterData2::Rational { map, .. } => {
                Some((&map.data.curve, map.data.policy))
            }
            BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberRational {
                map,
                ..
            } => Some((&map.data.curve, map.data.policy)),
            _ => None,
        }
    }

    /// Returns `cross(P-C, T)` when this source is a mapped circle contact and
    /// `T` is an authored source-tangent chord at that same contact.
    ///
    /// The contact map already owns `dot(T_circle, T_source)`, while
    /// `T_circle = turn * J(P-C)` up to a positive chart scale. Hence
    /// `cross(P-C, T_source) = turn * dot(T_circle, T_source)`. Multiplying by
    /// the analytic chord's retained tangent-displacement sign recovers its
    /// actual traversal without constructing either endpoint field.
    pub(in crate::bezier_offset) fn radial_cross_authored_tangent_sign(
        &self,
        tangent: &BezierAlgebraicChord2,
        policy: &CurveContext,
    ) -> Option<CurveResult<Classification<RealSign>>> {
        let Self::Mapped { parameter, .. } = self else {
            return None;
        };
        #[cfg(test)]
        if std::env::var_os("HYPERCURVE_DEBUG_PAIR_SCALAR").is_some() {
            let kind = match parameter.as_ref() {
                BezierAlgebraicCuspSemicircleMappedParameterData2::Rational { .. } => "rational",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberRational {
                    ..
                } => "selected-rational",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberParallel {
                    ..
                } => "selected-parallel",
                BezierAlgebraicCuspSemicircleMappedParameterData2::Parallel { .. } => "parallel",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedParallelContact {
                    ..
                } => "selected-contact",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedCircularTangentContact {
                    ..
                } => "selected-circular",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedPairContact { .. } => {
                    "selected-pair"
                }
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedChordNormalContact {
                    ..
                } => "selected-chord-normal",
                BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedChordParallelNormalContact {
                    ..
                } => "selected-chord-parallel-normal",
                BezierAlgebraicCuspSemicircleMappedParameterData2::Pair { .. } => "pair",
                BezierAlgebraicCuspSemicircleMappedParameterData2::Chord { .. } => "chord",
                BezierAlgebraicCuspSemicircleMappedParameterData2::PairOverlap { .. } => {
                    "pair-overlap"
                }
                BezierAlgebraicCuspSemicircleMappedParameterData2::PairOverlapMap { .. } => {
                    "pair-overlap-map"
                }
                BezierAlgebraicCuspSemicircleMappedParameterData2::SimilarityTransport {
                    ..
                } => "similarity",
                BezierAlgebraicCuspSemicircleMappedParameterData2::Chamfer { .. } => "chamfer",
                BezierAlgebraicCuspSemicircleMappedParameterData2::IncidentPoint { .. } => "incident-point",
            };
            eprintln!("radial/source tangent source kind={kind}");
        }
        if let Classification::Uncertain(reason) = self.consume_policy(policy) {
            return Some(Ok(Classification::Uncertain(reason)));
        }
        let displacement_sign = match parameter.as_ref() {
            BezierAlgebraicCuspSemicircleMappedParameterData2::IncidentPoint { .. } => None,
            BezierAlgebraicCuspSemicircleMappedParameterData2::Rational { map, contact } => {
                tangent.authored_source_tangent_displacement_sign(
                    &contact.other_parameter,
                    None,
                    policy,
                    |source| {
                        matches!(
                            source,
                            BezierParallelSource2::Rational(curve) if curve == &map.data.curve
                        )
                    },
                )
            }
            BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberRational {
                map,
                other_parameter,
                ..
            } => tangent.authored_source_tangent_displacement_sign(
                &CurveParameter2::from_selected_fiber(other_parameter.clone()),
                None,
                policy,
                |source| {
                    matches!(
                        source,
                        BezierParallelSource2::Rational(curve) if curve == &map.data.curve
                    )
                },
            ),
            BezierAlgebraicCuspSemicircleMappedParameterData2::Parallel { map, contact } => {
                tangent.authored_source_tangent_displacement_sign(
                    &CurveParameter2::from(contact.parallel_parameter.clone()),
                    None,
                    policy,
                    |source| source == map.data.parallel.source(),
                )
            }
            BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberParallel {
                map,
                other_parameter,
                ..
            } => tangent.authored_source_tangent_displacement_sign(
                &CurveParameter2::from_selected_fiber(other_parameter.clone()),
                None,
                policy,
                |source| source == map.data.parallel.source(),
            ),
            BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedParallelContact { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedCircularTangentContact {
                ..
            }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedPairContact { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedChordNormalContact {
                ..
            }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedChordParallelNormalContact {
                ..
            }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::Pair { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::Chord { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::PairOverlap { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::PairOverlapMap { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::SimilarityTransport { .. }
            | BezierAlgebraicCuspSemicircleMappedParameterData2::Chamfer { .. } => None,
        }?;
        let tangent_dot = match parameter
            .ordinary_carrier_tangent_cross_dot_linear_combination_sign(
                &Real::zero(),
                &Real::one(),
                policy,
            ) {
            Ok(Some(sign)) => sign,
            Ok(None) => return None,
            Err(error) => return Some(Err(error)),
        };
        let turn_sign = if parameter.semicircle_carrier().is_clockwise() {
            RealSign::Negative
        } else {
            RealSign::Positive
        };
        Some(Ok(tangent_dot.map(|sign| {
            product_sign(sign, product_sign(turn_sign, displacement_sign))
        })))
    }

    /// Recover the original point from its chord or stored image. When the
    /// image is absent, ask the mapped parameter for existing evidence.
    pub(in crate::bezier_offset) fn retained_point(&self) -> Option<CurvePoint2> {
        match self {
            Self::Chord(point) => Some(CurvePoint2::from(point.clone())),
            Self::Mapped {
                point: Some(point), ..
            } => Some(point.clone()),
            Self::Mapped { parameter, .. } => parameter.retained_point_evidence().cloned(),
        }
    }

    /// Recognizes a coordinate that is constant on the same retained
    /// rational contact carrier. The two selected-fiber parameters may be
    /// unrelated algebraic roots; the rational Bernstein control net proves
    /// the coordinate identity without comparing either root.
    pub(in crate::bezier_offset) fn common_rational_constant_axis(
        &self,
        other: &Self,
        axis: Axis2,
        policy: &CurveContext,
    ) -> Option<Ordering> {
        let ((first, first_policy), (second, second_policy)) = (
            self.rational_contact_source()?,
            other.rational_contact_source()?,
        );
        if !policy.accepts_retained_policy(first_policy)
            || !policy.accepts_retained_policy(second_policy)
            || first != second
        {
            return None;
        }
        let value = match axis {
            Axis2::X => first.start().x(),
            Axis2::Y => first.start().y(),
        };
        first
            .homogeneous_controls()
            .iter()
            .all(|control| {
                let coordinate = match axis {
                    Axis2::X => control.x(),
                    Axis2::Y => control.y(),
                };
                compare_reals(
                    coordinate,
                    &(value * control.weight()),
                    &CurveContext::STRICT,
                ) == Some(Ordering::Equal)
            })
            .then_some(Ordering::Equal)
    }

    /// Enclose the original point before the affine transform. Prefer a
    /// retained point with the requested local or general bounds. Without one,
    /// try the native fiber and coincident carrier enclosures in source order.
    pub(in crate::bezier_offset) fn conservative_bounds_refined_impl(
        &self,
        refinement_steps: usize,
        policy: &CurveContext,
        local_only: bool,
    ) -> Classification<Aabb2> {
        classify_with_work(|| {
            decided!(self.consume_policy(policy));
            match self {
                Self::Chord(point) => point.conservative_bounds_refined(refinement_steps, policy),
                Self::Mapped {
                    point: Some(point), ..
                } => {
                    if local_only {
                        algebraic_chord_endpoint_local_bounds_refined(
                            point,
                            refinement_steps,
                            policy,
                        )
                    } else {
                        algebraic_chord_endpoint_bounds_refined(point, refinement_steps, policy)
                    }
                }
                Self::Mapped {
                    parameter,
                    point: None,
                } => parameter
                    .selected_fiber_point_bounds_refined(refinement_steps, policy)
                    .or_else(|| {
                        parameter.coincident_rational_point_bounds_refined(refinement_steps, policy)
                    })
                    .or_else(|| {
                        parameter.coincident_parallel_point_bounds_refined(refinement_steps, policy)
                    })
                    .or_else(|| {
                        parameter.coincident_chord_point_bounds_refined(refinement_steps, policy)
                    })
                    .or_else(|| {
                        parameter.coincident_pair_point_bounds_refined(refinement_steps, policy)
                    })
                    .unwrap_or(Classification::Uncertain(UncertaintyReason::Unsupported)),
            }
        })
    }

    /// Check the untransformed source against another point, reusing retained
    /// evidence. With no point image, only a selected rational fiber against
    /// scalar coordinates has a direct comparison here.
    pub(in crate::bezier_offset) fn same_original_point(
        &self,
        other: &CurvePoint2,
        policy: &CurveContext,
    ) -> Classification<bool> {
        classify_with_work(|| {
            decided!(self.consume_policy(policy));
            match self {
                Self::Chord(point) => point.same_point_evidence(other, policy),
                Self::Mapped {
                    point: Some(point), ..
                } => point.same_point(other, policy),
                Self::Mapped {
                    parameter,
                    point: None,
                } => {
                    if let (
                        BezierAlgebraicCuspSemicircleMappedParameterData2::SelectedFiberRational {
                            map,
                            other_parameter,
                            ..
                        },
                        CurvePoint2(CurvePointData2::Exact(point)),
                    ) = (parameter.as_ref(), other)
                    {
                        return exact_point_matches_axes(point, |axis, value| {
                            map.point_coordinate_order_to_real(other_parameter, axis, value, policy)
                        });
                    }
                    Classification::Uncertain(UncertaintyReason::Predicate)
                }
            }
        })
    }
}

/// Check resource precedence in the two coordinate projections of a contact.
#[cfg(test)]
mod tests {
    use super::*;

    /// Failure on x must stop y. A denied y must survive even after x
    /// separated the points. Ordinary sign uncertainty can still be resolved
    /// by a strict separation on the other axis.
    #[test]
    fn contact_projection_preserves_denial_on_either_axis() {
        let point = pt!(0, 0);
        for denied in [Axis2::X, Axis2::Y] {
            assert_eq!(
                exact_point_matches_axes(&point, |axis, _| {
                    if axis == denied {
                        return Err(CurveError::StorageUnavailable);
                    }
                    assert_eq!(axis, Axis2::X);
                    Ok(Classification::Decided(Ordering::Less))
                }),
                Classification::Uncertain(UncertaintyReason::StorageUnavailable)
            );
        }
        for reason in [
            UncertaintyReason::BudgetExhausted,
            UncertaintyReason::StorageUnavailable,
        ] {
            assert_eq!(
                exact_point_matches_axes(&point, |axis, _| {
                    assert_eq!(axis, Axis2::X);
                    Err(CurveError::Blocked { reason })
                }),
                Classification::Uncertain(reason)
            );
            assert_eq!(
                exact_point_matches_axes(&point, |axis, _| Ok(match axis {
                    Axis2::X => Classification::Decided(Ordering::Less),
                    Axis2::Y => Classification::Uncertain(reason),
                })),
                Classification::Uncertain(reason)
            );
        }
        assert_eq!(
            exact_point_matches_axes(&point, |axis, _| Ok(match axis {
                Axis2::X => Classification::Uncertain(UncertaintyReason::RealSign),
                Axis2::Y => Classification::Decided(Ordering::Greater),
            })),
            Classification::Decided(false)
        );
    }
}

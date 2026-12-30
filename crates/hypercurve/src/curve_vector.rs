//! Queries of correlated vector coordinates reuse the point-form owner.

use super::*;
use std::cmp::Ordering;

/// Converts comparison with zero into the sign of the queried projection.
pub(super) fn order_sign(order: Ordering) -> RealSign {
    match order {
        Ordering::Less => RealSign::Negative,
        Ordering::Equal => RealSign::Zero,
        Ordering::Greater => RealSign::Positive,
    }
}

impl CurveVector2 {
    /// Returns coordinates of a vector positively proportional to this vector.
    ///
    /// This preserves orientation and zeros, but does not promise the original
    /// derivative magnitude. For a selected parallel, the certified nonzero
    /// speed-ratio sign selects the orientation of its source velocity; only a
    /// positive factor is discarded. Other carriers retain their coordinates.
    pub fn direction_image(&self) -> ExactCurveResult<CurvePoint2> {
        let CurveVectorData2::SelectedParallel(parallel) = &self.data else {
            return self.coordinate_image();
        };
        let sign = Real::from(if parallel.ratio_sign == RealSign::Negative {
            -1
        } else {
            1
        });
        let result = resolve_certified_operation(&crate::policy::principal_context(), |policy| {
            parallel.velocity.coordinate_image(&sign, policy)
        })
        .map(crate::CurveOutcome::into_value)
        .map_err(|cause| {
            ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause)
        })?;
        ExactCurveError::decided(CurveOperation2::Evaluation, result)
    }

    /// Returns this vector's coordinates as one exact point image.
    ///
    /// This owns the original joint source, not two independently reconstructed
    /// roots. Selected native rational derivatives retain their parameter field.
    /// For a nonzero selected parallel the retained speed ratio supplies
    /// only its sign. Use [`Self::direction_image`] for an oriented vector.
    /// A refused coordinate pair or projection row blocks evaluation.
    pub fn coordinate_image(&self) -> ExactCurveResult<CurvePoint2> {
        resolve_curve_operation(
            CurveOperation2::Evaluation,
            None,
            &crate::policy::principal_context(),
            |policy| match &self.data {
                CurveVectorData2::Represented(value) => {
                    crate::policy::curve_result_with_work(|| {
                        Point2::try_new(value.dx().clone(), value.dy().clone())
                    })
                    .map(CurvePoint2::from)
                    .map_err(|cause| {
                        ExactCurveError::invalid_unattributed(CurveOperation2::Evaluation, cause)
                    })
                }
                CurveVectorData2::Joint(point) => Ok(point.as_ref().clone()),
                CurveVectorData2::Selected {
                    vector,
                    chart_factor,
                } => {
                    let result =
                        vector
                            .coordinate_image(chart_factor, policy)
                            .map_err(|cause| {
                                ExactCurveError::invalid_unattributed(
                                    CurveOperation2::Evaluation,
                                    cause,
                                )
                            })?;
                    ExactCurveError::decided(CurveOperation2::Evaluation, result)
                }
                CurveVectorData2::SelectedParallel(_) => Err(ExactCurveError::blocked(
                    CurveOperation2::Evaluation,
                    CurveFamily2::AnalyticParallel,
                    crate::UncertaintyReason::Unsupported,
                )),
            },
        )
        .map(CurveOutcome::into_value)
    }

    /// Compares `a*dx + b*dy` with an exact authored value.
    /// Original joint coordinates and denominator guards remain authoritative.
    /// Selected parallels require a structurally zero right-hand side. Other values return an analytic-parallel blocker.
    pub fn compare_linear_form(
        &self,
        a: &Real,
        b: &Real,
        rhs: &Real,
    ) -> ExactCurveResult<Ordering> {
        if let CurveVectorData2::SelectedParallel(parallel) = &self.data {
            if !rhs.definitely_zero() {
                return Err(ExactCurveError::blocked(
                    CurveOperation2::Classification,
                    CurveFamily2::AnalyticParallel,
                    crate::UncertaintyReason::Unsupported,
                ));
            }
            let vector = Self::selected(parallel.velocity.clone());
            let order = vector.compare_linear_form(a, b, rhs)?;
            return Ok(if parallel.ratio_sign == RealSign::Negative {
                order.reverse()
            } else {
                order
            });
        }
        self.coordinate_image()?
            .affine_form(a.clone(), b.clone(), Real::zero())
            .compare_to_real(rhs)
    }

    /// Constructs a rational query of both vector coordinates in their common
    /// source field. Original zero denominators are rejected before reduction.
    /// The selected-parallel radical carrier has no such view yet.
    pub fn rational_form(
        &self,
        numerator: hypersolve::BivariatePolynomial,
        denominator: hypersolve::BivariatePolynomial,
    ) -> ExactCurveResult<crate::CurvePointRationalForm2> {
        self.coordinate_image()?
            .rational_form(numerator, denominator)
    }

    /// Retains both vector components as one point definition, including shared
    /// root selections, rational denominators and inherited frame qualification.
    /// Refusal of the point box or interrupted work yields no vector.
    pub(crate) fn joint(point: CurvePoint2) -> Classification<Self> {
        crate::policy::classify_with_work(|| {
            crate::storage::boxed(point).map(|point| Self {
                data: CurveVectorData2::Joint(point),
            })
        })
    }
}

/// Check that failed projections leave a reusable exact vector.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::test_support::{assert_same_point, assert_storage_blocker};

    /// Project a Cartesian derivative through each public view. A
    /// refused coordinate pair must leave the original vector intact.
    #[test]
    fn tangent_storage_represented_vector() {
        let v = CurveVector2::from(CurveDerivative2::new(r!(3), r!(-4)));
        for project in [
            CurveVector2::coordinate_image,
            CurveVector2::direction_image,
        ] {
            assert_storage_blocker(
                Point2::refuse_storage(0, || project(&v)),
                CurveOperation2::Evaluation,
            );
            assert_same_point(
                &project(&v).unwrap(),
                &Point2::from_values(3, -4).into(),
                &CurveContext::STRICT,
            );
        }
    }
}

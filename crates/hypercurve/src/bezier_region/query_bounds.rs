//! Conservative boxes used to skip region winding and nesting predicates.

use super::*;

/// Per-fragment boxes and their optional outward-rounded union for one boundary.
#[derive(Clone, Debug)]
pub(super) struct LoopQueryBounds {
    /// Same order and length as the retained boundary.
    pub(super) fragments: Arc<[FragmentQueryBounds]>,
    /// Available only when every fragment of a nonempty loop has a finite enclosure.
    pub(super) approximate: Option<[f64; 4]>,
}

/// Exact or undecided outer bounds, with a floating enclosure for cheap ray rejection.
#[derive(Clone, Debug)]
pub(super) struct FragmentQueryBounds {
    /// Conservative exact box or the ordinary reason its construction declined.
    pub(super) exact: Classification<Aabb2>,
    /// Outward-rounded extrema of the decided box if all four are representable.
    pub(super) approximate: Option<[f64; 4]>,
}

impl CurveRegionBoundaryLoop2 {
    /// Reuse the first completed box pass under its policy, observing any terminal
    /// it consumed. Temporary predicate limits and preview tolerances use per-query
    /// bounds. A denied cold computation leaves the shared cache available for retry.
    pub(super) fn fragment_query_bounds(
        &self,
        policy: &CurveContext,
    ) -> Classification<Option<&LoopQueryBounds>> {
        if hypersolve::work_budget::exhaustion().is_some() {
            return Classification::Uncertain(UncertaintyReason::BudgetExhausted);
        }
        if policy.is_edge_preview()
            || policy.has_bounded_exact_predicate_budget()
            || (policy.selects_approximate_512() && !policy.permits_approximate_512())
        {
            return Classification::Decided(None);
        }
        match self.query_bounds.get_or_try_init(|| {
            resolve_certified_operation(policy, |attempt| {
                self.compute_fragment_query_bounds(attempt)
            })
            .map(|outcome| (*policy, outcome))
        }) {
            Ok((cached_policy, outcome))
                if cached_policy == policy && policy.consume_certainty(outcome.certainty) =>
            {
                Classification::Decided(Some(&outcome.value))
            }
            Ok(_) => Classification::Decided(None),
            Err(reason) => Classification::Uncertain(reason),
        }
    }

    /// Compute bounds in boundary order and expand the union only while every
    /// fragment has finite floating extrema. Ordinary declines stay available to
    /// the exact ray predicate. A resource failure publishes no partial array.
    fn compute_fragment_query_bounds(
        &self,
        policy: &CurveContext,
    ) -> Result<LoopQueryBounds, UncertaintyReason> {
        let mut fragments = Vec::new();
        fragments
            .try_reserve_exact(self.fragments.len())
            .map_err(|_| UncertaintyReason::StorageUnavailable)?;
        let mut union = Some([
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ]);
        for fragment in &self.fragments {
            let exact = crate::policy::classification_after_work(retained_fragment_query_bounds(
                fragment, policy,
            ));
            let approximate = match &exact {
                Classification::Decided(bounds) => f64_box(bounds),
                Classification::Uncertain(reason) if reason.is_resource_failure() => {
                    return Err(*reason);
                }
                Classification::Uncertain(_) => None,
            };
            union = union.zip(approximate).map(|(a, b)| {
                [
                    a[0].min(b[0]),
                    a[1].max(b[1]),
                    a[2].min(b[2]),
                    a[3].max(b[3]),
                ]
            });
            fragments.push(FragmentQueryBounds { exact, approximate });
        }
        if hypersolve::work_budget::exhaustion().is_some() {
            return Err(UncertaintyReason::BudgetExhausted);
        }
        Ok(LoopQueryBounds {
            fragments: fragments.into(),
            approximate: union.filter(|_| !self.fragments.is_empty()),
        })
    }
}

/// An optional query accelerator may decline an ordinary predicate. A failure
/// to reserve storage or complete work must still terminate the containing query.
pub(super) fn optional_query_evidence<T>(result: Classification<T>) -> Classification<Option<T>> {
    match crate::policy::classification_after_work(result) {
        Classification::Decided(value) => Classification::Decided(Some(value)),
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            Classification::Uncertain(reason)
        }
        Classification::Uncertain(_) => Classification::Decided(None),
    }
}

impl CurveRegion2 {
    /// Cache complete boxes for materialized loops. An ordinary bounds decline leaves
    /// the exact nesting or winding algorithm available. Resource failures remain typed.
    pub(super) fn native_boundary_bounds(
        &self,
        policy: &CurveContext,
    ) -> Classification<Option<&[Aabb2]>> {
        let Some(native_loops) = self.native_boundary_loops() else {
            return Classification::Decided(None);
        };
        let bounds =
            resolve_cached_classification(&self.data.native_boundary_bounds, policy, |attempt| {
                let mut bounds = Vec::with_capacity(native_loops.len());
                for boundary_loop in native_loops {
                    match native_loop_bounds(boundary_loop, attempt) {
                        Classification::Decided(boundary_bounds) => bounds.push(boundary_bounds),
                        Classification::Uncertain(reason) => {
                            return Ok::<_, core::convert::Infallible>(Classification::Uncertain(
                                reason,
                            ));
                        }
                    }
                }
                Ok(Classification::Decided(Arc::from(bounds)))
            })
            .expect("native boundary bound construction is infallible");
        optional_query_evidence(bounds.map(AsRef::as_ref))
    }
}

/// Certified outward f64 bounds of a `Real`: exact rationals directly, other
/// values through a certified rational interval. Aborted evaluation or
/// out-of-range values have none and stay on the exact path.
pub(crate) fn certified_f64_enclosure(value: &Real) -> Option<[f64; 2]> {
    if let Some(exact) = value.exact_rational_ref() {
        return exact.to_f64_enclosure();
    }
    let [lower, upper] = value.certified_rational_interval(-64)?;
    Some([lower.to_f64_enclosure()?[0], upper.to_f64_enclosure()?[1]])
}

/// Enclose both extrema of each Cartesian coordinate, in xmin, xmax, ymin, ymax order.
fn f64_box(bounds: &Aabb2) -> Option<[f64; 4]> {
    Some([
        certified_f64_enclosure(bounds.min().x())?[0],
        certified_f64_enclosure(bounds.max().x())?[1],
        certified_f64_enclosure(bounds.min().y())?[0],
        certified_f64_enclosure(bounds.max().y())?[1],
    ])
}

/// Test all four box corners against enclosures of the ray origin and direction.
/// A common strict side or a negative forward projection for every corner
/// excludes the whole box. The sign comparisons allow for input radii, floating
/// arithmetic and an absolute floor near zero. Overflow or an unresolved sign
/// leaves the box for the exact predicate.
pub(super) fn f64_box_certainly_misses_forward_ray(
    bounds: [f64; 4],
    origin: [[f64; 2]; 2],
    direction: [[f64; 2]; 2],
) -> bool {
    /// Relative slack for rounded corner, cross and forward projections.
    const MARGIN: f64 = 1.0e-9;
    // Midpoints and radii of the certified origin and direction intervals.
    let mid_radius = |[low, high]: [f64; 2]| ((low + high) * 0.5, (high - low) * 0.5);
    let (origin_x, origin_x_radius) = mid_radius(origin[0]);
    let (origin_y, origin_y_radius) = mid_radius(origin[1]);
    let (dx, dx_radius) = mid_radius(direction[0]);
    let (dy, dy_radius) = mid_radius(direction[1]);
    // |ab - a'b'| <= |a'| r_b + |b'| r_a + r_a r_b for a in a' +- r_a.
    let product_error = |a: f64, a_radius: f64, b: f64, b_radius: f64| {
        a.abs() * b_radius + b.abs() * a_radius + a_radius * b_radius
    };
    let mut side_signs = [true, true];
    let mut all_behind = true;
    for (x, y) in [
        (bounds[0], bounds[2]),
        (bounds[0], bounds[3]),
        (bounds[1], bounds[2]),
        (bounds[1], bounds[3]),
    ] {
        let delta_x = x - origin_x;
        let delta_y = y - origin_y;
        let scale = (x.abs() + origin_x.abs()) * (dx.abs() + dy.abs())
            + (y.abs() + origin_y.abs()) * (dx.abs() + dy.abs());
        let input_error = product_error(dy, dy_radius, delta_x, origin_x_radius)
            + product_error(dx, dx_radius, delta_y, origin_y_radius)
            + product_error(dx, dx_radius, delta_x, origin_x_radius)
            + product_error(dy, dy_radius, delta_y, origin_y_radius);
        let error = MARGIN * (scale + input_error) + input_error + 1.0e-300;
        let side = -dy * delta_x + dx * delta_y;
        let forward = dx * delta_x + dy * delta_y;
        // Finite enclosures can still overflow in midpoint or projection
        // arithmetic. NaN comparisons cannot certify exclusion: retain the
        // fragment for the exact predicate whenever this filter overflows.
        if !error.is_finite() || !side.is_finite() || !forward.is_finite() {
            return false;
        }
        if side >= -error {
            side_signs[0] = false;
        }
        if side <= error {
            side_signs[1] = false;
        }
        if forward >= -error {
            all_behind = false;
        }
    }
    side_signs[0] || side_signs[1] || all_behind
}

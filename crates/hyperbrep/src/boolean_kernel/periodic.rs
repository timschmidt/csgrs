//! Exact periodic chart lifts for retained surface intersections.

use super::*;

/// Missing or geometrically undecided support data leaves the original
/// trace usable. Work or storage refusal stops the entire partition.
fn optional_support<T>(decision: Classification<Option<T>>) -> Result<Option<T>, GeometryError> {
    match decision {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) if reason.is_resource_failure() => {
            Err(GeometryError::PlanarClassificationUnresolved(reason))
        }
        Classification::Uncertain(_) => Ok(None),
    }
}

/// Additional meridian cuts make every later finite latitude attach to a
/// boundary even on a single full-period cylinder face. They only partition
/// the existing material, like planar support cuts; original intersection
/// incidences remain in the graph and each new boundary is source-face owned.
/// Keep the original trace if its extension cannot be certified geometrically.
/// Propagate resource refusals from either chart bounds or clipping.
pub(super) fn axial_support_traces(
    model: &ArenaModel,
    face: FaceId,
    curves: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, GeometryError> {
    let surface = face_surface(model, face);
    let region = planar_face_region(model, face)?;
    let bounds = crate::error::classified(region.bounds())?;
    #[cfg(test)]
    let bounds = tests::inject(tests::Stage::Bounds, bounds);
    let Some(bounds) = optional_support(bounds)? else {
        return Ok(curves);
    };
    let mut result = Vec::new();
    for trace in curves {
        if trace.curve().kind() != crate::Curve3Kind::Line
            || !trace.pcurve(operand).is_iso_parameter_line()
        {
            result.push(trace);
            continue;
        }
        let a = trace
            .pcurve(operand)
            .point_at(trace.curve().domain().start())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        let b = trace
            .pcurve(operand)
            .point_at(trace.curve().domain().end())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        if exact_order(a.x(), b.x())? != Ordering::Equal {
            result.push(trace);
            continue;
        }
        let a = crate::Point2::new(a.x().clone(), bounds.min_y().clone());
        let b = crate::Point2::new(a.x.clone(), bounds.max_y().clone());
        let curve = Curve3::line(surface.evaluate_real(&a)?, surface.evaluate_real(&b)?)?;
        let pcurve = crate::Pcurve::new(Curve2::from(LineSeg2::try_new(
            hypercurve::Point2::new(a.x, a.y),
            hypercurve::Point2::new(b.x, b.y),
        )?));
        // On a native cylinder, constant u makes the entire v image affine.
        let support = SurfaceIntersectionCurve::from_certified_iso_boundary(
            curve,
            &pcurve,
            &Real::one(),
            &Real::zero(),
        )?
        .expect("a native constant-u cylinder line");
        let intervals = retained_curve_face_intervals(
            model,
            face,
            support.pcurve(operand),
            support.curve(),
            None,
        )?;
        #[cfg(test)]
        let intervals = tests::inject(tests::Stage::Clip, intervals);
        let Some(intervals) = optional_support(intervals)? else {
            result.push(trace);
            continue;
        };
        for interval in intervals {
            result.push(
                support
                    .trimmed_interval(&interval.start, &interval.end)?
                    .with_boundary_contacts(
                        operand,
                        interval.start_contacts,
                        interval.end_contacts,
                    ),
            );
        }
    }
    Ok(result)
}

/// Keep the union of complete iso-line images in one authored face chart.
/// Subtract previously retained intervals from each trace; splitting preserves
/// the original spatial curve, both pcurves and their endpoint evidence. The
/// intersection graph separately retains every original source incidence.
pub(super) fn disjoint_iso_traces(
    curves: Vec<SurfaceIntersectionCurve>,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, GeometryError> {
    /// Extract the constant axis and increasing extent of the varying coordinate.
    /// A non-iso pcurve declines, and unrepresentable endpoints propagate an error.
    fn interval(
        trace: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
    ) -> Result<Option<(bool, Real, Real, Real)>, GeometryError> {
        let pcurve = trace.pcurve(operand);
        if !pcurve.is_iso_parameter_line() {
            return Ok(None);
        }
        let a = pcurve
            .point_at(trace.curve().domain().start())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        let b = pcurve
            .point_at(trace.curve().domain().end())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        if exact_order(a.x(), b.x())? == Ordering::Equal {
            Ok(Some((
                true,
                a.x().clone(),
                exact_min(a.y(), b.y())?,
                exact_max(a.y(), b.y())?,
            )))
        } else if exact_order(a.y(), b.y())? == Ordering::Equal {
            Ok(Some((
                false,
                a.y().clone(),
                exact_min(a.x(), b.x())?,
                exact_max(a.x(), b.x())?,
            )))
        } else {
            Ok(None)
        }
    }
    /// Pull the retained UV interval back through the trace's affine parameter
    /// map and put the resulting spatial parameters in traversal order.
    fn subtrace(
        trace: &SurfaceIntersectionCurve,
        operand: SurfaceIntersectionOperand,
        u_constant: bool,
        lower: &Real,
        upper: &Real,
    ) -> Result<SurfaceIntersectionCurve, GeometryError> {
        let domain = trace.curve().domain();
        let a = trace
            .pcurve(operand)
            .point_at(domain.start())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        let b = trace
            .pcurve(operand)
            .point_at(domain.end())?
            .coordinates()
            .cloned()
            .ok_or(GeometryError::UnrepresentablePoint)?;
        let (a, b) = if u_constant {
            (a.y().clone(), b.y().clone())
        } else {
            (a.x().clone(), b.x().clone())
        };
        let scale = ((domain.represented_end()? - domain.represented_start()?) / (&b - &a))
            .map_err(GeometryError::Numeric)?;
        let first = domain.represented_start()? + (lower - &a) * &scale;
        let second = domain.represented_start()? + (upper - &a) * scale;
        trace.subcurve(&exact_min(&first, &second)?, &exact_max(&first, &second)?)
    }
    let mut result = Vec::<SurfaceIntersectionCurve>::new();
    for curve in curves {
        let mut pieces = vec![curve];
        for previous in &result {
            let Some((axis, constant, lower, upper)) = interval(previous, operand)? else {
                continue;
            };
            let mut remaining = Vec::new();
            for piece in pieces {
                let Some((other_axis, other_constant, start, end)) = interval(&piece, operand)?
                else {
                    remaining.push(piece);
                    continue;
                };
                if axis != other_axis
                    || exact_order(&constant, &other_constant)? != Ordering::Equal
                    || exact_order(&start, &upper)? != Ordering::Less
                    || exact_order(&end, &lower)? != Ordering::Greater
                {
                    remaining.push(piece);
                    continue;
                }
                if exact_order(&start, &lower)? == Ordering::Less {
                    remaining.push(subtrace(&piece, operand, axis, &start, &lower)?);
                }
                if exact_order(&end, &upper)? == Ordering::Greater {
                    remaining.push(subtrace(&piece, operand, axis, &upper, &end)?);
                }
            }
            pieces = remaining;
            if pieces.is_empty() {
                break;
            }
        }
        result.extend(pieces);
    }
    Ok(result)
}

/// Shift only the selected operand's iso pcurve by each pair of whole periods
/// that can meet this face's trim bounds. Boundaryless, nonperiodic and
/// non-iso cases reuse the original trace. An undecided trim box propagates.
pub(super) fn periodic_face_trace_lifts(
    model: &ArenaModel,
    face: FaceId,
    intersection: &SurfaceIntersectionCurve,
    operand: SurfaceIntersectionOperand,
) -> Result<Vec<SurfaceIntersectionCurve>, GeometryError> {
    let pcurve = intersection.pcurve(operand);
    let surface = face_surface(model, face);
    let periodic = |domain: &crate::SurfaceParameterDomain| {
        matches!(domain, crate::SurfaceParameterDomain::Periodic { .. })
    };
    if face_is_boundaryless(model, face)
        || !pcurve.is_iso_parameter_line()
        || (!periodic(surface.domain().u()) && !periodic(surface.domain().v()))
    {
        return Ok(vec![intersection.clone()]);
    }
    let region = planar_face_region(model, face)?;
    let bounds = match crate::error::classified_present(region.bounds())? {
        Classification::Decided(bounds) => bounds,
        Classification::Uncertain(reason) => {
            // Clipping an unshifted trace could certify the wrong periodic
            // chart as empty. Lack of a chart bound is a blocker, not a proof
            // that no equivalent lift intersects this face.
            return Err(GeometryError::PlanarClassificationUnresolved(reason));
        }
    };
    let start = pcurve
        .point_at(intersection.curve().domain().start())?
        .coordinates()
        .cloned()
        .ok_or(GeometryError::UnrepresentablePoint)?;
    let end = pcurve
        .point_at(intersection.curve().domain().end())?
        .coordinates()
        .cloned()
        .ok_or(GeometryError::UnrepresentablePoint)?;
    let u = periodic_offsets(
        surface.domain().u(),
        start.x(),
        end.x(),
        bounds.min_x(),
        bounds.max_x(),
    )?;
    let v = periodic_offsets(
        surface.domain().v(),
        start.y(),
        end.y(),
        bounds.min_y(),
        bounds.max_y(),
    )?;
    let mut lifts = Vec::with_capacity(u.len() * v.len());
    for u in &u {
        for v in &v {
            lifts.push(intersection.translated_iso_pcurve(operand, u, v)?);
        }
    }
    Ok(lifts)
}

/// Return whole-period translations that give a positive-length intersection
/// with the trim interval. A constant input coordinate also retains equality
/// at either trim endpoint. A nonperiodic coordinate gets zero translation.
/// More than three candidate turns exceeds this chart implementation.
pub(super) fn periodic_offsets(
    domain: &crate::SurfaceParameterDomain,
    a: &Real,
    b: &Real,
    min: &Real,
    max: &Real,
) -> Result<Vec<Real>, GeometryError> {
    let crate::SurfaceParameterDomain::Periodic { period, .. } = domain else {
        return Ok(vec![Real::zero()]);
    };
    let lower = exact_min(a, b)?;
    let upper = exact_max(a, b)?;
    let first = ((min - &upper) / period)
        .map_err(GeometryError::Numeric)?
        .ceil_certified()
        .map_err(GeometryError::Numeric)?;
    let last = ((max - &lower) / period)
        .map_err(GeometryError::Numeric)?
        .floor_certified()
        .map_err(GeometryError::Numeric)?;
    let first = Real::new(hyperreal::Rational::from_bigint(first));
    let last = Real::new(hyperreal::Rational::from_bigint(last));
    // At most three copies intersect one supported period-wide chart.
    // This bounds enumeration independently of a distant authored origin.
    if exact_order(&(&last - &first), &Real::from(2))? == Ordering::Greater {
        return Err(GeometryError::UnsupportedIntersection);
    }
    let mut offsets = Vec::new();
    for step in 0..3 {
        let turn = &first + Real::from(step);
        if exact_order(&turn, &last)? == Ordering::Greater {
            break;
        }
        let offset = turn * period;
        let low = exact_max(&(&lower + &offset), min)?;
        let high = exact_min(&(&upper + &offset), max)?;
        let order = exact_order(&low, &high)?;
        if order == Ordering::Less
            || (order == Ordering::Equal && exact_order(&lower, &upper)? == Ordering::Equal)
        {
            offsets.push(offset);
        }
    }
    Ok(offsets)
}

/// Exercise the two fallback decisions on a real cylinder meridian.
#[cfg(test)]
mod tests {
    use super::*;

    /// Give the requested decision a single synthetic blocker after its query.
    #[derive(Clone, Copy, PartialEq)]
    pub(super) enum Stage {
        /// Extents needed to lengthen the trace.
        Bounds,
        /// Closed face intervals on the lengthened trace.
        Clip,
    }

    thread_local! {
        /// One pending result substitution, isolated from parallel tests.
        static BLOCK: std::cell::Cell<Option<(Stage, UncertaintyReason)>> = const { std::cell::Cell::new(None) };
    }

    /// Replace only a successful classification at the selected stage.
    pub(super) fn inject<T>(stage: Stage, result: Classification<T>) -> Classification<T> {
        if let Some((requested, reason)) = BLOCK.get()
            && stage == requested
        {
            assert!(result.is_decided());
            BLOCK.set(None);
            return Classification::Uncertain(reason);
        }
        result
    }

    /// An ordering failure can leave the original z interval `[1,3]`.
    /// Resource failures must stop. Retrying must reach both rims at 0 and 4.
    fn check_support(stage: Stage) {
        use UncertaintyReason::{BudgetExhausted, StorageUnavailable};
        let (model, _) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
        let (face, _) = model
            .faces()
            .find(|(id, _)| face_surface(&model, *id).kind() == crate::SurfaceKind::Cylinder)
            .unwrap();
        let u = (Real::pi() / Real::from(4)).unwrap();
        let point = |z: i32| {
            Point3::new(
                Real::from(2).sqrt().unwrap(),
                Real::from(2).sqrt().unwrap(),
                z.into(),
            )
        };
        let line = LineSeg2::try_new(
            hypercurve::Point2::new(u.clone(), 1.into()),
            hypercurve::Point2::new(u, 3.into()),
        )
        .unwrap();
        let trace = SurfaceIntersectionCurve::from_certified_iso_boundary(
            Curve3::line(point(1), point(3)).unwrap(),
            &crate::Pcurve::new(line.into()),
            &Real::one(),
            &Real::zero(),
        )
        .unwrap()
        .unwrap();
        for operand in [
            SurfaceIntersectionOperand::First,
            SurfaceIntersectionOperand::Second,
        ] {
            let run = || axial_support_traces(&model, face, vec![trace.clone()], operand);
            for reason in [
                UncertaintyReason::Ordering,
                BudgetExhausted,
                StorageUnavailable,
            ] {
                BLOCK.set(Some((stage, reason)));
                let attempt = run();
                assert!(BLOCK.get().is_none());
                let (result, lo, hi) = if matches!(reason, BudgetExhausted | StorageUnavailable) {
                    assert!(
                        matches!(attempt, Err(GeometryError::PlanarClassificationUnresolved(r)) if r == reason),
                        "{reason:?} must stop support extension"
                    );
                    (run().unwrap(), 0, 4)
                } else {
                    (attempt.unwrap(), 1, 3)
                };
                assert_eq!(result.len(), 1);
                let curve = result[0].curve();
                for (end, z) in [(curve.domain().start(), lo), (curve.domain().end(), hi)] {
                    assert!(
                        curve
                            .point_at(end)
                            .unwrap()
                            .coincides_with(&point(z).into())
                            .unwrap()
                    );
                }
                if lo == 0 {
                    assert_eq!(result[0].start_boundary_contacts(operand).len(), 1);
                    assert_eq!(result[0].end_boundary_contacts(operand).len(), 1);
                }
            }
        }
    }

    /// Preserve the reason when the UV bounds cannot be acquired.
    #[test]
    fn axial_support_bounds_refusal() {
        check_support(Stage::Bounds);
    }

    /// Preserve the reason when the long meridian cannot be clipped.
    #[test]
    fn axial_support_clip_refusal() {
        check_support(Stage::Clip);
    }

    /// A vertical cut at x = 1 splits two cylinder patches and both caps.
    /// No partition may escape after a storage refusal, even when the
    /// original traces already extend from rim to rim.
    #[test]
    fn axial_support_partition_retry() {
        use hypercurve::{CurveCertainty, PredicatePolicy, evaluate_under};
        let (model, solid) = crate::construction::cylinder(2.into(), 4.into()).unwrap();
        let (cutter, other) = crate::construction::cuboid(
            Point3::new(1.into(), (-3).into(), (-1).into()),
            Point3::new(3.into(), 3.into(), 5.into()),
        )
        .unwrap();
        let graph = intersection_graph(&model, solid, &cutter, other).unwrap();
        for policy in [PredicatePolicy::STRICT, PredicatePolicy::APPROXIMATE_512] {
            let receipt = evaluate_under(policy, || {
                for stage in [Stage::Bounds, Stage::Clip] {
                    let reason = UncertaintyReason::StorageUnavailable;
                    BLOCK.set(Some((stage, reason)));
                    let result = graph.partition_first_faces();
                    assert!(BLOCK.get().is_none());
                    let Err(BooleanError::Geometry(GeometryError::PlanarClassificationUnresolved(
                        r,
                    ))) = result
                    else {
                        panic!(
                            "expected a storage refusal, partition published = {}",
                            result.is_ok()
                        );
                    };
                    assert_eq!(r, reason);
                    let (partitioned, edits) = graph.partition_first_faces().unwrap();
                    assert_eq!(edits.len(), 4);
                    assert_eq!(
                        exact_order(
                            &partitioned.solid_volume(solid).unwrap(),
                            &(Real::from(16) * Real::pi()),
                        )
                        .unwrap(),
                        Ordering::Equal
                    );
                }
            });
            assert_eq!(receipt.certainty(), CurveCertainty::Certified);
        }
    }
}

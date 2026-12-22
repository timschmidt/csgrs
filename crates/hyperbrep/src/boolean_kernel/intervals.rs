//! Positive spatial intervals retained by one or both face charts.
//! Parameter comparisons decide coverage. Each chart owns its contacts
//! independently, even when two edges meet at the same spatial point.

use super::*;
use crate::Parameter;

/// A strictly increasing interval in a single spatial parameterization.
/// One slot describes a single trim. Two slots follow graph operand order.
/// Keep selected parameters intact when a scalar view is unavailable.
pub(super) struct RetainedInterval<const N: usize> {
    /// First retained parameter, including its selection evidence.
    pub(super) start: Parameter,
    /// Last retained parameter in the same chart.
    pub(super) end: Parameter,
    /// All incident boundary uses at the lower end, by face.
    pub(super) start_contacts: [Vec<SurfaceIntersectionBoundaryContact>; N],
    /// All incident boundary uses at the upper end, by face.
    pub(super) end_contacts: [Vec<SurfaceIntersectionBoundaryContact>; N],
}

impl<const N: usize> RetainedInterval<N> {
    /// Restrict both pcurves with the spatial curve and transfer each
    /// endpoint list to its specified operand. Propagate restriction errors.
    pub(super) fn fragment(
        self,
        trace: &SurfaceIntersectionCurve,
        operands: [SurfaceIntersectionOperand; N],
    ) -> Result<SurfaceIntersectionCurve, GeometryError> {
        let mut part = trace.trimmed_interval(&self.start, &self.end)?;
        for ((operand, start), end) in operands
            .into_iter()
            .zip(self.start_contacts)
            .zip(self.end_contacts)
        {
            part = part.with_boundary_contacts(operand, start, end);
        }
        Ok(part)
    }
}

/// Copy incident records after reserving their exact count. The geometry
/// referenced by each contact retains its original selection and source.
pub(super) fn copy_contacts(
    contacts: &[SurfaceIntersectionBoundaryContact],
) -> Result<Vec<SurfaceIntersectionBoundaryContact>, GeometryError> {
    let mut copy = reserved_geometry_buffer(contacts.len())?;
    copy.extend_from_slice(contacts);
    Ok(copy)
}

/// Keep incidence only at a bound retained by the intersection. A new
/// interior cut inherits no boundary use from this face.
fn contacts_at(
    parameter: &Parameter,
    bound: &Parameter,
    contacts: &[SurfaceIntersectionBoundaryContact],
) -> Result<Vec<SurfaceIntersectionBoundaryContact>, GeometryError> {
    if parameter.compare(bound)? == Ordering::Equal {
        copy_contacts(contacts)
    } else {
        Ok(Vec::new())
    }
}

impl RetainedInterval<1> {
    /// Intersect intervals in a common chart. A point contact has no
    /// positive span. Check the two ends of the first face before the
    /// second and preserve comparison and storage failures.
    pub(super) fn intersection(
        &self,
        other: &Self,
    ) -> Result<Option<RetainedInterval<2>>, GeometryError> {
        let start = if self.start.compare(&other.start)? == Ordering::Less {
            &other.start
        } else {
            &self.start
        };
        let end = if self.end.compare(&other.end)? == Ordering::Greater {
            &other.end
        } else {
            &self.end
        };
        if start.compare(end)? != Ordering::Less {
            return Ok(None);
        }
        let first_start = contacts_at(start, &self.start, &self.start_contacts[0])?;
        let first_end = contacts_at(end, &self.end, &self.end_contacts[0])?;
        let second_start = contacts_at(start, &other.start, &other.start_contacts[0])?;
        let second_end = contacts_at(end, &other.end, &other.end_contacts[0])?;
        Ok(Some(RetainedInterval {
            start: start.clone(),
            end: end.clone(),
            start_contacts: [first_start, second_start],
            end_contacts: [first_end, second_end],
        }))
    }
}

/// Preserve source order within each face at a shared exterior end.
/// The caller discards all staged intervals if a list cannot grow.
fn append_contacts<const N: usize>(
    retained: &mut [Vec<SurfaceIntersectionBoundaryContact>; N],
    incoming: [Vec<SurfaceIntersectionBoundaryContact>; N],
) -> Result<(), GeometryError> {
    for (target, contacts) in retained.iter_mut().zip(incoming) {
        append_geometry(target, contacts)?;
    }
    Ok(())
}

/// Most positive clips consist of one interval. Reserve just that
/// record on the first hit, then grow geometrically for fragmented
/// boundaries. Leave an empty clip allocation-free.
pub(super) fn push<const N: usize>(
    intervals: &mut Vec<RetainedInterval<N>>,
    interval: RetainedInterval<N>,
) -> Result<(), GeometryError> {
    if intervals.capacity() == 0 {
        *intervals = geometry_vec([interval])?;
        Ok(())
    } else {
        push_geometry(intervals, interval)
    }
}

/// Stably order by lower bound and unite touching or overlapping spans.
/// Combine equal exterior ends and discard interior junctions. Sorting
/// can take quadratic comparisons. Reuse the input for the union, which
/// cannot grow. An undecided order or refused buffer aborts the union.
pub(super) fn coalesce<const N: usize>(
    mut intervals: Vec<RetainedInterval<N>>,
) -> Result<Vec<RetainedInterval<N>>, GeometryError> {
    if intervals.len() < 2 {
        return Ok(intervals);
    }
    let mut ordered: Vec<RetainedInterval<N>> = reserved_geometry_buffer(intervals.len())?;
    for interval in intervals.drain(..) {
        let mut insertion = ordered.len();
        while insertion > 0
            && interval.start.compare(&ordered[insertion - 1].start)? == Ordering::Less
        {
            insertion -= 1;
        }
        ordered.insert(insertion, interval);
    }
    for interval in ordered {
        let Some(previous) = intervals.last_mut() else {
            intervals.push(interval);
            continue;
        };
        if interval.start.compare(&previous.end)? == Ordering::Greater {
            intervals.push(interval);
            continue;
        }
        if interval.start.compare(&previous.start)? == Ordering::Equal {
            append_contacts(&mut previous.start_contacts, interval.start_contacts)?;
        }
        match interval.end.compare(&previous.end)? {
            Ordering::Greater => {
                previous.end = interval.end;
                previous.end_contacts = interval.end_contacts;
            }
            Ordering::Equal => append_contacts(&mut previous.end_contacts, interval.end_contacts)?,
            Ordering::Less => {}
        }
    }
    Ok(intervals)
}

/// Check per-face endpoint incidence and retry after each refused allocation.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::reservation::with_refused_reservation;

    /// A vertical boundary starts at the spatial cut (x,0,0). Its
    /// chart uses the supplied ordinate at that point.
    fn contact(x: i32, ordinate: i32) -> SurfaceIntersectionBoundaryContact {
        let point = Point3::new(x.into(), 0.into(), 0.into());
        let edge = Curve3::line(point.clone(), Point3::new(x.into(), 1.into(), 0.into())).unwrap();
        SurfaceIntersectionBoundaryContact::new(
            edge,
            Real::zero().into(),
            None,
            hypercurve::Point2::from_values(x, ordinate).into(),
            point.into(),
        )
    }

    /// The first face ends at 2 and the second begins at 1. Their
    /// common span keeps just the corresponding exterior hits.
    #[test]
    fn common_span_contact_retry() {
        let face = |a: i32, b: i32, chart| RetainedInterval {
            start: Real::from(a).into(),
            end: Real::from(b).into(),
            start_contacts: [vec![contact(a, chart)]],
            end_contacts: [vec![contact(b, chart)]],
        };
        let first = face(0, 2, 4);
        let second = face(1, 3, 7);
        let run = || first.intersection(&second);
        for skip in 0..2 {
            assert!(matches!(
                with_refused_reservation::<SurfaceIntersectionBoundaryContact, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        let common = run().unwrap().unwrap();
        assert_eq!(common.start.try_real(), Some(&Real::one()));
        assert_eq!(common.end.try_real(), Some(&Real::from(2)));
        assert!(common.start_contacts[0].is_empty());
        assert!(common.end_contacts[1].is_empty());
        for (list, x, chart) in [
            (&common.start_contacts[1], 1, 7),
            (&common.end_contacts[0], 2, 4),
        ] {
            assert_eq!(list.len(), 1);
            assert_eq!(
                list[0].pcurve_point().coordinates(),
                Some(&hypercurve::Point2::from_values(x, chart))
            );
        }
        assert!(first.intersection(&face(2, 3, 7)).unwrap().is_none());
    }

    /// Preserve contact order at both exterior ends and remove the
    /// interface at 2. The late duplicate forces both chart lists to grow.
    #[test]
    fn coalesced_span_storage_retry() {
        let span = |a: i32, b: i32, chart: i32| RetainedInterval {
            start: Real::from(a).into(),
            end: Real::from(b).into(),
            start_contacts: [vec![contact(a, chart)], vec![contact(a, chart + 10)]],
            end_contacts: [vec![contact(b, chart)], vec![contact(b, chart + 10)]],
        };
        let run = || {
            let mut spans = Vec::new();
            push(&mut spans, span(2, 3, 1))?;
            push(&mut spans, span(0, 2, 2))?;
            push(&mut spans, span(0, 3, 3))?;
            coalesce(spans)
        };
        // Single clip, growth past that one slot, then the ordering table.
        for skip in 0..3 {
            assert!(matches!(
                with_refused_reservation::<RetainedInterval<2>, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        for skip in 0..4 {
            assert!(matches!(
                with_refused_reservation::<SurfaceIntersectionBoundaryContact, _>(skip, run),
                Err(GeometryError::Numeric(hyperreal::Problem::Exhausted))
            ));
        }
        let parts = run().unwrap();
        assert_eq!(parts.len(), 1);
        let merged = &parts[0];
        assert_eq!(merged.start.try_real(), Some(&Real::zero()));
        assert_eq!(merged.end.try_real(), Some(&Real::from(3)));
        for (lists, x, charts) in [
            (&merged.start_contacts, 0, [2, 3]),
            (&merged.end_contacts, 3, [3, 1]),
        ] {
            for (list, offset) in lists.iter().zip([0, 10]) {
                assert_eq!(list.len(), 2);
                for (hit, chart) in list.iter().zip(charts) {
                    assert_eq!(
                        hit.pcurve_point().coordinates(),
                        Some(&hypercurve::Point2::from_values(x, chart + offset))
                    );
                }
            }
        }
    }
}

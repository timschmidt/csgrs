//! Face sites shared by permutation search and the bounded solver's initial proposal phase.

use crate::{AxisBox3, Bin3, CandidatePoint3, Real, predicate, replay};

/// Borrow a placed box's fixed extents and lower corner in axis order.
pub(crate) type PlacedBox<'a> = (&'a AxisBox3, [&'a Real; 3]);

/// Enumerate the origin and three positive face sites per placement in placement and axis order.
/// Retain both sites when exact equality of all three coordinates cannot be established.
pub(crate) fn points<'a>(placed: impl Iterator<Item = PlacedBox<'a>>) -> Vec<CandidatePoint3> {
    let mut points = vec![CandidatePoint3 {
        x: Real::zero(),
        y: Real::zero(),
        z: Real::zero(),
    }];
    let mut push_unique = |point: CandidatePoint3| {
        if !points.iter().any(|p| {
            predicate::equal(&p.x, &point.x)
                && predicate::equal(&p.y, &point.y)
                && predicate::equal(&p.z, &point.z)
        }) {
            points.push(point);
        }
    };
    for (size, [x, y, z]) in placed {
        push_unique(CandidatePoint3 {
            x: x + &size.x,
            y: y.clone(),
            z: z.clone(),
        });
        push_unique(CandidatePoint3 {
            x: x.clone(),
            y: y + &size.y,
            z: z.clone(),
        });
        push_unique(CandidatePoint3 {
            x: x.clone(),
            y: y.clone(),
            z: z + &size.z,
        });
    }
    points
}

/// Require closed containment and separation from every earlier box. A proved violation
/// decides the conjunction even after an undecided containment or pair comparison.
pub(crate) fn fits<'a>(
    bin: &Bin3,
    size: &AxisBox3,
    placed: impl Iterator<Item = PlacedBox<'a>>,
    point: &CandidatePoint3,
) -> Option<bool> {
    let origin = [&point.x, &point.y, &point.z];
    let mut fit = replay::contains(bin, size, origin);
    for (other_size, other_origin) in placed {
        if fit == Some(false) {
            break;
        }
        fit = predicate::decide_all!(
            fit,
            replay::disjoint(size, origin, other_size, other_origin)
        );
    }
    fit
}

/// Return the first certified fit and count each undecided visited site, including those before success.
pub(super) fn first_fit<'a>(
    bin: &Bin3,
    size: &AxisBox3,
    placed: impl Iterator<Item = PlacedBox<'a>> + Clone,
    undecided: &mut usize,
) -> Option<CandidatePoint3> {
    points(placed.clone())
        .into_iter()
        .find(|point| match fits(bin, size, placed.clone(), point) {
            Some(fit) => fit,
            None => {
                *undecided += 1;
                false
            }
        })
}

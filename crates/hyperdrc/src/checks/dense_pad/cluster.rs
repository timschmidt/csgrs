//! Required dense-cluster qualification and optional minimum ordering.

use super::DENSE_PAD_CLUSTER_MIN_PADS;
use crate::checks::{measurements, spatial::NativePointSpatialIndex};
use crate::kicad::CopperFeature;
use crate::{PcbGeometryUncertainty, Scalar};

/// One certified qualifying metric. The diagnostic calls it a minimum only
/// when every candidate and comparison needed for that claim was certified.
pub(super) struct MetricWitness<T> {
    /// Associated source record or pair. Pitch callers need only the value.
    pub(super) item: T,
    /// Native metric certified to meet the requested threshold.
    pub(super) value: Scalar,
    /// True only when the scan also established minimality.
    minimum_certified: bool,
}

impl<T> MetricWitness<T> {
    /// Pair the display value with the strongest label justified by the scan.
    pub(super) fn description(&self, minimum: &str, witness: &str) -> String {
        format!(
            "{} {:.6}",
            if self.minimum_certified {
                minimum
            } else {
                witness
            },
            self.value.fixed_decimal()
        )
    }
}

/// A certified qualifying alternative proves existence even if another metric
/// or optional minimum order is unavailable. Without that witness, unresolved
/// candidates remain a required failure. The enclosing operation checks the
/// shared budget before publishing any result.
pub(super) fn select_below<T>(
    candidates: impl IntoIterator<Item = Result<Option<(T, Scalar)>, PcbGeometryUncertainty>>,
    threshold: &Scalar,
    closed: bool,
) -> Result<Option<MetricWitness<T>>, PcbGeometryUncertainty> {
    let mut selected: Option<MetricWitness<T>> = None;
    let mut uncertainty = None;
    for candidate in candidates {
        let candidate = candidate.and_then(|candidate| {
            let Some((item, value)) = candidate else {
                return Ok(None);
            };
            let order = crate::scalar::try_compare(&value, threshold)?;
            Ok((order.is_lt() || (closed && order.is_eq())).then_some((item, value)))
        });
        match candidate {
            Ok(Some((item, value))) => {
                let replace = selected.as_ref().map_or(Ok(true), |current| {
                    crate::scalar::try_compare(&value, &current.value).map(|order| order.is_lt())
                });
                match replace {
                    Ok(true) => {
                        selected = Some(MetricWitness {
                            item,
                            value,
                            minimum_certified: true,
                        })
                    }
                    Ok(false) => {}
                    Err(error) => {
                        uncertainty.get_or_insert(error);
                    }
                }
            }
            Ok(None) => {}
            Err(error) => {
                uncertainty.get_or_insert(error);
            }
        }
    }
    if let Some(mut selected) = selected {
        selected.minimum_certified = uncertainty.is_none();
        Ok(Some(selected))
    } else {
        uncertainty.map_or(Ok(None), Err)
    }
}

/// One layer-wide group with a certified close pair. Connectivity
/// between its other pads is not required.
pub(super) struct DenseCluster {
    /// Center separation of a qualifying pair, optionally minimal.
    pub(super) pitch: MetricWitness<()>,
    /// Arithmetic mean of all submitted pad anchors, including duplicates.
    pub(super) center: [Scalar; 2],
}

/// Require at least sixteen records and a pair at most `threshold`
/// apart. A proved nonpositive threshold disables the screen. Native
/// enclosures may retain every pair. A failed pitch decision without
/// a certified witness blocks the review. Callers own the shared budget.
pub(super) fn dense_cluster_context(
    pads: &[&CopperFeature],
    threshold: &Scalar,
) -> Result<Option<DenseCluster>, PcbGeometryUncertainty> {
    if pads.len() < DENSE_PAD_CLUSTER_MIN_PADS
        || crate::scalar::compare(threshold, &Scalar::zero()).is_some_and(|order| order.is_le())
    {
        return Ok(None);
    }
    let index = NativePointSpatialIndex::new(pads.iter().map(|pad| &pad.location), threshold)?;
    let pitch = crate::checks::spatial::with_candidate_pairs(
        pads.len(),
        |left| index.later_candidates_near(left),
        |pairs| {
            select_below(
                pairs.map(|(left, right)| {
                    measurements::point_distance(&pads[left].location, &pads[right].location)
                        .map(|pitch| Some(((), pitch)))
                }),
                threshold,
                true,
            )
        },
    )?;
    Ok(pitch.map(|pitch| DenseCluster {
        pitch,
        center: average_location(pads),
    }))
}

/// Sum both authored coordinates in source order and divide by the
/// nonzero number of pads. The resulting mean may lie outside the copper.
fn average_location(features: &[&CopperFeature]) -> [Scalar; 2] {
    let mut sum = [Scalar::zero(), Scalar::zero()];
    for feature in features {
        sum[0] += &feature.location[0];
        sum[1] += &feature.location[1];
    }
    // dense_cluster_context requires at least sixteen entries before calling.
    let count = Scalar::from(features.len() as u64);
    [
        (sum[0].clone() / &count).expect("nonempty feature cluster count"),
        (sum[1].clone() / &count).expect("nonempty feature cluster count"),
    ]
}

/// For a positive cap, stop once that many matches are proved. Fewer
/// matches require every remaining candidate to be decided. Return
/// the first uncertainty if the exact lower count cannot be established.
pub(super) fn capped_match_count<T>(
    candidates: impl IntoIterator<Item = T>,
    cap: usize,
    mut predicate: impl FnMut(T) -> Result<bool, PcbGeometryUncertainty>,
) -> Result<usize, PcbGeometryUncertainty> {
    let mut count = 0;
    let mut uncertainty = None;
    for candidate in candidates {
        match predicate(candidate) {
            Ok(true) => {
                count += 1;
                if count >= cap {
                    return Ok(count);
                }
            }
            Ok(false) => {}
            Err(error) => {
                uncertainty.get_or_insert(error);
            }
        }
    }
    uncertainty.map_or(Ok(count), Err)
}

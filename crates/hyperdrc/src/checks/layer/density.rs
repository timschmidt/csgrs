//! Compare regularized copper area across layers and within a shared grid.
//!
//! Source profiles can overlap or repeat. Sum only disjoint material
//! components with holes intact. A component wholly in one cell contributes
//! its integral once. For partial cells the box overlap is exact only for a
//! proven axis-aligned rectangle. Other cuts require a native intersection.

use super::duplicates::overlap_area_upper_bound;
use super::sanity::subject;
use crate::checks::measurements::{bounds_center, report_point};
use crate::checks::{geometry_uncertainty_violation, intersection_for_check, review_layers};
use crate::geometry::{axis_aligned_rectangle, exact_real, rectangle_region};
use crate::operations::{buffer, collect_buffer, failure, reservation_failure, reserve};
use crate::projection::{NativeProfile, round_drawing_area};
use crate::report::{Severity, Violation, ViolationPolygon};
use crate::scalar::{half, try_compare, try_divide};
use crate::{PcbGeometryUncertainty, PcbRegion, Scalar};
use std::cmp::Reverse;
use std::collections::BinaryHeap;

/// Rule identifier shared by local warnings and inconclusive measurements.
const LOCAL: &str = "local-copper-density-readiness";

/// Preserve input order for batch failures. A refused name table fails
/// before the rule runs. Building the error itself still needs storage.
fn review_copper_layers(
    check: &str,
    layers: &[(String, PcbRegion)],
    body: impl FnOnce(&mut Vec<Violation>) -> Result<(), PcbGeometryUncertainty>,
) -> Vec<Violation> {
    let names = layers.iter().map(|(name, _)| name.as_str());
    match collect_buffer(names, "copper-layer-names", None) {
        Ok(names) => review_layers(check, &names, body),
        Err(error) => vec![geometry_uncertainty_violation(
            check,
            layers.iter().map(|(name, _)| name.clone()).collect(),
            error,
        )],
    }
}

/// Compare positive filled areas strictly above `min_area` in squared
/// input units. With at least two eligible layers, warn if the largest
/// area divided by the smallest exceeds `max_imbalance_ratio`. The first
/// input at each extreme wins ties. The warning has no spatial extent.
///
/// A failed source, table reservation, integral, comparison, division or shared work scope
/// makes the comparison inconclusive under STRICT. No layer can drop out
/// because a required measurement failed. See [`local_copper_density_readiness`]
/// for imbalances that cancel across a whole board.
pub fn copper_balance(
    copper_layers: &[(String, PcbRegion)],
    max_imbalance_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_copper_layers("copper-balance-readiness", copper_layers, |findings| {
        let mut measured = Vec::new();
        for (name, region) in copper_layers {
            let area = region.try_area()?;
            if try_compare(&area, min_area)?.is_gt() && try_compare(&area, &Scalar::zero())?.is_gt()
            {
                reserve(&mut measured, 1, "copper-balance-areas", Some(name))?;
                measured.push((name, area));
            }
        }

        if measured.len() < 2 {
            return Ok(());
        }

        let mut smallest = &measured[0];
        let mut largest = &measured[0];
        for measurement in &measured[1..] {
            if try_compare(&measurement.1, &smallest.1)?.is_lt() {
                smallest = measurement;
            }
            if try_compare(&measurement.1, &largest.1)?.is_gt() {
                largest = measurement;
            }
        }
        let (smallest_layer, smallest_area) = smallest;
        let (largest_layer, largest_area) = largest;
        let ratio = try_divide(largest_area, smallest_area)?;

        if try_compare(&ratio, max_imbalance_ratio)?.is_le() {
            return Ok(());
        }

        findings.push(Violation::new(
            "copper-balance-readiness",
            Severity::Warning,
            vec![(*smallest_layer).clone(), (*largest_layer).clone()],
            None,
            Vec::new(),
            Vec::new(),
            Some(format!(
                "copper area imbalance ratio {ratio:#.3} exceeds maximum {max_imbalance_ratio:#.3}; smallest layer {smallest_layer} area {smallest_area:#.6}, largest layer {largest_layer} area {largest_area:#.6}",
                ratio = ratio.diagnostic_decimal(-256),
                max_imbalance_ratio = max_imbalance_ratio.diagnostic_decimal(-256),
                smallest_area = smallest_area.diagnostic_decimal(-256),
                largest_area = largest_area.diagnostic_decimal(-256),
            )),
        ));
        Ok(())
    })
}

/// Compare copper fractions in square windows of side `window_size`,
/// starting at the lower left of the eligible material bounds. Clip
/// the final row and column to those bounds. Return warnings in row
/// order from bottom to top, then left to right within each row.
///
/// A nonpositive side or fewer than two layers disables the comparison.
/// A layer participates if it has a material component strictly above
/// `min_area`. Apply that same square-unit cutoff to cells and components
/// before clipping. Count a participating layer with no local fill as zero.
///
/// Warn when the highest fraction exceeds the lowest by at least 0.5
/// and their ratio strictly exceeds `max_density_ratio`. Positive over
/// zero is unbounded. Resolve ties by first sparse and last dense input.
/// This screens for process risk without modeling etch or plating.
///
/// The marker rounds the native center independently of the corners.
/// The display area rounds once from the exact product of differences
/// of the displayed corners. A collapsed edge, overflow or an area
/// rounding to zero prevents a spatial warning.
///
/// Grid and source failures block the comparison, including refusal to
/// reserve the outer tables or grow the findings list. Scalars, names and
/// diagnostics may allocate separately. A failed clip, integral,
/// threshold decision or finite report blocks its cell and produces geometry
/// uncertainty. Shared work denial rejects the batch under STRICT. Storage
/// scales with components, layers and findings. Time also depends on the
/// number of cells crossed by component boxes and the cost of native cuts.
pub fn local_copper_density_readiness(
    copper_layers: &[(String, PcbRegion)],
    window_size: &Scalar,
    max_density_ratio: &Scalar,
    min_area: &Scalar,
) -> Vec<Violation> {
    review_copper_layers(LOCAL, copper_layers, |findings| {
        if copper_layers.len() < 2 || try_compare(window_size, &Scalar::zero())?.is_le() {
            return Ok(());
        }
        let mut grid = DensityGrid::default();
        for (name, layer) in copper_layers {
            grid.include(name, layer, min_area)?;
        }
        // Every trimmed cell is at most as large as a full one. An
        // undecided upper bound leaves the actual cell tests in place.
        if grid.layers.len() >= 2 && !crate::scalar::le(&(window_size * window_size), min_area) {
            grid.review(window_size, max_density_ratio, min_area, findings)?;
        }
        Ok(())
    })
}

/// One positive-area component after whole-layer regularization.
struct Piece {
    /// Position in the eligible layer list, preserving input order.
    layer: usize,
    /// Native filled region, including every hole.
    region: PcbRegion,
    /// Certified extrema in min X, min Y, max X, max Y order.
    bounds: [Scalar; 4],
    /// Whole integral for a piece contained by a single window.
    area: Scalar,
    /// Proof that box overlap gives material area even for partial cuts.
    rectangle: bool,
}

/// Shared extent and eligible copper in the original layer order.
#[derive(Default)]
struct DensityGrid<'a> {
    /// Only layers contributing at least one piece have a slot.
    layers: Vec<&'a str>,
    /// Disjoint within a layer. Different layers share the same grid.
    pieces: Vec<Piece>,
    /// Union of all eligible boxes, absent before the first insertion.
    extent: Option<[Scalar; 4]>,
}

impl<'a> DensityGrid<'a> {
    /// Require all measurements needed for admission and grid alignment.
    /// Never recover missing material or bounds from the display rings.
    fn include(
        &mut self,
        name: &'a str,
        layer: &PcbRegion,
        minimum: &Scalar,
    ) -> Result<(), PcbGeometryUncertainty> {
        let start = self.pieces.len();
        for part in layer.exact_component_regions()? {
            let region = NativeProfile::Component(part).region(name);
            let area = region.try_area()?;
            if try_compare(&area, minimum)?.is_le() {
                continue;
            }
            let bounds = region
                .try_native_bounds()?
                .ok_or_else(|| failure(LOCAL, Some(name), "material component has no bounds"))?;
            if let Some(extent) = &mut self.extent {
                for (i, edge) in bounds.iter().enumerate() {
                    let order = try_compare(edge, &extent[i])?;
                    if (i < 2 && order.is_lt()) || (i >= 2 && order.is_gt()) {
                        extent[i] = edge.clone();
                    }
                }
            } else {
                self.extent = Some(bounds.clone());
            }
            reserve(&mut self.pieces, 1, "density-grid-pieces", Some(name))?;
            self.pieces.push(Piece {
                layer: self.layers.len(),
                region,
                bounds,
                area,
                rectangle: axis_aligned_rectangle(part).is_some(),
            });
        }
        if self.pieces.len() > start {
            reserve(&mut self.layers, 1, "density-grid-layers", Some(name))?;
            self.layers.push(name);
        }
        Ok(())
    }

    /// Merge one row-major sequence per piece using arbitrary-size integer
    /// indices. Floor the lower edge and exclude the ceiling of the upper
    /// edge so a tangent box contributes no neighboring cell. Skip gaps
    /// between distant pieces without allocating a board-sized array.
    fn review(
        &self,
        side: &Scalar,
        limit: &Scalar,
        minimum: &Scalar,
        findings: &mut Vec<Violation>,
    ) -> Result<(), PcbGeometryUncertainty> {
        let Some(extent) = &self.extent else {
            return Ok(());
        };
        let mut queue = BinaryHeap::new();
        // Pop a piece before inserting its successor, so the queue never
        // needs more than one position for each original span.
        let count = self.pieces.len();
        let mut spans = buffer(count, "density-grid-spans", None)?;
        queue
            .try_reserve_exact(count)
            .map_err(|e| reservation_failure("density-grid-queue", None, count, e))?;
        for (index, piece) in self.pieces.iter().enumerate() {
            let span = |axis: usize| {
                let position =
                    |edge: usize| try_divide(&(&piece.bounds[edge] - &extent[axis]), side);
                let error = |error| failure("density-grid", Some(self.layers[piece.layer]), error);
                let first = position(axis)?.floor_certified().map_err(error)?;
                let end = position(axis + 2)?.ceil_certified().map_err(error)?;
                Ok::<_, PcbGeometryUncertainty>((first, end))
            };
            let (x, right) = span(0)?;
            let (y, top) = span(1)?;
            let whole = &x + 1 == right && &y + 1 == top;
            queue.push(Reverse((y, x.clone(), index)));
            spans.push((x, right, top, whole));
        }

        let mut totals = buffer(self.layers.len(), "density-grid-totals", None)?;
        totals.resize_with(self.layers.len(), Scalar::zero);
        let mut candidates = Vec::new();
        while let Some(Reverse((row, column, _))) = queue.peek().cloned() {
            candidates.clear();
            while queue
                .peek()
                .is_some_and(|Reverse((y, x, _))| y == &row && x == &column)
            {
                let Reverse((y, x, index)) = queue.pop().expect("peeked candidate");
                let (left, right, top, whole) = &spans[index];
                reserve(&mut candidates, 1, "density-grid-candidates", None)?;
                candidates.push((&self.pieces[index], *whole));
                if &x + 1 < *right {
                    queue.push(Reverse((y, x + 1, index)));
                } else if &y + 1 < *top {
                    queue.push(Reverse((y + 1, left.clone(), index)));
                }
            }
            let x = &extent[0] + side * Scalar::integer(column.clone());
            let y = &extent[1] + side * Scalar::integer(row.clone());
            let cap = |edge: Scalar, end: &Scalar| {
                Ok::<_, PcbGeometryUncertainty>(if try_compare(&edge, end)?.is_gt() {
                    end.clone()
                } else {
                    edge
                })
            };
            let right = cap(&x + side, &extent[2])?;
            let top = cap(&y + side, &extent[3])?;
            let area = (&right - &x) * (&top - &y);
            if try_compare(&area, minimum)?.is_le() {
                continue;
            }
            let bounds = [x, y, right, top];
            let finding = match self.window(&candidates, &bounds, &area, limit, &mut totals) {
                Ok(Some(warning)) => warning,
                Ok(None) => continue,
                Err(error) => {
                    error.with_subjects(vec![subject("density-window", format!("{column},{row}"))])
                }
            };
            reserve(findings, 1, "density-grid-findings", None)?;
            findings.push(finding);
        }
        Ok(())
    }

    /// Reset every layer total even after a failed clip in the preceding
    /// cell. Add disjoint contributions in input order. Construct the clipping
    /// rectangle once, lazily, only if a native Boolean is required.
    fn window(
        &self,
        candidates: &[(&Piece, bool)],
        bounds: &[Scalar; 4],
        area: &Scalar,
        limit: &Scalar,
        totals: &mut [Scalar],
    ) -> Result<Option<Violation>, Box<Violation>> {
        let error = |error| {
            Box::new(geometry_uncertainty_violation(
                LOCAL,
                self.layers.iter().map(|s| (*s).to_owned()).collect(),
                error,
            ))
        };
        let mut window = None;
        totals.fill(Scalar::zero());
        for &(piece, whole) in candidates {
            let contribution = if whole {
                piece.area.clone()
            } else if piece.rectangle {
                overlap_area_upper_bound(bounds, &piece.bounds).map_err(error)?
            } else {
                let clip = match &window {
                    Some(region) => region,
                    None => {
                        let size = [&bounds[2] - &bounds[0], &bounds[3] - &bounds[1]];
                        let native =
                            rectangle_region(&bounds_center(bounds), &size, &Scalar::zero())
                                .map_err(error)?;
                        window.insert(PcbRegion::new(native, None))
                    }
                };
                intersection_for_check(
                    &piece.region,
                    clip,
                    LOCAL,
                    vec![self.layers[piece.layer].into()],
                )?
                .try_area()
                .map_err(error)?
            };
            totals[piece.layer] += contribution;
        }
        self.imbalance(totals, bounds, area, limit).map_err(error)
    }

    /// Compare areas before division. A half-window gap requires
    /// at least half a window of dense fill. Divide only for finite diagnostics.
    fn imbalance(
        &self,
        totals: &[Scalar],
        bounds: &[Scalar; 4],
        area: &Scalar,
        limit: &Scalar,
    ) -> Result<Option<Violation>, PcbGeometryUncertainty> {
        let (mut low, mut high) = (0, 0);
        for (index, value) in totals.iter().enumerate().skip(1) {
            if try_compare(value, &totals[low])?.is_lt() {
                low = index;
            }
            if try_compare(value, &totals[high])?.is_ge() {
                high = index;
            }
        }
        let sparse = &totals[low];
        let dense = &totals[high];
        if try_compare(&(dense - sparse), &half(area))?.is_lt() {
            return Ok(None);
        }
        let ratio = if try_compare(sparse, &Scalar::zero())?.is_eq() {
            "unbounded".to_owned()
        } else {
            if try_compare(dense, &(limit * sparse))?.is_le() {
                return Ok(None);
            }
            format!(
                "{:#.3}",
                try_divide(dense, sparse)?.diagnostic_decimal(-256)
            )
        };
        let sparse_layer = self.layers[low];
        let dense_layer = self.layers[high];
        let center = report_point(&bounds_center(bounds))?;
        Ok(Some(Violation::new(
            LOCAL,
            Severity::Warning,
            vec![sparse_layer.to_owned(), dense_layer.to_owned()],
            None,
            vec![window_shape(bounds)?],
            vec![center],
            Some(format!(
                "local copper density imbalance ratio {ratio} exceeds maximum {maximum:#.3}; sparse layer {sparse_layer} density {sparse_density:#.3}, dense layer {dense_layer} density {dense_density:#.3}",
                maximum = limit.diagnostic_decimal(-256),
                sparse_density = try_divide(sparse, area)?.diagnostic_decimal(-256),
                dense_density = try_divide(dense, area)?.diagnostic_decimal(-256),
            )),
        )))
    }
}

/// Project each edge once. Subtract and multiply those finite dyadics
/// exactly so a wide, thin rectangle can survive even when its width
/// alone would overflow. Only a positive finite area can mark a cell.
fn window_shape(bounds: &[Scalar; 4]) -> Result<ViolationPolygon, PcbGeometryUncertainty> {
    let operation = "density-window-report";
    let [x, y] = report_point(&[bounds[0].clone(), bounds[1].clone()])?;
    let [right, top] = report_point(&[bounds[2].clone(), bounds[3].clone()])?;
    let width = exact_real(right) - exact_real(x);
    let height = exact_real(top) - exact_real(y);
    let area = round_drawing_area(&(width * height), operation, None)?;
    if area <= 0. {
        return Err(failure(
            operation,
            None,
            "window has no positive finite display area",
        ));
    }
    Ok(ViolationPolygon {
        area,
        exterior: vec![[x, y], [right, y], [right, top], [x, top], [x, y]],
        holes: Vec::new(),
    })
}

/// A cancelled grid must stop even on cells with only rectangular
/// contributions, where no native intersection will poll the token.
#[test]
fn cancelled_grid_does_not_finish_its_candidate_walk() {
    use super::coverage_regressions::strip;
    use hypersolve::work_budget::{CancellationToken, WorkBudget, with_cancellable_budget};

    let mut grid = DensityGrid::default();
    let minimum = Scalar::zero();
    grid.include("A", &strip(0., 1.), &minimum).unwrap();
    grid.include("B", &strip(0., 4.), &minimum).unwrap();
    let token = CancellationToken::new();
    let run = |rows: &mut Vec<_>| grid.review(&1.into(), &3.into(), &minimum, rows);
    let mut rows = Vec::new();
    let cancelled = with_cancellable_budget(WorkBudget::UNLIMITED, &token, || {
        token.cancel();
        let failure = run(&mut rows).unwrap_err();
        assert!(failure.detail.contains("Cancellation"));
    });
    assert!(cancelled.result.is_err());
    assert!(rows.is_empty());
    run(&mut rows).unwrap();
    assert_eq!(rows.len(), 8);
    assert!(rows.iter().all(|row| row.check() == LOCAL));
}

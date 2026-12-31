//! Dimension annotations drawn on a blueprint view.
//!
//! A dimension is a drawing entity: two extension lines, one dimension line,
//! and an optional Hershey label. The measured length stays a `Real`. The
//! glyphs are a picture of that length and are not read back as geometry.
//! With `hershey-text`, the label uses a finite lossy binary64 display value;
//! without it, annotations contain only projected line segments. Drawing entities
//! do not establish visibility or certify the measured object's geometry.

use crate::GeometryContext;
use crate::context::GeometryDecisions;
use crate::errors::ValidationError;
use hyperlattice::{Point2, Point3, Real, Vector3};
use hyperreal::RealSign;

use super::blueprint::{
    BlueprintEdge, BlueprintEdgeStyle, BlueprintOcclusionStatus, BlueprintView, edge,
    project_point,
};

/// Measured segment plus the offset of its dimension line.
/// Constructors derive the Euclidean length; public fields permit inconsistent
/// authored values, and [`annotate`] does not revalidate that relation.
#[derive(Clone, Debug, PartialEq)]
pub struct Dimension {
    /// First measured point.
    pub start: Point3,
    /// Second measured point.
    pub end: Point3,
    /// Offset from the measured segment to the dimension line; need not be perpendicular.
    pub offset: Vector3,
    /// Exact distance from `start` to `end` when produced by the constructors.
    /// Annotation labels use this stored value rather than recomputing the distance.
    pub length: Real,
}

/// Dimension between two points.
///
/// Checks displacement components in XYZ order under the strict policy.
/// Coincident endpoints give [`ValidationError::ZeroParameter`]. Missing
/// sign evidence, unavailable predicate storage and scalar failures retain
/// their own errors. A single nonzero component supplies its absolute value.
/// Otherwise the length is `sqrt(d·d)`. The drawing offset is stored unchanged.
pub fn dimension(
    start: Point3,
    end: Point3,
    offset: Vector3,
) -> Result<Dimension, ValidationError> {
    let length = measured_length(&(&end - &start))?;
    Ok(Dimension {
        start,
        end,
        offset,
        length,
    })
}

/// Dimension parallel to X, of positive `length`, starting at `start`.
/// A proved zero or negative length gives [`ValidationError::NonPositiveParameter`].
/// Strict sign failures and errors measuring the resulting [`dimension`] propagate.
pub fn dimension_x(
    start: Point3,
    length: Real,
    offset: Vector3,
) -> Result<Dimension, ValidationError> {
    axis_dimension(start, length, offset, 0)
}

/// Dimension parallel to Y, of positive `length`, starting at `start`.
/// A proved zero or negative length gives [`ValidationError::NonPositiveParameter`].
/// Strict sign failures and errors measuring the resulting [`dimension`] propagate.
pub fn dimension_y(
    start: Point3,
    length: Real,
    offset: Vector3,
) -> Result<Dimension, ValidationError> {
    axis_dimension(start, length, offset, 1)
}

/// Dimension parallel to Z, of positive `length`, starting at `start`.
/// A proved zero or negative length gives [`ValidationError::NonPositiveParameter`].
/// Strict sign failures and errors measuring the resulting [`dimension`] propagate.
pub fn dimension_z(
    start: Point3,
    length: Real,
    offset: Vector3,
) -> Result<Dimension, ValidationError> {
    axis_dimension(start, length, offset, 2)
}

/// Appends the two extension strokes, the displaced measurement line and
/// optional Hershey label in that order, omitting each collapsed projection.
///
/// Orthographic projection is linear. Both extensions have the same projected
/// offset, and translation preserves the measurement direction. One differing
/// coordinate proves a stroke is visible in projection. If strict predicates
/// cannot decide collapse, annotation fails before any stroke is appended.
///
/// With `hershey-text`, only a noncollapsed measurement needs a finite lossy
/// display length. The stored length is trusted. Without the feature, no
/// label is attempted. Drawing strokes establish no occlusion or fidelity claim.
/// Scalar, predicate, text and checked capacity errors leave the view intact.
/// String allocation and scalar work have no global resource bound here.
pub fn annotate(
    view: &mut BlueprintView,
    dimension: &Dimension,
    handle: &str,
) -> Result<(), ValidationError> {
    let (start, _) = project_point(&dimension.start, view.projection);
    let (end, _) = project_point(&dimension.end, view.projection);
    let (offset, _) = project_point(&Point3::from(dimension.offset.clone()), view.projection);
    let decisions = GeometryDecisions::new(GeometryContext::STRICT);
    let collapsed = |a: &Point2, b: &Point2, predicate| {
        decisions.decide(
            hyperlimit::point2_equal(a, b, decisions.predicate_policy()),
            predicate,
        )
    };
    let extensions = !collapsed(&offset, &Point2::origin(), "dimension extension projection")?;
    let line = !collapsed(&start, &end, "dimension line projection")?;
    let offset = offset.into_vector();
    #[cfg(feature = "hershey-text")]
    let labels = if line {
        label_edges(&start, &end, &offset, &dimension.length, handle, &decisions)?
    } else {
        Vec::new()
    };
    #[cfg(not(feature = "hershey-text"))]
    let labels = Vec::<BlueprintEdge>::new();
    let additional = labels
        .len()
        .checked_add(2 * usize::from(extensions) + usize::from(line))
        .ok_or(ValidationError::CapacityOverflow)?;
    crate::solid::reserve_additional(&mut view.edges, additional)?;
    let mut stroke = |a, b| {
        view.edges.push(edge(
            handle,
            a,
            b,
            BlueprintEdgeStyle::Dimension,
            BlueprintOcclusionStatus::DrawingEntity,
            "dimension",
        ));
    };
    let offset_start = start.clone() + &offset;
    let offset_end = end.clone() + &offset;
    if extensions {
        stroke(&start, &offset_start);
        stroke(&end, &offset_end);
    }
    if line {
        stroke(&offset_start, &offset_end);
    }
    view.edges.extend(labels);
    Ok(())
}

/// Admits a strictly positive length, adds it to coordinate `axis`, and measures
/// the resulting segment. Internal callers must supply an axis in `0..3`;
/// an out-of-range axis panics after successful sign admission.
fn axis_dimension(
    start: Point3,
    length: Real,
    offset: Vector3,
    axis: usize,
) -> Result<Dimension, ValidationError> {
    let decisions = GeometryDecisions::new(GeometryContext::STRICT);
    if decisions.sign(&length, "dimension length")? != RealSign::Positive {
        return Err(ValidationError::NonPositiveParameter {
            name: "dimension length",
        });
    }
    let mut coordinates = [start.x.clone(), start.y.clone(), start.z.clone()];
    coordinates[axis] = coordinates[axis].clone() + length;
    let end = Point3::new(
        coordinates[0].clone(),
        coordinates[1].clone(),
        coordinates[2].clone(),
    );
    dimension(start, end, offset)
}

/// Check all component signs in order, retaining only the first nonzero
/// lane and whether another exists. A single lane avoids the square root.
/// A second lane still requires checking any remaining sign before arithmetic.
fn measured_length(delta: &Vector3) -> Result<Real, ValidationError> {
    let decisions = GeometryDecisions::new(GeometryContext::STRICT);
    let mut first = None;
    let mut multiple = false;
    for component in &delta.0 {
        if decisions.sign(component, "dimension displacement")? != RealSign::Zero {
            if first.is_some() {
                multiple = true;
            } else {
                first = Some(component);
            }
        }
    }
    let first = first.ok_or(ValidationError::ZeroParameter {
        name: "dimension displacement",
    })?;
    if multiple {
        Ok(delta.dot(delta).sqrt()?)
    } else {
        Ok(first.abs())
    }
}

#[cfg(feature = "hershey-text")]
/// Places unit FUTURAL strokes two units left of a noncollapsed measurement.
/// Normalize the unshifted direction so the common offset never enters a
/// denominator. Center the glyph bounds on the translated midpoint before
/// adding the gap. Empty text has no strokes. Display, font, scalar, strict
/// comparison and checked vector reservation errors propagate to the caller.
fn label_edges(
    start: &Point2,
    end: &Point2,
    offset: &hyperlattice::Vector2,
    length: &Real,
    handle: &str,
    decisions: &GeometryDecisions,
) -> Result<Vec<BlueprintEdge>, ValidationError> {
    let text = length_label(length)?;
    let dx = &end.x - &start.x;
    let dy = &end.y - &start.y;
    let span = (&dx * &dx + &dy * &dy).sqrt()?;
    let dir_x = (&dx / &span)?;
    let dir_y = (&dy / &span)?;
    let perp_x = Real::zero() - &dir_y;
    let two = Real::from(2);
    let mid =
        Point2::new(((&start.x + &end.x) / &two)?, ((&start.y + &end.y) / &two)?) + offset;
    let strings = decisions.consume_geometry(crate::curve::hershey_strings(
        &text,
        &crate::curve::hershey::fonts::FUTURAL,
        Real::one(),
        GeometryContext::new(decisions.predicate_policy()),
    )?);
    let segments = strings.iter().flat_map(|string| string.segments());
    let samples = segments
        .clone()
        .flat_map(|segment| [segment.start(), segment.end()]);
    let Some(center) = glyph_center(samples, decisions)? else {
        return Ok(Vec::new());
    };
    let place = |point: &hypercurve::Point2| {
        let x = point.x() - &center.x;
        let y = point.y() - &center.y + &two;
        Point2::new(
            &mid.x + &dir_x * &x + &perp_x * &y,
            &mid.y + &dir_y * &x + &dir_x * &y,
        )
    };
    let mut edges = Vec::new();
    for segment in segments {
        crate::solid::reserve_additional(&mut edges, 1)?;
        edges.push(edge(
            handle,
            &place(segment.start()),
            &place(segment.end()),
            BlueprintEdgeStyle::Dimension,
            BlueprintOcclusionStatus::DrawingEntity,
            "dimension label",
        ));
    }
    Ok(edges)
}

#[cfg(feature = "hershey-text")]
/// Finds the center of the endpoint bounding box without copying the samples.
/// Only an empty iterator has no center. Unresolved comparisons, predicate
/// storage failures and scalar division errors remain distinct from absence.
fn glyph_center<'a>(
    mut samples: impl Iterator<Item = &'a hypercurve::Point2>,
    decisions: &GeometryDecisions,
) -> Result<Option<Point2>, ValidationError> {
    let Some(first) = samples.next() else {
        return Ok(None);
    };
    let (mut min_x, mut max_x) = (first.x(), first.x());
    let (mut min_y, mut max_y) = (first.y(), first.y());
    let compare = |a, b| {
        decisions.decide(
            hyperlimit::compare_reals(a, b, decisions.predicate_policy()),
            "dimension glyph bounds",
        )
    };
    for sample in samples {
        let (x, y) = (sample.x(), sample.y());
        if compare(x, min_x)?.is_lt() {
            min_x = x;
        }
        if compare(x, max_x)?.is_gt() {
            max_x = x;
        }
        if compare(y, min_y)?.is_lt() {
            min_y = y;
        }
        if compare(y, max_y)?.is_gt() {
            max_y = y;
        }
    }
    let two = Real::from(2);
    Ok(Some(Point2::new(
        ((min_x + max_x) / &two)?,
        ((min_y + max_y) / &two)?,
    )))
}

#[cfg(feature = "hershey-text")]
/// Formats a finite lossy binary64 length for display, without changing its exact source.
/// Integral values of magnitude below `1e15` use integer formatting; other finite
/// values use the float display format. Unavailable/nonfinite projections return
/// an unsupported-primitive error. No rounding-error bound or positivity check is added.
fn length_label(length: &Real) -> Result<String, ValidationError> {
    let unavailable = || ValidationError::UnsupportedPrimitive {
        reason: "dimension length has no finite binary64 display label",
    };
    let value = length
        .to_f64_lossy()
        .filter(|value| value.is_finite())
        .ok_or_else(unavailable)?;
    if value.fract() == 0.0 && value.abs() < 1.0e15 {
        Ok(format!("{}", value as i64))
    } else {
        Ok(format!("{value}"))
    }
}

#[cfg(test)]
/// Witnesses for native lengths, projected annotations, optional glyphs and error atomicity.
mod tests {
    use super::*;
    use crate::parts::blueprint::{BlueprintEdgeStyle, BlueprintProjection, BlueprintView};
    use crate::parts::scalar::real_eq;

    /// Creates an empty assembled front view for annotation assertions.
    fn view() -> BlueprintView {
        BlueprintView {
            projection: BlueprintProjection::Front,
            exploded: false,
            edges: Vec::new(),
        }
    }

    /// Constructs an exact integer displacement along Y.
    fn offset_y(y: i64) -> Vector3 {
        Vector3::new([Real::zero(), Real::from(y), Real::zero()])
    }

    #[test]
    /// Checks a 12-unit length, dimension styles and an offset horizontal edge;
    /// does not compare every glyph/extension endpoint or full serialization.
    fn dimension_x_keeps_the_exact_length() {
        let annotation =
            dimension_x(Point3::origin(), Real::from(12), offset_y(-4)).expect("length");
        assert_eq!(real_eq(&annotation.length, &Real::from(12)), Some(true));
        let mut drawing = view();
        annotate(&mut drawing, &annotation, "block").unwrap();
        assert!(drawing.edges.len() >= 3);
        assert!(
            drawing
                .edges
                .iter()
                .all(|edge| edge.style == BlueprintEdgeStyle::Dimension)
        );
        assert!(drawing.edges.iter().any(|edge| {
            real_eq(&edge.start.y, &Real::from(-4)) == Some(true)
                && real_eq(&edge.end.y, &Real::from(-4)) == Some(true)
        }));
    }

    #[test]
    /// Rejects zero X length, negative Y length and coincident measured endpoints.
    fn zero_and_negative_lengths_are_rejected() {
        let nonpositive = Err(ValidationError::NonPositiveParameter {
            name: "dimension length",
        });
        assert_eq!(
            dimension_x(Point3::origin(), Real::zero(), offset_y(1)),
            nonpositive
        );
        assert_eq!(
            dimension_y(Point3::origin(), Real::from(-2), offset_y(1)),
            nonpositive
        );
        assert_eq!(
            dimension(Point3::origin(), Point3::origin(), offset_y(1)),
            Err(ValidationError::ZeroParameter {
                name: "dimension displacement"
            })
        );
    }

    #[cfg(feature = "hershey-text")]
    #[test]
    /// Checks that a right-view Z dimension adds edges carrying the label note.
    fn label_adds_hershey_strokes() {
        let annotation = dimension_z(
            Point3::origin(),
            Real::from(8),
            Vector3::new([Real::from(3), Real::zero(), Real::zero()]),
        )
        .expect("length");
        let mut drawing = view();
        drawing.projection = BlueprintProjection::Right;
        annotate(&mut drawing, &annotation, "height").unwrap();
        assert!(drawing.edges.len() > 3);
        assert!(drawing.edges.iter().any(|edge| {
            edge.evidence
                .notes
                .iter()
                .any(|note| note == "dimension label")
        }));
    }

    #[cfg(feature = "hershey-text")]
    #[test]
    /// Checks that an exact `2^2048` length's unavailable display label returns an
    /// unsupported error and preserves the previously annotated edge list exactly.
    fn failed_label_leaves_existing_drawing_unchanged() {
        let mut drawing = view();
        let annotation = dimension_x(Point3::origin(), Real::from(12), offset_y(-4)).unwrap();
        annotate(&mut drawing, &annotation, "existing").unwrap();
        let before = drawing.edges.clone();
        let annotation = dimension_x(
            Point3::origin(),
            Real::from(2).powi_i64(2048).unwrap(),
            offset_y(-4),
        )
        .unwrap();
        let error = annotate(&mut drawing, &annotation, "failed").unwrap_err();
        assert_eq!(error.kind(), crate::errors::ValidationErrorKind::Unsupported);
        assert_eq!(drawing.edges, before);
    }
    /// Depth-only displacements collapse independently in each orthographic view.
    #[test]
    fn projected_axes_select_the_drawing_coordinates() {
        let start = Point3::new(2.into(), 3.into(), 5.into());
        let end = Point3::new(7.into(), 11.into(), 13.into());
        for (projection, offset, [x1, y1, x2, y2]) in [
            (BlueprintProjection::Front, Vector3::z(), [2, 3, 7, 11]),
            (BlueprintProjection::Top, Vector3::y(), [2, 5, 7, 13]),
            (BlueprintProjection::Right, Vector3::x(), [3, 5, 11, 13]),
        ] {
            let mut drawing = view();
            drawing.projection = projection;
            let measure = dimension(start.clone(), end.clone(), offset).unwrap();
            annotate(&mut drawing, &measure, "axis").unwrap();
            let line = &drawing.edges[0];
            assert_eq!(line.start, Point2::new(x1.into(), y1.into()));
            assert_eq!(line.end, Point2::new(x2.into(), y2.into()));
            assert_eq!(line.evidence.notes, ["dimension"]);
            assert!(
                drawing.edges[1..]
                    .iter()
                    .all(|edge| edge.evidence.notes == ["dimension label"])
            );
        }
    }

    /// A missing glyph, asymmetric extrema and an unproved tie are distinct.
    #[cfg(feature = "hershey-text")]
    #[test]
    fn glyph_bounds_require_decided_extrema() {
        let decisions = GeometryDecisions::new(GeometryContext::STRICT);
        assert_eq!(glyph_center(std::iter::empty(), &decisions), Ok(None));
        let points = [
            hypercurve::Point2::new(Real::zero(), Real::zero()),
            hypercurve::Point2::new((-4).into(), 6.into()),
            hypercurve::Point2::new(2.into(), (-2).into()),
        ];
        assert_eq!(
            glyph_center(points.iter(), &decisions),
            Ok(Some(Point2::new((-1).into(), 2.into())))
        );
        // The double-angle identity vanishes outside the admitted normal form.
        let zero = (Real::from(2) * Real::e()).sin()
            - Real::from(2) * Real::e().sin() * Real::e().cos();
        let tie = hypercurve::Point2::new(Real::zero(), zero);
        assert_eq!(
            glyph_center([&points[0], &tie].into_iter(), &decisions),
            Err(ValidationError::PredicateUndecided {
                predicate: "dimension glyph bounds",
                policy: hyperlimit::PredicatePolicy::STRICT,
                refinement: Some(hyperlimit::PredicateRefinement {
                    needed: hyperlimit::RefinementNeed::RealRefinement,
                    stage: hyperlimit::Escalation::Undecided
                }),
            })
        );
    }
}

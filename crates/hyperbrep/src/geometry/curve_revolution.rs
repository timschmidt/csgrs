//! Rational curve contacts and radial subdivision of planar revolutions.
//!
//! A point lies on the full revolution of a profile about an axis exactly when
//! its squared axis distance and axial height equal those of some profile
//! point. The quotient map `p -> (rho^2, z)` sends a positive-weight rational
//! span of degree `n` to a positive-weight rational planar span of degree `2n`
//! in the same parameter: with `D = X - W o`, its homogeneous coordinates are
//! `(|D|^2 - (a·D)^2, (a·D) W, W^2)`. Each isolated contact or closed overlap
//! between quotient spans maps back to the spatial curve's parameter chart.
//! A blocked span pair prevents publication of the assembled contact set.
//! For a profile of constant height, the same quotient locates the turns
//! in squared radius that separate the planar sweep into regular sheets.

use super::curve_extrusion::classify_one_sided;
use super::curve_plane::{assemble, classify_derivative};
use super::*;
use hypercurve::{CurveIntersectionPairBlockerKind2, CurveParameterSet2, CurvePointLocations2};

/// One positive-weight rational Bézier span and its map into the curve chart.
struct Span {
    /// Weighted spatial numerator coordinates and denominator in Bernstein form.
    controls: Vec<HomogeneousPoint3>,
    /// Parameter of the first control endpoint in the authored curve chart.
    start: Real,
    /// Width of the authored interval corresponding to this unit span.
    length: Real,
}

impl Span {
    /// Use the identity parameter map for a native line or rational Bézier.
    fn unit(controls: Vec<HomogeneousPoint3>) -> Self {
        Self {
            controls,
            start: Real::zero(),
            length: Real::one(),
        }
    }

    /// Lift a local contact using the exact affine map into the authored chart.
    fn global(&self, local: Parameter) -> GeometryResult<Parameter> {
        local.affine_image(&self.length, &self.start)
    }
}

/// Native rational spans of a line, rational Bézier or NURBS curve, or `None`
/// for families without an exact rational span decomposition here.
fn spans(curve: &Curve3) -> GeometryResult<Option<Vec<Span>>> {
    Ok(Some(match &curve.data.geometry {
        CurveGeometry3::Line(line) => vec![Span::unit(vec![
            HomogeneousPoint3::from_affine(&line.start, &Real::one()),
            HomogeneousPoint3::from_affine(&line.end, &Real::one()),
        ])],
        CurveGeometry3::RationalBezier(bezier) => {
            vec![Span::unit(bezier.homogeneous_controls().to_vec())]
        }
        CurveGeometry3::Nurbs(nurbs) => {
            let mut spans = Vec::new();
            for (segment, domain) in decompose_nurbs_into_bezier_segments(nurbs)? {
                let CurveGeometry3::RationalBezier(bezier) = &segment.data.geometry else {
                    unreachable!("NURBS decomposition produces rational Bézier segments");
                };
                spans.push(Span {
                    controls: bezier.homogeneous_controls().to_vec(),
                    start: domain.start().clone(),
                    length: domain.end() - domain.start(),
                });
            }
            spans
        }
        CurveGeometry3::AffineImage(_)
        | CurveGeometry3::Rotation(_)
        | CurveGeometry3::Translation(_)
        | CurveGeometry3::TensorImage(_)
        | CurveGeometry3::PlanarImage(_)
        | CurveGeometry3::CircleArc(_)
        | CurveGeometry3::EllipseArc(_) => return Ok(None),
    }))
}

/// Exact quotient image of one span.
enum Image {
    /// The span lies on one latitude circle (or one axis point).
    Point(
        /// The common squared radius and axial height for every span parameter.
        CurvePoint2,
    ),
    /// A varying radius-squared or height, parameterized by the original span.
    Curve(
        /// Rational Bézier image whose local parameters lift via the span map.
        Curve2,
    ),
}

/// Form the three homogeneous quotient polynomials by Bernstein products about
/// the authored unit axis. Certify a constant image by comparing every
/// dehomogenized control, propagating arithmetic and comparison failures.
fn image(controls: &[HomogeneousPoint3], surface: &RevolutionSurface) -> GeometryResult<Image> {
    let origin = &surface.axis_origin;
    let axis = &surface.axis;
    let weight = controls
        .iter()
        .map(|point| point.w.clone())
        .collect::<Vec<_>>();
    let displacement = [
        controls
            .iter()
            .map(|point| &point.x - &origin.x * &point.w)
            .collect::<Vec<_>>(),
        controls
            .iter()
            .map(|point| &point.y - &origin.y * &point.w)
            .collect::<Vec<_>>(),
        controls
            .iter()
            .map(|point| &point.z - &origin.z * &point.w)
            .collect::<Vec<_>>(),
    ];
    let axial = (0..controls.len())
        .map(|i| {
            &axis[0] * &displacement[0][i]
                + &axis[1] * &displacement[1][i]
                + &axis[2] * &displacement[2][i]
        })
        .collect::<Vec<_>>();
    let mut radial_squared = bernstein_product(&displacement[0], &displacement[0])?;
    for coordinate in &displacement[1..] {
        for (total, term) in radial_squared
            .iter_mut()
            .zip(bernstein_product(coordinate, coordinate)?)
        {
            *total += term;
        }
    }
    // The axis is a unit vector, so |D|^2 - (a·D)^2 is the squared distance.
    for (total, term) in radial_squared
        .iter_mut()
        .zip(bernstein_product(&axial, &axial)?)
    {
        *total -= term;
    }
    let height = bernstein_product(&axial, &weight)?;
    let weight = bernstein_product(&weight, &weight)?;
    // Positive native weights give positive Bernstein coefficients of W^2.
    let mut points = Vec::with_capacity(weight.len());
    for ((x, y), w) in radial_squared.iter().zip(&height).zip(&weight) {
        points.push(CurvePoint2::new(
            (x / w).map_err(GeometryError::Numeric)?,
            (y / w).map_err(GeometryError::Numeric)?,
        ));
    }
    let first = points[0].clone();
    let mut collapsed = true;
    for point in &points[1..] {
        if decided_order(compare_reals(
            point.x(),
            first.x(),
            crate::STRICT_PREDICATES,
        ))? != Ordering::Equal
            || decided_order(compare_reals(
                point.y(),
                first.y(),
                crate::STRICT_PREDICATES,
            ))? != Ordering::Equal
        {
            collapsed = false;
            break;
        }
    }
    Ok(if collapsed {
        Image::Point(first)
    } else {
        Image::Curve(Curve2::from(RationalBezier2::try_new(points, weight)?))
    })
}

/// Recover a scalar cut for a selected stationary parameter of squared
/// radius N/D. For instance, on a ray with radius P/W the derivative
/// numerator contains P and W as well as the actual turn equation.
/// Exact common factors with N and D can expose a quadratic even for
/// a high-degree selection. Accept only a proved match to the original
/// root, including at a possible axis contact. A missing match leaves
/// the parameter unrepresentable. Solver exhaustion propagates.
fn recover_radial_turn(
    radial: &RationalBezier2,
    root: hypercurve::BezierAlgebraicParameter2,
) -> GeometryResult<Real> {
    use hypersolve::curve_resultant::{
        divide_univariate_polynomial_exact, greatest_common_divisor_univariate_polynomials_exact,
    };
    use hypersolve::curve_substitution::bernstein_scalar_power_basis;

    if let Some(receipt) = hypersolve::work_budget::exhaustion() {
        return Err(GeometryError::WorkBudget(receipt));
    }
    let mut candidates = Vec::new();
    let mut residual = root.polynomial().coefficients().to_vec();
    if residual.len() > 3 {
        let numerator: Vec<_> = radial
            .homogeneous_controls()
            .iter()
            .map(|p| p.x().clone())
            .collect();
        for (factor, axis) in [(radial.weights(), false), (numerator.as_slice(), true)] {
            let polynomial = bernstein_scalar_power_basis(factor);
            let Some(gcd) =
                greatest_common_divisor_univariate_polynomials_exact(&residual, &polynomial)
            else {
                break;
            };
            if gcd.len() > 1 {
                let Some(quotient) = divide_univariate_polynomial_exact(&residual, &gcd) else {
                    break;
                };
                // A zero of the numerator can be an axis crossing.
                // Denominator zeros are outside the positive-weight chart.
                if axis && gcd.len() <= 3 {
                    candidates.extend(tensor_image::exact_root_candidates(gcd)?);
                }
                residual = quotient;
            }
            if residual.len() <= 3 {
                break;
            }
        }
    }
    if let Some(receipt) = hypersolve::work_budget::exhaustion() {
        return Err(GeometryError::WorkBudget(receipt));
    }
    if residual.len() <= 3 {
        candidates.extend(tensor_image::exact_root_candidates(residual)?);
    }
    let selected = Parameter::from_bezier(hypercurve::BezierParameter2::Algebraic(root));
    tensor_image::first_proved_equal(candidates, |value| {
        selected.compare(&Parameter::from_real(value.clone()))
    })?
    .ok_or(GeometryError::UnrepresentableParameter)
}

/// Profile levels to add to the chart before projecting monotone sheets.
pub(crate) struct PlanarRevolutionCuts {
    /// Retained span starts and stationary parameters in the native profile chart.
    pub(crate) parameters: Vec<Real>,
    /// A selected turn required a separate scalar proof. Its projected
    /// meridians may need segment images to resolve coincident sheets.
    pub(crate) recovered_turn: bool,
}

impl Surface {
    /// For a revolution contained in a plane normal to its axis, partition
    /// the profile into pieces of strictly monotone radius. A constant
    /// radius produces only a circle and cannot certify a filled face.
    /// Preserve the authored chart across spline knots. Missing represented
    /// cuts inside the trim and unsupported families prevent boundary
    /// reconstruction. Discard excluded roots before asking for a scalar.
    pub(crate) fn planar_revolution_cuts(
        &self,
        range: &ParameterRange,
    ) -> GeometryResult<Option<PlanarRevolutionCuts>> {
        let SurfaceGeometry::Revolution(surface) = &self.data.geometry else {
            return Ok(None);
        };
        let curve = &surface.profile;
        let mut cuts = Vec::new();
        let mut recovered_turn = false;
        match &curve.data.geometry {
            CurveGeometry3::Line(line) => {
                let direction = &line.end - &line.start;
                let offset = &surface.axis_origin - &line.start;
                let foot = (direction.dot(&offset) / direction.norm_squared())?;
                if range.contains_real(&foot)? {
                    cuts.push(foot);
                }
            }
            CurveGeometry3::CircleArc(arc) => {
                // Differentiating |center + r(x cos t + y sin t) − origin|²
                // leaves a scalar sine and cosine equation. The axial
                // coordinate is constant throughout this section.
                let delta = &arc.center - &surface.axis_origin;
                match intersect_ellipse_arc_scalar_equation(
                    curve,
                    arc,
                    delta.dot(&arc.y),
                    -delta.dot(&arc.x),
                    Real::zero(),
                )? {
                    CurveSurfaceIntersection::Points(points) => {
                        for p in points {
                            if !range.contains(&p.parameter)? {
                                continue;
                            }
                            cuts.push(
                                p.parameter
                                    .try_real()
                                    .ok_or(GeometryError::UnrepresentableParameter)?
                                    .clone(),
                            );
                        }
                    }
                    CurveSurfaceIntersection::None => {}
                    _ => return Ok(None),
                }
            }
            _ => {
                let Some(spans) = spans(curve)? else {
                    return Ok(None);
                };
                for span in spans {
                    if Parameter::from_real(&span.start + &span.length).compare(range.start())?
                        != Ordering::Greater
                        || Parameter::from_real(span.start.clone()).compare(range.end())?
                            != Ordering::Less
                    {
                        continue;
                    }
                    if range.contains_real(&span.start)? {
                        cuts.push(span.start.clone());
                    }
                    let Image::Curve(quotient) = image(&span.controls, surface)? else {
                        return Ok(None);
                    };
                    let Some(CurveGeometry2::RationalBezier(radial)) = quotient.geometry() else {
                        return Ok(None);
                    };
                    for cut in radial.axis_monotone_parameters(hypercurve::Axis2::X)? {
                        if !range.contains(&span.global(Parameter::from_bezier(cut.clone()))?)? {
                            continue;
                        }
                        let local = match cut {
                            hypercurve::BezierParameter2::Exact(value) => value,
                            hypercurve::BezierParameter2::Algebraic(root) => {
                                if let Some(value) = root.represented_exact_point()? {
                                    value
                                } else {
                                    recovered_turn = true;
                                    recover_radial_turn(radial, root)?
                                }
                            }
                        };
                        cuts.push(&span.start + &span.length * local);
                    }
                }
            }
        }
        Ok(Some(PlanarRevolutionCuts {
            parameters: cuts,
            recovered_turn,
        }))
    }
}

/// Complete exact contacts of a line, rational Bézier or NURBS curve with the
/// full revolution of a line, rational Bézier or NURBS profile. Returns `None`
/// for other curve or profile families.
pub(super) fn intersect_rational_curve_revolution(
    curve: &Curve3,
    surface: &RevolutionSurface,
) -> Option<GeometryResult<CurveSurfaceIntersection>> {
    let (curve_spans, profile_spans) = match (spans(curve), spans(&surface.profile)) {
        (Ok(Some(first)), Ok(Some(second))) => (first, second),
        (Ok(None), _) | (_, Ok(None)) => return None,
        (Err(error), _) | (_, Err(error)) => return Some(Err(error)),
    };
    Some(intersect_spans(
        curve,
        surface,
        &curve_spans,
        &profile_spans,
    ))
}

/// Locate constant query images on each profile and intersect all varying
/// image pairs. A constant profile image is unsupported. Adjacent span hits
/// meet in the authored chart, where assembly merges duplicate parameters and
/// touching overlap ranges.
fn intersect_spans(
    curve: &Curve3,
    surface: &RevolutionSurface,
    curve_spans: &[Span],
    profile_spans: &[Span],
) -> GeometryResult<CurveSurfaceIntersection> {
    let mut profiles = Vec::with_capacity(profile_spans.len());
    for span in profile_spans {
        match image(&span.controls, surface)? {
            Image::Curve(image) => profiles.push(image),
            // A latitude-circle profile span sweeps no surface area. The
            // degenerate carrier is not admitted by this route.
            Image::Point(_) => return Err(GeometryError::UnsupportedIntersection),
        }
    }
    let domain = curve.domain();
    let mut points = Vec::new();
    let mut overlaps = Vec::new();
    for span in curve_spans {
        let local_unit = || -> GeometryResult<ParameterRange> {
            ParameterRange::new(
                span.global(Parameter::from_real(Real::zero()))?,
                span.global(Parameter::from_real(Real::one()))?,
            )
        };
        let image = match image(&span.controls, surface)? {
            Image::Point(point) => {
                // Every point of the span lies on one latitude circle.
                let mut on_surface = false;
                for profile in &profiles {
                    match profile.point_locations(&point.clone().into())? {
                        CurvePointLocations2::Locations(locations) if locations.is_empty() => {}
                        CurvePointLocations2::Locations(_)
                        | CurvePointLocations2::Components(_) => on_surface = true,
                        CurvePointLocations2::EntireCurve => {
                            unreachable!("a noncollapsed profile image is not one point")
                        }
                    }
                }
                if on_surface {
                    overlaps.push(local_unit()?);
                }
                continue;
            }
            Image::Curve(image) => image,
        };
        for profile in &profiles {
            let intersection = image.intersect_curve(profile)?;
            if let Some(blocker) = intersection.blockers().first() {
                return Err(match blocker.kind() {
                    CurveIntersectionPairBlockerKind2::Uncertain(reason) => {
                        GeometryError::PlanarClassificationUnresolved(*reason)
                    }
                    CurveIntersectionPairBlockerKind2::IncompleteReplay
                    | CurveIntersectionPairBlockerKind2::SharedComponent => {
                        GeometryError::UnsupportedIntersection
                    }
                });
            }
            for contact in intersection.contacts() {
                let local = contact.first().parameter()?;
                let parameter = span.global(Parameter::from_curve(&local)?)?;
                if !domain.contains(&parameter)? {
                    continue;
                }
                // Both images are single rational spans; joints of authored
                // splines appear in both adjacent spans and are merged below,
                // keeping a repeated classification from either side.
                let kind = match contact.tangent_cross_sign() {
                    Some(sign) => classify_derivative(sign),
                    None if contact.is_certified_transverse() => CurveSurfaceContactKind::Simple,
                    None => {
                        classify_one_sided(&image, &local, profile, &contact.second().parameter()?)?
                    }
                };
                points.push(CurveSurfacePoint {
                    point: curve.point_at(&parameter)?,
                    parameter,
                    kind,
                });
            }
            // Hypercurve may promote a span internally; its ranges are local
            // to the promoted span and are mapped back through the image.
            let mut append_range =
                |index, range: &hypercurve::CurveParameterRange2| -> GeometryResult<()> {
                    let first = span.global(Parameter::from_curve(
                        &image.parameter_from_span(index, range.start())?,
                    )?)?;
                    let second = span.global(Parameter::from_curve(
                        &image.parameter_from_span(index, range.end())?,
                    )?)?;
                    let (start, end) = if first.compare(&second)? == Ordering::Greater {
                        (second, first)
                    } else {
                        (first, second)
                    };
                    match start.compare(&end)? {
                        Ordering::Less => overlaps.push(ParameterRange::new(start, end)?),
                        Ordering::Equal => points.push(CurveSurfacePoint {
                            point: curve.point_at(&start)?,
                            parameter: start,
                            kind: CurveSurfaceContactKind::Boundary,
                        }),
                        Ordering::Greater => {}
                    }
                    Ok(())
                };
            for overlap in intersection.overlaps() {
                if !overlap.includes_start() || !overlap.includes_end() {
                    return Err(GeometryError::UnsupportedIntersection);
                }
                append_range(overlap.first_span_index(), overlap.first_range())?;
            }
            for component in intersection.parameter_components() {
                match component.first_parameters() {
                    CurveParameterSet2::Range(range) => {
                        append_range(component.first_span_index(), range)?
                    }
                    CurveParameterSet2::Single(_) => {
                        return Err(GeometryError::UnsupportedIntersection);
                    }
                }
            }
        }
    }
    assemble(curve, points, overlaps)
}

/// The sole interior turn of the positive radius 4 + 2t⁴ − 4t
/// lies strictly after 1/2. A trim ending at 1/2 needs no scalar cut.
#[test]
fn discard_excluded_derivative_root_before_subdivision() {
    let profile = Curve3::rational_bezier(
        [4, 3, 2, 1, 2]
            .map(|x| Point3::new(x.into(), 0.into(), 0.into()))
            .to_vec(),
        vec![Real::one(); 5],
    )
    .unwrap();
    let surface = Surface::revolution(profile, Point3::origin(), Vector3::z()).unwrap();
    crate::context::strict(|| {
        let interval = |hi: Real| ParameterRange::new(Real::zero().into(), hi.into()).unwrap();
        let half = (Real::one() / Real::from(2)).unwrap();
        assert!(matches!(
            surface.planar_revolution_cuts(&interval(Real::one())),
            Err(GeometryError::UnrepresentableParameter)
        ));
        let cuts = surface
            .planar_revolution_cuts(&interval(half))
            .unwrap()
            .unwrap();
        assert!(cuts.parameters.iter().all(|v| v == &Real::zero()));
    });
}

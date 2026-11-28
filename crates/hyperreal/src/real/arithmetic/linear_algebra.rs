/// Reusable floating proof of the sign of `(b - a) x (c - a)`.
///
/// Stores the exact binary64 anchor and the rounded direction from two fixed
/// points. The direction rounding is included in the determinant filter's bound;
/// the stored direction is not an exact replacement for `b - a`. Positive means
/// that `c` lies to the left of the directed supporting line. Queries return only
/// certified positive/negative signs; zero, insufficient separation and unsafe
/// floating ranges return `None` for a caller-supplied fallback.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet2Filter {
    /// Exact binary64 first endpoint of the fixed directed line.
    a: [f64; 2],
    /// Rounded `b - a`, with each component normal or zero; its error is covered by the query bound.
    direction: [f64; 2],
}

/// Retained endpoints for testing both directed supports of a segment pair.
///
/// Conversion is shared, while each direction is formed only when its corresponding
/// query method is called. This allows segment consumers to stop after one
/// separating pair of signs. The carrier alone neither decides segment intersection
/// nor clips to either segment; all returned signs concern supporting lines.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet2PairFilter {
    /// First directed pair in start/end order; raw construction does not validate its floats.
    first: [[f64; 2]; 2],
    /// Second directed pair in start/end order; raw construction does not validate its floats.
    second: [[f64; 2]; 2],
}

/// Checked integer proof of `(b - a) x (c - a)` for rational points.
///
/// The fixed homogeneous endpoints are crossed into line coefficients; positive
/// homogeneous weights preserve the affine determinant sign. Unlike the floating
/// filter, checked integer evaluation can also certify zero. Overflow or an
/// unavailable rational representation returns `None`, even when a reduced or
/// arbitrary-precision calculation could succeed. No GCD reduction is performed
/// by the homogeneous assembly itself; rational accessors may canonicalize input.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet2ExactWordFilter {
    /// Cross product of the two positive-weight homogeneous endpoints, in x/y/weight coefficient order.
    line: [i128; 3],
}

/// Reusable exact homogeneous coordinates for checked 2D line queries.
///
/// For `x = nx/dx` and `y = ny/dy`, stores `[nx*dy, ny*dx, dx*dy]`
/// with positive weight. Retention avoids repeated rational extraction across
/// several lines, but does not guarantee that their dot products fit `i128`.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet2ExactWordQuery {
    /// Exact `[x*weight, y*weight, weight]` with positive weight; no primitive-coordinate approximation.
    point: [i128; 3],
}

/// Prepare checked integer coordinates reusable across homogeneous line filters.
impl AffineDet2ExactWordQuery {
    /// Extract exact rational coordinates and form their positive-weight integer triple.
    ///
    /// Requires each unsigned numerator magnitude and denominator to fit positive
    /// `i128`, followed by checked cross-denominator products. Thus even the otherwise
    /// representable signed numerator `i128::MIN` is declined. Returns `None` on any
    /// ineligible value or overflowing intermediate; no normalization rescue is tried.
    #[inline]
    pub fn from_reals(point: [&Real; 2]) -> Option<Self> {
        Some(Self {
            point: Real::exact_rational_homogeneous_point2_i128(point)?,
        })
    }
}

/// Build a checked homogeneous line and evaluate exact signs while every intermediate fits `i128`.
impl AffineDet2ExactWordFilter {
    /// Cross two exact-rational homogeneous endpoints using checked `i128` operations.
    ///
    /// Unrelated coordinate denominators are multiplied rather than reduced to their
    /// LCM. Returns `None` for unavailable exact-rational views, failed magnitude
    /// conversion, or any overflowing product/subtraction. Coincident endpoints may
    /// produce a zero coefficient vector; construction does not require a proper line.
    #[inline]
    pub fn from_reals(a: [&Real; 2], b: [&Real; 2]) -> Option<Self> {
        let [ax, ay, aw] = Real::exact_rational_homogeneous_point2_i128(a)?;
        let [bx, by, bw] = Real::exact_rational_homogeneous_point2_i128(b)?;
        let x_coefficient = ay.checked_mul(bw)?.checked_sub(aw.checked_mul(by)?)?;
        let y_coefficient = aw.checked_mul(bx)?.checked_sub(ax.checked_mul(bw)?)?;
        let w_coefficient = ax.checked_mul(by)?.checked_sub(ay.checked_mul(bx)?)?;
        Some(Self {
            line: [x_coefficient, y_coefficient, w_coefficient],
        })
    }

    /// Convert `c` to a checked homogeneous query, then evaluate its exact orientation.
    ///
    /// Returns positive, negative or zero when all conversion and dot-product steps
    /// fit. `None` combines representation and width failures and leaves fallback to
    /// the caller; it is not a geometric classification.
    #[inline]
    pub fn sign(&self, c: [&Real; 2]) -> Option<RealSign> {
        self.sign_query(&AffineDet2ExactWordQuery::from_reals(c)?)
    }

    /// Evaluate the retained integer line at a reusable homogeneous point.
    ///
    /// Checks three products, then the x-plus-y and final weight additions in that
    /// order. Returns the exact sign, including zero, or `None` if any intermediate
    /// overflows, even if later cancellation would make the final value fit.
    #[inline]
    pub fn sign_query(&self, query: &AffineDet2ExactWordQuery) -> Option<RealSign> {
        let [cx, cy, cw] = query.point;
        let x_term = self.line[0].checked_mul(cx)?;
        let y_term = self.line[1].checked_mul(cy)?;
        let w_term = self.line[2].checked_mul(cw)?;
        let value = x_term.checked_add(y_term)?.checked_add(w_term)?;
        Some(match value.cmp(&0) {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        })
    }
}

/// Prepare one directed line and query nonzero orientations without building exact determinant expressions.
impl AffineDet2Filter {
    /// Convert `a`, then `b`, through exact dyadic scalar views and prepare their direction.
    ///
    /// Returns `None` if any coordinate lacks that representation or if a direction
    /// component is subnormal or nonfinite. Coincident endpoints are accepted, but
    /// their queries cannot certify a nonzero orientation. Conversion can warm caches;
    /// this method does not evaluate an arbitrary symbolic coordinate to a float.
    #[inline]
    pub fn from_reals(a: [&Real; 2], b: [&Real; 2]) -> Option<Self> {
        let [ax, ay, bx, by] = Real::exact_dyadic_f64([a[0], a[1], b[0], b[1]])?;
        Self::from_f64([ax, ay], [bx, by])
    }

    /// Prepare a directed line from coordinates adopted as exact binary64 values.
    ///
    /// When these floats stand for other exact geometry, the caller must establish
    /// lossless conversion; rounded display coordinates do not qualify. Checks the
    /// two rounded differences for normal-or-zero range, returning `None` otherwise.
    /// It does not validate a nondegenerate line or retain the second endpoint.
    #[inline]
    pub fn from_f64(a: [f64; 2], b: [f64; 2]) -> Option<Self> {
        let direction = [b[0] - a[0], b[1] - a[1]];
        if !Real::normal_or_zero_f64(direction[0])
            || !Real::normal_or_zero_f64(direction[1])
        {
            return None;
        }
        Some(Self { a, direction })
    }

    /// Certify the orientation of an exactly binary64-representable query `c`.
    ///
    /// Converts both coordinates in order, then applies the retained-direction error
    /// bound. Returns `None` for unavailable exact views, unsafe arithmetic or a
    /// determinant not separated from zero; it never returns `Some(RealSign::Zero)`.
    #[inline]
    pub fn sign(&self, c: [&Real; 2]) -> Option<RealSign> {
        let [cx, cy] = Real::exact_dyadic_f64(c)?;
        Real::certified_affine_det2_sign_from_direction_f64(
            self.a,
            self.direction,
            [cx, cy],
        )
    }

    /// Certify two orientations in input order against this directed supporting line.
    ///
    /// Every supplied coordinate must be the exact binary64 value intended by the
    /// caller, or a proved lossless view of its source. Each query is independently
    /// range checked and returns positive/negative or `None`; failure of the first
    /// does not suppress the second. No source-conversion proof is checked here.
    #[inline]
    pub fn signs_exact_dyadic_f64(
        &self,
        points: [[f64; 2]; 2],
    ) -> (Option<RealSign>, Option<RealSign>) {
        (
            Real::certified_affine_det2_sign_from_direction_f64(
                self.a,
                self.direction,
                points[0],
            ),
            Real::certified_affine_det2_sign_from_direction_f64(
                self.a,
                self.direction,
                points[1],
            ),
        )
    }
}

/// Retain two endpoint pairs and independently filter their two orientation directions.
impl AffineDet2PairFilter {
    /// Retain four points after lossless exact-dyadic conversion in argument order.
    ///
    /// Returns `None` on the first unavailable scalar view. Direction arithmetic and
    /// degeneracy are not checked during construction, so successful preparation does
    /// not imply that either subsequent orientation query will succeed.
    #[inline]
    pub fn from_reals(
        first_start: [&Real; 2],
        first_end: [&Real; 2],
        second_start: [&Real; 2],
        second_end: [&Real; 2],
    ) -> Option<Self> {
        let [fax, fay, fbx, fby, sax, say, sbx, sby] = Real::exact_dyadic_f64([
            first_start[0],
            first_start[1],
            first_end[0],
            first_end[1],
            second_start[0],
            second_start[1],
            second_end[0],
            second_end[1],
        ])?;
        Some(Self {
            first: [[fax, fay], [fbx, fby]],
            second: [[sax, say], [sbx, sby]],
        })
    }

    /// Copy two directed pairs without validation or conversion.
    ///
    /// To certify source geometry, callers must supply exact binary64 coordinates or
    /// proved lossless views. Even NaN and infinity can be stored; query range checks
    /// can decline the affected orientations. This constructor is not an input
    /// validator, a source-fidelity check or a nondegeneracy certificate.
    #[inline]
    pub const fn from_f64(first: [[f64; 2]; 2], second: [[f64; 2]; 2]) -> Self {
        Self { first, second }
    }

    /// Orient the second start and end against the directed first support.
    ///
    /// Forms that support's direction once. An unsafe direction returns `(None, None)`;
    /// otherwise the two endpoint queries independently return a certified nonzero
    /// sign or `None`, in start/end order. Collinearity remains inconclusive here.
    #[inline]
    pub fn first_signs(&self) -> (Option<RealSign>, Option<RealSign>) {
        Real::certified_affine_det2_signs_f64(self.first[0], self.first[1], self.second)
    }

    /// Orient the first start and end against the directed second support.
    ///
    /// Forms that support's direction once. An unsafe direction returns `(None, None)`;
    /// otherwise the two endpoint queries independently return a certified nonzero
    /// sign or `None`, in start/end order. Collinearity remains inconclusive here.
    #[inline]
    pub fn second_signs(&self) -> (Option<RealSign>, Option<RealSign>) {
        Real::certified_affine_det2_signs_f64(self.second[0], self.second[1], self.first)
    }
}

/// Reusable floating sign proof for `det(a - d, b - d, c - d)`.
///
/// Retains three exact binary64 points and translates them by each query `d`.
/// For `a=(0,0,0)`, `b=(1,0,0)`, `c=(0,1,0)`, positive query z gives a
/// negative sign. Range-checked arithmetic and an absolute error bound certify
/// only nonzero signs; coplanarity and unresolved cases return `None`.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet3Filter {
    /// Exact binary64 coordinates of the first fixed point, preserving argument order.
    a: [f64; 3],
    /// Exact binary64 coordinates of the second fixed point, preserving argument order.
    b: [f64; 3],
    /// Exact binary64 coordinates of the third fixed point, preserving argument order.
    c: [f64; 3],
}

/// Checked rational counterpart of the translated 3D orientation filter.
///
/// Stores signed homogeneous cofactors for `det(a - d, b - d, c - d)`;
/// positive endpoint/query weights preserve that sign. Checked dot products can
/// prove zero as well as either nonzero sign. The representation has fixed stored
/// size, but conversion may inspect arbitrary-precision rational inputs.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct AffineDet3ExactWordFilter {
    /// Last-row cofactors of the fixed homogeneous rows, in x/y/z/weight order with signs minus/plus/minus/plus.
    plane: [i128; 4],
}

/// Prepare homogeneous plane cofactors and query their exact signs with checked integer arithmetic.
impl AffineDet3ExactWordFilter {
    /// Convert three rational points and form their four signed 3-by-3 minors.
    ///
    /// Coordinate denominators are multiplied without LCM reduction in this helper.
    /// Returns `None` on unavailable rational views, magnitude conversion failure or
    /// any overflowing homogeneous product, determinant intermediate or cofactor
    /// negation. A collinear triple is not rejected merely for being degenerate.
    #[inline]
    pub fn from_reals(a: [&Real; 3], b: [&Real; 3], c: [&Real; 3]) -> Option<Self> {
        let [ax, ay, az, aw] = Real::exact_rational_homogeneous_point3_i128(a)?;
        let [bx, by, bz, bw] = Real::exact_rational_homogeneous_point3_i128(b)?;
        let [cx, cy, cz, cw] = Real::exact_rational_homogeneous_point3_i128(c)?;
        let x_coefficient = Real::checked_det3_i128([
            [ay, az, aw],
            [by, bz, bw],
            [cy, cz, cw],
        ])?
        .checked_neg()?;
        let y_coefficient = Real::checked_det3_i128([
            [ax, az, aw],
            [bx, bz, bw],
            [cx, cz, cw],
        ])?;
        let z_coefficient = Real::checked_det3_i128([
            [ax, ay, aw],
            [bx, by, bw],
            [cx, cy, cw],
        ])?
        .checked_neg()?;
        let w_coefficient = Real::checked_det3_i128([
            [ax, ay, az],
            [bx, by, bz],
            [cx, cy, cz],
        ])?;
        Some(Self {
            plane: [
                x_coefficient,
                y_coefficient,
                z_coefficient,
                w_coefficient,
            ],
        })
    }

    /// Evaluate the plane cofactors at a positive-weight homogeneous query `d`.
    ///
    /// Returns the exact sign of `det(a - d, b - d, c - d)`, including zero,
    /// when query conversion and each ordered dot-product multiply/add fit `i128`.
    /// Otherwise returns `None`; cancellation does not rescue an earlier overflow.
    #[inline]
    pub fn sign(&self, d: [&Real; 3]) -> Option<RealSign> {
        let point = Real::exact_rational_homogeneous_point3_i128(d)?;
        let mut value = 0_i128;
        for (coefficient, coordinate) in self.plane.into_iter().zip(point) {
            value = value.checked_add(coefficient.checked_mul(coordinate)?)?;
        }
        Some(match value.cmp(&0) {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        })
    }
}

/// Retain three exact dyadic points and filter their translated 3D determinant queries.
impl AffineDet3Filter {
    /// Convert the nine coordinates in point order through lossless exact-dyadic views.
    ///
    /// Returns `None` if any conversion is unavailable. Performs no determinant,
    /// collinearity or range check on subsequent translated arithmetic; degenerate
    /// triples can be prepared successfully.
    #[inline]
    pub fn from_reals(a: [&Real; 3], b: [&Real; 3], c: [&Real; 3]) -> Option<Self> {
        let [ax, ay, az, bx, by, bz, cx, cy, cz] = Real::exact_dyadic_f64([
            a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2],
        ])?;
        Some(Self {
            a: [ax, ay, az],
            b: [bx, by, bz],
            c: [cx, cy, cz],
        })
    }

    /// Certify `det(a - d, b - d, c - d)` after exact-dyadic conversion of `d`.
    ///
    /// Returns positive/negative only when the translated determinant exceeds its
    /// rounding bound. Conversion failure, rejected arithmetic ranges and zero or
    /// insufficiently separated determinants all return `None`, without fallback.
    #[inline]
    pub fn sign(&self, d: [&Real; 3]) -> Option<RealSign> {
        let [dx, dy, dz] = Real::exact_dyadic_f64(d)?;
        Real::certified_affine_det3_sign_f64(self.a, self.b, self.c, [dx, dy, dz])
    }
}

/// Reusable sign proof for `a*x + b*y + c*z + d` with exact dyadic inputs.
///
/// Stores four lossless binary64 coefficients. Each query converts its three
/// coordinates and uses normal-or-zero arithmetic with a conservative absolute
/// rounding bound. Only separated nonzero signs are returned. No nonzero-normal
/// requirement is imposed, so this carrier need not describe a proper plane.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct LinearForm3Filter {
    /// Exact binary64 coefficients `[a, b, c, d]`, with `d` the affine constant.
    coefficients: [f64; 4],
}

/// Prepare exact dyadic coefficients and filter affine linear-form queries.
impl LinearForm3Filter {
    /// Retain four coefficients after exact-dyadic conversion in array order.
    ///
    /// Returns `None` for any unavailable exact binary64 view. Zero coefficients and
    /// the all-zero form are accepted; query arithmetic is checked only on use.
    #[inline]
    pub fn from_reals(coefficients: [&Real; 4]) -> Option<Self> {
        Some(Self {
            coefficients: Real::exact_dyadic_f64(coefficients)?,
        })
    }

    /// Certify the affine form at a three-coordinate exact-dyadic query.
    ///
    /// Returns `None` for failed lossless conversion, unsafe arithmetic or a value
    /// not separated from zero by the error bound. Never returns a zero sign and
    /// does not perform exact fallback or choose a predicate policy.
    #[inline]
    pub fn sign(&self, point: [&Real; 3]) -> Option<RealSign> {
        let point = Real::exact_dyadic_f64(point)?;
        Real::certified_linear_form3_sign_f64(self.coefficients, point)
    }
}

/// Reusable floating sign proof for a rational homogeneous four-term dot product.
///
/// Stores approximated coefficients scaled by one positive power of two. Rational
/// conversion error remains bounded; the sign kernel accounts for conversion and
/// arithmetic error, including an absolute underflow floor. The floats are not
/// exact coefficients or an authoritative replacement for the rational form.
/// Queries certify nonzero signs or return `None`, including at exact zero.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct RationalLinearForm4Filter {
    /// Approximate coefficients sharing a positive power-of-two normalization and the relative conversion bound.
    coefficients: [f64; 4],
}

/// Reusable bounded approximation of four rational homogeneous coordinates.
///
/// All four lanes share one positive power-of-two normalization; each nonzero
/// lane remains normal after preparation. The fourth lane is a weight, not
/// implicitly one: homogeneous sign evaluation uses its supplied sign, while
/// affine intersection enclosure divides by it. Zero and negative weights can
/// be constructed. Zero weights do not represent finite affine points; negative
/// weights do.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct RationalLinearForm4Query {
    /// Normalized approximate `[x, y, z, w]` lanes; the common positive scale is not retained separately.
    values: [f64; 4],
}

/// Reusable enclosing midpoint/radius pairs for three exact coordinates.
///
/// Rational construction obtains certified bounds from each rational; the explicit
/// enclosure constructor can also accept another caller-certified source. Each
/// coordinate retains a finite midpoint and nonnegative radius whose reconstructed
/// bounds are finite. These six binary64 fields occupy 48 bytes on the supported
/// host, but neither retain the exact point nor prove its source identity.
/// Projection consumers use the bounds as filters and retain their own exact
/// fallback; accepting an enclosure does not certify its caller-supplied origin.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct RationalPoint3Query {
    /// Finite coordinate midpoints; a point enclosure retains its exact binary64 endpoint.
    values: [f64; 3],
    /// Nonnegative absolute radii enlarged as needed so finite `values ± errors` enclose the supplied bounds.
    errors: [f64; 3],
}

/// Private outward-rounded interval arithmetic for a filtered segment-plane ratio.
///
/// Inputs must already enclose their intended values; this type stores no proof
/// or source. Constructors validate their numeric bounds, but multiplication and
/// reciprocal only check finiteness before outward rounding: a returned bound
/// can therefore be infinite. `Clone`/`Copy` duplicate the endpoint pair without
/// validation, allocation or refinement. This is a narrow binary64 filter helper,
/// not the authoritative exact interval representation.
#[derive(Clone, Copy)]
struct CertifiedF64Interval {
    /// Inclusive lower enclosure endpoint, potentially negative infinity after outward rounding.
    lower: f64,
    /// Inclusive upper enclosure endpoint, potentially positive infinity after outward rounding.
    upper: f64,
}

/// Propagate conservative binary64 enclosures through the affine crossing formula.
impl CertifiedF64Interval {
    /// Enclose a finite center with a finite nonnegative certified absolute error.
    ///
    /// Zero error produces a point interval; positive error rounds both endpoints
    /// outward by one step. Returns `None` for invalid input or nonfinite expanded
    /// endpoints. It checks the shape of the bound, not the truth of the error proof.
    #[inline]
    fn from_value_and_error(value: f64, error: f64) -> Option<Self> {
        if !value.is_finite() || !error.is_finite() || error < 0.0 {
            return None;
        }
        if error == 0.0 {
            return Some(Self {
                lower: value,
                upper: value,
            });
        }
        let lower = (value - error).next_down();
        let upper = (value + error).next_up();
        (lower.is_finite() && upper.is_finite()).then_some(Self { lower, upper })
    }

    /// Apply the prepared rational lane's conservative 32-epsilon relative radius.
    ///
    /// The caller must have established the rational conversion and normalization
    /// bound, including that a zero approximation denotes exact zero. Zero then maps
    /// to `[0, 0]`; a nonzero lane requires a normal absolute radius and finite
    /// outward endpoints, otherwise returns `None`. No source rational is rechecked.
    #[inline]
    fn from_normalized_rational_approximation(value: f64) -> Option<Self> {
        if value == 0.0 {
            return Some(Self {
                lower: 0.0,
                upper: 0.0,
            });
        }
        let error = value.abs() * (32.0 * f64::EPSILON);
        if !error.is_normal() {
            return None;
        }
        Self::from_value_and_error(value, error)
    }

    /// Reverse and negate endpoints to enclose the additive inverse, without rounding or validation.
    #[inline]
    fn negated(self) -> Self {
        Self {
            lower: -self.upper,
            upper: -self.lower,
        }
    }

    /// Enclose the sum by adding matching bounds and rounding outward one step.
    ///
    /// Returns `None` unless both resulting endpoints are finite, including after the
    /// outward steps. Assumes each input is an ordered enclosure of its source.
    #[inline]
    fn add(self, other: Self) -> Option<Self> {
        let lower = (self.lower + other.lower).next_down();
        let upper = (self.upper + other.upper).next_up();
        (lower.is_finite() && upper.is_finite()).then_some(Self { lower, upper })
    }

    /// Enclose a product using the extrema of all four endpoint products.
    ///
    /// Returns `None` if a rounded endpoint product is nonfinite. Extrema are then
    /// rounded outward, without a second finiteness check; multiplying a point at
    /// `f64::MAX` by one can therefore return an infinite upper bound.
    #[inline]
    fn multiply(self, other: Self) -> Option<Self> {
        let values = [
            self.lower * other.lower,
            self.lower * other.upper,
            self.upper * other.lower,
            self.upper * other.upper,
        ];
        if values.iter().any(|value| !value.is_finite()) {
            return None;
        }
        let lower = values.into_iter().fold(f64::INFINITY, f64::min).next_down();
        let upper = values
            .into_iter()
            .fold(f64::NEG_INFINITY, f64::max)
            .next_up();
        Some(Self { lower, upper })
    }

    /// Enclose the reciprocal of an interval strictly separated from zero.
    ///
    /// Rejects a closed interval containing zero and nonfinite rounded endpoint
    /// reciprocals. Sorts the two reciprocal values and rounds outward; the final
    /// outward endpoints are not checked again for finiteness.
    #[inline]
    fn reciprocal(self) -> Option<Self> {
        if self.lower <= 0.0 && self.upper >= 0.0 {
            return None;
        }
        let values = [1.0 / self.lower, 1.0 / self.upper];
        if values.iter().any(|value| !value.is_finite()) {
            return None;
        }
        Some(Self {
            lower: values.into_iter().fold(f64::INFINITY, f64::min).next_down(),
            upper: values
                .into_iter()
                .fold(f64::NEG_INFINITY, f64::max)
                .next_up(),
        })
    }

    /// Enclose a quotient by reciprocating the divisor, then multiplying.
    ///
    /// Returns `None` whenever either helper declines. Inherits their enclosure
    /// preconditions and possibility of an infinite endpoint after outward rounding.
    #[inline]
    fn divide(self, other: Self) -> Option<Self> {
        self.multiply(other.reciprocal()?)
    }

    /// Test whether the lower bound is above zero, proving the entire enclosed value positive.
    #[inline]
    const fn is_strictly_positive(self) -> bool {
        self.lower > 0.0
    }

    /// Test whether the upper bound is below zero, proving the entire enclosed value negative.
    #[inline]
    const fn is_strictly_negative(self) -> bool {
        self.upper < 0.0
    }

    /// Expose `[lower, upper]` as stored, without a finiteness or source-validity check.
    #[inline]
    const fn into_bounds(self) -> [f64; 2] {
        [self.lower, self.upper]
    }
}

/// Build compact enclosing coordinates and project them for repeated line-side tests.
impl RationalPoint3Query {
    /// Obtain three outward rational enclosures, then retain enclosing midpoint/radius pairs.
    ///
    /// Returns `None` if any rational lacks a finite binary64 enclosure or if compact
    /// midpoint/radius reconstruction cannot cover the bounds with finite endpoints.
    /// Conversions occur in axis order; success preserves enclosure, not exact scalar
    /// coordinates in the carrier.
    #[inline]
    pub fn from_rationals(point: [&Rational; 3]) -> Option<Self> {
        let mut enclosures = [[0.0; 2]; 3];
        for (index, coordinate) in point.into_iter().enumerate() {
            enclosures[index] = coordinate.to_f64_enclosure()?;
        }
        Self::from_certified_enclosures(enclosures)
    }

    /// Retain bounds that the caller has already certified for the intended exact point.
    ///
    /// Checks finite ordered endpoint pairs and that midpoint/radius reconstruction
    /// covers each pair with finite bounds. Equal endpoints use radius zero; other
    /// pairs enlarge the radius by one outward binary64 step. Subnormal widths can
    /// be admitted. Returns `None` on reversed/nonfinite bounds, overflowing span or
    /// failed reconstruction. This method has no exact source argument and cannot
    /// verify that the supplied intervals enclose the caller's geometry.
    #[inline]
    pub fn from_certified_enclosures(point: [[f64; 2]; 3]) -> Option<Self> {
        let mut values = [0.0; 3];
        let mut errors = [0.0; 3];
        for (index, [lower, upper]) in point.into_iter().enumerate() {
            if !lower.is_finite() || !upper.is_finite() || lower > upper {
                return None;
            }
            if lower == upper {
                values[index] = lower;
                continue;
            }
            let span = upper - lower;
            if !span.is_finite() {
                return None;
            }
            let value = lower + span * 0.5;
            if !value.is_finite() || value < lower || value > upper {
                return None;
            }
            let error = (value - lower).abs().max((upper - value).abs()).next_up();
            if !error.is_finite()
                || !(value - error).is_finite()
                || !(value + error).is_finite()
                || value - error > lower
                || value + error < upper
            {
                return None;
            }
            values[index] = value;
            errors[index] = error;
        }
        Some(Self { values, errors })
    }

    /// Return the finite retained lower and upper bounds of coordinate `axis`.
    ///
    /// They may be wider than the supplied pair because of compact midpoint/radius
    /// storage. Source certification remains the constructor caller's obligation.
    ///
    /// # Panics
    ///
    /// Panics if `axis >= 3`; this accessor uses ordinary array indexing.
    #[inline]
    pub fn certified_enclosure(&self, axis: usize) -> [f64; 2] {
        let value = self.values[axis];
        let error = self.errors[axis];
        [value - error, value + error]
    }

    /// Copy midpoint and radius lanes in the requested ordered projection.
    ///
    /// Returns `None` for an out-of-range or repeated axis. No new interval arithmetic
    /// or exact-source validation occurs; reversing axes reverses the coordinate order.
    fn projection(&self, axes: [usize; 2]) -> Option<([f64; 2], [f64; 2])> {
        let [first, second] = axes;
        if first >= 3 || second >= 3 || first == second {
            return None;
        }
        Some((
            [self.values[first], self.values[second]],
            [self.errors[first], self.errors[second]],
        ))
    }
}

/// Reusable orientation filter for a directed 2D line with enclosing endpoints.
///
/// Coordinates and errors come from exact-rational conversions or projected
/// certified point enclosures. Queries certify the sign of
/// `(to - from) x (point - from)`, with positive meaning left of the directed
/// support, or return `None`. Zero is never certified by this floating filter.
/// The projection axes are not stored: callers must use the same ordered axes
/// for endpoint preparation and every projected query. Construction does not
/// check that the endpoints define a nondegenerate line.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct RationalLine2Filter {
    /// Finite midpoint coordinates of the directed line start.
    from: [f64; 2],
    /// Certified nonnegative absolute errors of the start coordinates.
    from_errors: [f64; 2],
    /// Finite midpoint coordinates of the directed line end.
    to: [f64; 2],
    /// Certified nonnegative absolute errors of the end coordinates.
    to_errors: [f64; 2],
}

/// Prepare bounded line endpoints and filter individual or paired projected orientations.
impl RationalLine2Filter {
    /// Convert exact-rational endpoints to finite approximations with absolute error radii.
    ///
    /// For each axis, converts `from` then `to`, potentially establishing/reusing
    /// scalar conversion caches. Exact zero gets zero error; nonzero conversion needs
    /// a normal 32-epsilon radius. Returns `None` on ineligible representation/range.
    /// Does not compute or certify the line direction until a query is made.
    #[inline]
    pub fn from_reals(from: [&Real; 2], to: [&Real; 2]) -> Option<Self> {
        let mut from_values = [0.0; 2];
        let mut from_errors = [0.0; 2];
        let mut to_values = [0.0; 2];
        let mut to_errors = [0.0; 2];
        for index in 0..2 {
            (from_values[index], from_errors[index]) =
                Real::exact_rational_real_f64_with_error(from[index])?;
            (to_values[index], to_errors[index]) =
                Real::exact_rational_real_f64_with_error(to[index])?;
        }
        Some(Self {
            from: from_values,
            from_errors,
            to: to_values,
            to_errors,
        })
    }

    /// Copy endpoint bounds in an ordered two-axis projection.
    ///
    /// Returns `None` for repeated or out-of-range axes. The carrier does not store
    /// `axes`; all later projected queries must use the same ordered pair. It trusts
    /// the endpoint enclosure contracts and does not prove nondegeneracy.
    #[inline]
    pub fn from_point3(
        from: &RationalPoint3Query,
        to: &RationalPoint3Query,
        axes: [usize; 2],
    ) -> Option<Self> {
        let (from_values, from_errors) = from.projection(axes)?;
        let (to_values, to_errors) = to.projection(axes)?;
        Some(Self {
            from: from_values,
            from_errors,
            to: to_values,
            to_errors,
        })
    }

    /// Convert a rational 2D query and filter its orientation against this support.
    ///
    /// Coordinates must use the same 2D frame as the retained endpoints. Conversion
    /// may establish cached views. Propagates endpoint/query error through direction,
    /// products and subtraction; returns a certified nonzero sign or `None` for any
    /// conversion, range or separation failure.
    #[inline]
    pub fn sign_reals(&self, point: [&Real; 2]) -> Option<RealSign> {
        let mut values = [0.0; 2];
        let mut errors = [0.0; 2];
        for (index, coordinate) in point.into_iter().enumerate() {
            let (value, error) = Real::exact_rational_real_f64_with_error(coordinate)?;
            values[index] = value;
            errors[index] = error;
        }
        Real::certified_rational_line2_sign_f64(
            self.from,
            self.from_errors,
            self.to,
            self.to_errors,
            values,
            errors,
        )
    }

    /// Filter an enclosed 3D query projected into this line's ordered 2D frame.
    ///
    /// The caller must reuse the endpoint preparation's axes; only distinctness and
    /// range are checked here. Returns `None` for invalid axes, unsafe arithmetic or
    /// an interval not separated from zero, including exact collinearity.
    #[inline]
    pub fn sign_point3(
        &self,
        point: &RationalPoint3Query,
        axes: [usize; 2],
    ) -> Option<RealSign> {
        let (values, errors) = point.projection(axes)?;
        Real::certified_rational_line2_sign_f64(
            self.from,
            self.from_errors,
            self.to,
            self.to_errors,
            values,
            errors,
        )
    }

    /// Filter two projected query orientations while forming the line direction once.
    ///
    /// The caller must reuse the endpoint preparation's ordered axes. Invalid axes or
    /// an unrepresentable bounded direction return `[None, None]`. Otherwise each
    /// query independently returns a nonzero sign or `None`, in input order; one
    /// inconclusive query does not suppress the other. No exact fallback is executed.
    #[inline]
    pub fn sign_point3_pair(
        &self,
        points: [&RationalPoint3Query; 2],
        axes: [usize; 2],
    ) -> [Option<RealSign>; 2] {
        let Some((first_values, first_errors)) = points[0].projection(axes) else {
            return [None, None];
        };
        let Some((second_values, second_errors)) = points[1].projection(axes) else {
            return [None, None];
        };
        let Some((direction, direction_errors)) = Real::rational_line2_direction_f64(
            self.from,
            self.from_errors,
            self.to,
            self.to_errors,
        ) else {
            return [None, None];
        };
        [
            Real::certified_rational_line2_sign_from_direction_f64(
                self.from,
                self.from_errors,
                direction,
                direction_errors,
                first_values,
                first_errors,
            ),
            Real::certified_rational_line2_sign_from_direction_f64(
                self.from,
                self.from_errors,
                direction,
                direction_errors,
                second_values,
                second_errors,
            ),
        ]
    }
}

/// Prepare rational homogeneous or affine points under the shared conversion and normalization bound.
impl RationalLinearForm4Query {
    /// Approximate four rationals, then normalize them by a common positive power of two.
    ///
    /// Returns `None` for nonfinite conversion, a nonzero input rounded to zero or
    /// subnormal, or a nonzero lane made subnormal/zero by normalization. All-zero
    /// vectors and arbitrary fourth-lane signs are accepted; this is not projective
    /// point validation. Conversion may canonicalize or cache rational data.
    #[inline]
    pub fn from_rationals(point: [&Rational; 4]) -> Option<Self> {
        let mut values = [0.0; 4];
        for (index, coordinate) in point.into_iter().enumerate() {
            values[index] = Real::rational_f64_for_relative_filter(coordinate)?;
        }
        Some(Self {
            values: Real::normalize_rational_linear_form4_values(values)?,
        })
    }

    /// Prepare `[x, y, z, 1]` from three exact rational affine coordinates.
    ///
    /// Uses the same conversion and normalization gates as [`Self::from_rationals`].
    /// The stored weight is the normalized view of exact one and need not equal
    /// binary64 one; it can be too small relative to another lane, causing `None`.
    #[inline]
    pub fn from_affine_point3(point: [&Rational; 3]) -> Option<Self> {
        let mut values = [0.0; 4];
        for (index, coordinate) in point.into_iter().enumerate() {
            values[index] = Real::rational_f64_for_relative_filter(coordinate)?;
        }
        values[3] = 1.0;
        Some(Self {
            values: Real::normalize_rational_linear_form4_values(values)?,
        })
    }
}

/// Prepare a bounded rational form, filter signs and enclose proper affine segment crossings.
impl RationalLinearForm4Filter {
    /// Extract exact-rational coefficients and prepare their normalized approximations.
    ///
    /// Returns `None` if any `Real` lacks an exact-rational reference, if its nonzero
    /// conversion is not finite normal, or if normalization loses a nonzero normal
    /// lane. The all-zero form is accepted. No symbolic refinement, plane validation
    /// or exact sign decision is performed during preparation.
    #[inline]
    pub fn from_reals(coefficients: [&Real; 4]) -> Option<Self> {
        let mut values = [0.0; 4];
        for (index, coefficient) in coefficients.into_iter().enumerate() {
            values[index] = Real::rational_f64_for_relative_filter(
                coefficient.exact_rational_ref()?,
            )?;
        }
        Some(Self {
            coefficients: Real::normalize_rational_linear_form4_values(values)?,
        })
    }

    /// Copy the four normalized binary64 coefficient approximations.
    ///
    /// One positive power-of-two scale is common to all coefficients. These values
    /// retain conversion error, whose bound is consumed by this filter's kernels;
    /// using them as exact model coefficients would change the source contract.
    #[inline]
    pub fn normalized_coefficients(&self) -> [f64; 4] {
        self.coefficients
    }

    /// Prepare a four-lane rational query and certify its homogeneous dot-product sign.
    ///
    /// Returns positive/negative or `None` if preparation fails or the error interval
    /// contains zero. This evaluates the supplied homogeneous lanes, without dividing
    /// by their weight or interpreting them as a normalized affine point.
    #[inline]
    pub fn sign_rationals(
        &self,
        point: [&Rational; 4],
    ) -> Option<RealSign> {
        self.sign(&RationalLinearForm4Query::from_rationals(point)?)
    }

    /// Certify the dot product with a reusable normalized rational query.
    ///
    /// The independently positive normalization scales preserve the homogeneous sign.
    /// The shared conversion/rounding bound and underflow floor must separate the
    /// computed value from zero; otherwise returns `None`. No exact zero proof or
    /// source identity check is performed.
    #[inline]
    pub fn sign(
        &self,
        query: &RationalLinearForm4Query,
    ) -> Option<RealSign> {
        Real::certified_rational_linear_form4_sign_f64(
            self.coefficients,
            query.values,
        )
    }

    /// Enclose one affine coordinate of a segment's proper crossing of this form.
    ///
    /// The endpoints are interpreted as `[x/w, y/w, z/w]`. Interval division removes
    /// their separate query scales and weights, including negative weights; the common
    /// coefficient scale cancels in the final interpolation ratio. Both weights must
    /// be separated from zero, and the two affine support intervals must prove
    /// opposite strict signs. This excludes endpoint contact and a segment contained
    /// in the plane, even when an exact fallback could handle them.
    ///
    /// Returns `None` for `axis >= 3`, failed separation or rejected intermediate
    /// arithmetic. On success `[lower, upper]` encloses that coordinate; it is not an
    /// exact point, incidence record or source identity. Outward rounding in the
    /// private interval operations can produce an infinite endpoint, so consumers
    /// requiring finite bounds must check them. Retain exact sources for reconstruction
    /// and for any subsequent decision that the enclosure cannot certify.
    #[inline]
    pub fn segment_intersection_coordinate_enclosure(
        &self,
        first: &RationalLinearForm4Query,
        second: &RationalLinearForm4Query,
        axis: usize,
    ) -> Option<[f64; 2]> {
        if axis >= 3 {
            return None;
        }
        let affine_value = |query: &RationalLinearForm4Query| {
            let (value, error) = Real::rational_linear_form4_value_with_error_f64(
                self.coefficients,
                query.values,
            )?;
            CertifiedF64Interval::from_value_and_error(value, error)?.divide(
                CertifiedF64Interval::from_normalized_rational_approximation(query.values[3])?,
            )
        };
        let coordinate = |query: &RationalLinearForm4Query| {
            CertifiedF64Interval::from_normalized_rational_approximation(query.values[axis])?
                .divide(CertifiedF64Interval::from_normalized_rational_approximation(
                    query.values[3],
                )?)
        };
        let first_support = affine_value(first)?;
        let second_support = affine_value(second)?;
        let (positive_support, positive_coordinate, negative_support, negative_coordinate) =
            if first_support.is_strictly_positive() && second_support.is_strictly_negative() {
                (first_support, coordinate(first)?, second_support, coordinate(second)?)
            } else if second_support.is_strictly_positive()
                && first_support.is_strictly_negative()
            {
                (second_support, coordinate(second)?, first_support, coordinate(first)?)
            } else {
                return None;
            };
        let negative_magnitude = negative_support.negated();
        let numerator = positive_support
            .multiply(negative_coordinate)?
            .add(negative_magnitude.multiply(positive_coordinate)?)?;
        numerator
            .divide(positive_support.add(negative_magnitude)?)
            .map(CertifiedF64Interval::into_bounds)
    }
}

/// Reusable floating sign proof for the translated 2D in-circle determinant.
///
/// For query `d`, rows are `[p.x-d.x, p.y-d.y, |p-d|^2]` for `p=a,b,c`.
/// For a noncollinear counterclockwise triple, positive means strictly inside its
/// circumcircle; reversing the orientation reverses the sign. Construction does
/// not validate that a unique circle exists. Range/error checks certify only
/// nonzero determinant signs; boundary or inconclusive queries return `None`.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct Incircle2Filter {
    /// Exact binary64 coordinates of the first defining point; order determines orientation.
    a: [f64; 2],
    /// Exact binary64 coordinates of the second defining point; order determines orientation.
    b: [f64; 2],
    /// Exact binary64 coordinates of the third defining point; order determines orientation.
    c: [f64; 2],
}

/// Retain three dyadic points and filter their translated lifted determinant.
impl Incircle2Filter {
    /// Convert the three defining points to exact binary64 coordinates in argument order.
    ///
    /// Returns `None` if any exact dyadic view is unavailable. Does not test
    /// collinearity, circumcircle existence or the range of subsequent arithmetic.
    #[inline]
    pub fn from_reals(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
    ) -> Option<Self> {
        let [ax, ay, bx, by, cx, cy] =
            Real::exact_dyadic_f64([a[0], a[1], b[0], b[1], c[0], c[1]])?;
        Some(Self {
            a: [ax, ay],
            b: [bx, by],
            c: [cx, cy],
        })
    }

    /// Certify the oriented in-circle determinant after lossless conversion of `d`.
    ///
    /// Its interpretation as inside/outside requires the defining triple's orientation
    /// and noncollinearity. Returns positive/negative or `None` for unavailable views,
    /// unsafe arithmetic or insufficient separation from zero; never certifies zero.
    #[inline]
    pub fn sign(&self, d: [&Real; 2]) -> Option<RealSign> {
        let [dx, dy] = Real::exact_dyadic_f64(d)?;
        Real::certified_incircle2d_sign_f64(self.a, self.b, self.c, [dx, dy])
    }
}

/// Reusable floating sign proof for the translated 3D in-sphere determinant.
///
/// For query `e`, the four rows are `[p-e, |p-e|^2]` for `p=a,b,c,d`.
/// For a nondegenerate tetrahedron, an interior query has the same sign as
/// `det(a-d, b-d, c-d)`; reversing defining-point orientation reverses the sign.
/// Preparation does not validate a unique sphere. Queries return a certified
/// nonzero determinant sign or `None`, including for an unresolved boundary.
///
/// This is a value snapshot, without source ownership, source identity or mutation
/// tracking. Rebuild it after changing the defining geometry. It carries no
/// predicate policy, fallback, cancellation token or total-work budget. Conversion
/// may populate scalar caches; a declined specialization is not a proof of zero or
/// invalid geometry. Derived `Clone`/`Copy` duplicate the stored numeric fields;
/// derived `Debug` prints those fields without reconstructing exact source data.
#[derive(Clone, Copy, Debug)]
pub struct Insphere3Filter {
    /// Exact binary64 coordinates of the first defining point; order determines orientation.
    a: [f64; 3],
    /// Exact binary64 coordinates of the second defining point; order determines orientation.
    b: [f64; 3],
    /// Exact binary64 coordinates of the third defining point; order determines orientation.
    c: [f64; 3],
    /// Exact binary64 coordinates of the fourth defining point; order determines orientation.
    d: [f64; 3],
}

/// Retain four dyadic points and filter their translated lifted determinant.
impl Insphere3Filter {
    /// Convert four defining points to exact binary64 coordinates in argument order.
    ///
    /// Returns `None` on any unavailable exact dyadic view. Coplanarity and repeated
    /// points are not rejected during preparation; query range checks remain deferred.
    #[inline]
    pub fn from_reals(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
    ) -> Option<Self> {
        let [ax, ay, az, bx, by, bz, cx, cy, cz, dx, dy, dz] = Real::exact_dyadic_f64([
            a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], d[0], d[1], d[2],
        ])?;
        Some(Self {
            a: [ax, ay, az],
            b: [bx, by, bz],
            c: [cx, cy, cz],
            d: [dx, dy, dz],
        })
    }

    /// Certify the oriented in-sphere determinant after exact-dyadic conversion of `e`.
    ///
    /// Inside/outside interpretation requires the defining tetrahedron's orientation
    /// and nondegeneracy. Returns `None` for failed conversion, rejected intermediate
    /// ranges, zero or insufficient determinant separation; no fallback is performed.
    #[inline]
    pub fn sign(&self, e: [&Real; 3]) -> Option<RealSign> {
        let [ex, ey, ez] = Real::exact_dyadic_f64(e)?;
        Real::certified_insphere3d_sign_f64(self.a, self.b, self.c, self.d, [ex, ey, ez])
    }
}

impl Real {
    /// Try to decide the exact sign of a 3x3 rational determinant with
    /// word-sized arithmetic.
    ///
    /// Each row is independently converted to homogeneous `i128`
    /// coordinates. Since all three homogeneous weights are positive, the
    /// sign of the integer coordinate determinant is the sign of the original
    /// rational determinant. Values that do not fit return `None` for the
    /// arbitrary-precision fallback.
    #[inline]
    #[doc(hidden)]
    pub fn exact_rational_det3_word_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
    ) -> Option<RealSign> {
        let [ax, ay, az, _] = Self::exact_rational_homogeneous_point3_i128(a)?;
        let [bx, by, bz, _] = Self::exact_rational_homogeneous_point3_i128(b)?;
        let [cx, cy, cz, _] = Self::exact_rational_homogeneous_point3_i128(c)?;
        let determinant =
            Self::checked_det3_i128([[ax, ay, az], [bx, by, bz], [cx, cy, cz]])?;
        crate::trace_dispatch!("real", "det3_sign", "exact-rational-word");
        Some(match determinant.cmp(&0) {
            Ordering::Less => RealSign::Negative,
            Ordering::Equal => RealSign::Zero,
            Ordering::Greater => RealSign::Positive,
        })
    }

    /// Try to decide an affine 2D determinant sign with checked word arithmetic.
    ///
    /// Each exact-rational point may use unrelated coordinate denominators.
    /// Values that do not fit the homogeneous `i128` representation return
    /// `None` for the arbitrary-precision fallback.
    #[inline]
    #[doc(hidden)]
    pub fn exact_rational_affine_det2_word_sign(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
    ) -> Option<RealSign> {
        AffineDet2ExactWordFilter::from_reals(a, b)?.sign(c)
    }

    /// Try to decide an affine 3D determinant sign with checked word arithmetic.
    ///
    /// Each exact-rational point may use unrelated coordinate denominators.
    /// Values that do not fit the homogeneous `i128` representation return
    /// `None` for the arbitrary-precision fallback.
    #[inline]
    #[doc(hidden)]
    pub fn exact_rational_affine_det3_word_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
    ) -> Option<RealSign> {
        AffineDet3ExactWordFilter::from_reals(a, b, c)?.sign(d)
    }

    /// Try to certify the sign of `a*x + b*y + c*z + d` without constructing
    /// an exact expression tree.
    ///
    /// This succeeds only when every coefficient and point coordinate has an
    /// exact dyadic `f64` view and the conservative floating error bound
    /// separates the result from zero. All other cases return `None` for exact
    /// fallback.
    #[inline]
    pub fn certified_linear_form3_sign(
        coefficients: [&Real; 4],
        point: [&Real; 3],
    ) -> Option<RealSign> {
        // Reject an ineligible query before rechecking the fixed plane. This
        // is the common fallback case for exact constructions that generate
        // rational points with non-dyadic denominators.
        let [x, y, z] = Self::exact_dyadic_f64(point)?;
        let [a, b, c, d] = Self::exact_dyadic_f64(coefficients)?;
        Self::certified_linear_form3_sign_f64([a, b, c, d], [x, y, z])
    }

    /// Try to certify a rational homogeneous four-term linear-form sign.
    ///
    /// Inconclusive conversion or error bounds return `None` for exact
    /// fallback.
    #[inline]
    #[doc(hidden)]
    pub fn certified_rational_linear_form4_sign(
        coefficients: [&Real; 4],
        point: [&Rational; 4],
    ) -> Option<RealSign> {
        RationalLinearForm4Filter::from_reals(coefficients)?.sign_rationals(point)
    }

    /// Try to certify the orientation of three exact-rational 2D points.
    ///
    /// Inconclusive conversion or error bounds return `None` for exact
    /// fallback.
    #[inline]
    #[doc(hidden)]
    pub fn certified_rational_line2_sign(
        from: [&Real; 2],
        to: [&Real; 2],
        point: [&Real; 2],
    ) -> Option<RealSign> {
        RationalLine2Filter::from_reals(from, to)?.sign_reals(point)
    }

    #[inline]
    fn exact_rational_homogeneous_point2_i128(point: [&Real; 2]) -> Option<[i128; 3]> {
        let x = point[0].exact_rational_ref()?;
        let y = point[1].exact_rational_ref()?;
        let x_denominator = i128::try_from(x.denominator().to_u128()?).ok()?;
        let y_denominator = i128::try_from(y.denominator().to_u128()?).ok()?;
        let x_numerator = Self::exact_rational_numerator_i128(x)?;
        let y_numerator = Self::exact_rational_numerator_i128(y)?;
        Some([
            x_numerator.checked_mul(y_denominator)?,
            y_numerator.checked_mul(x_denominator)?,
            x_denominator.checked_mul(y_denominator)?,
        ])
    }

    #[inline]
    fn exact_rational_homogeneous_point3_i128(point: [&Real; 3]) -> Option<[i128; 4]> {
        let x = point[0].exact_rational_ref()?;
        let y = point[1].exact_rational_ref()?;
        let z = point[2].exact_rational_ref()?;
        let x_denominator = i128::try_from(x.denominator().to_u128()?).ok()?;
        let y_denominator = i128::try_from(y.denominator().to_u128()?).ok()?;
        let z_denominator = i128::try_from(z.denominator().to_u128()?).ok()?;
        let yz_denominator = y_denominator.checked_mul(z_denominator)?;
        let xz_denominator = x_denominator.checked_mul(z_denominator)?;
        let xy_denominator = x_denominator.checked_mul(y_denominator)?;
        Some([
            Self::exact_rational_numerator_i128(x)?.checked_mul(yz_denominator)?,
            Self::exact_rational_numerator_i128(y)?.checked_mul(xz_denominator)?,
            Self::exact_rational_numerator_i128(z)?.checked_mul(xy_denominator)?,
            x_denominator.checked_mul(yz_denominator)?,
        ])
    }

    #[inline]
    fn exact_rational_numerator_i128(value: &Rational) -> Option<i128> {
        let magnitude = i128::try_from(value.numerator().to_u128()?).ok()?;
        match value.sign() {
            Sign::Plus => Some(magnitude),
            Sign::Minus => magnitude.checked_neg(),
            Sign::NoSign => Some(0),
        }
    }

    #[inline]
    fn checked_det3_i128(rows: [[i128; 3]; 3]) -> Option<i128> {
        let positive_a = rows[0][0]
            .checked_mul(rows[1][1])?
            .checked_mul(rows[2][2])?;
        let positive_b = rows[0][1]
            .checked_mul(rows[1][2])?
            .checked_mul(rows[2][0])?;
        let positive_c = rows[0][2]
            .checked_mul(rows[1][0])?
            .checked_mul(rows[2][1])?;
        let negative_a = rows[0][2]
            .checked_mul(rows[1][1])?
            .checked_mul(rows[2][0])?;
        let negative_b = rows[0][1]
            .checked_mul(rows[1][0])?
            .checked_mul(rows[2][2])?;
        let negative_c = rows[0][0]
            .checked_mul(rows[1][2])?
            .checked_mul(rows[2][1])?;
        positive_a
            .checked_add(positive_b)?
            .checked_add(positive_c)?
            .checked_sub(negative_a)?
            .checked_sub(negative_b)?
            .checked_sub(negative_c)
    }

    #[inline]
    fn certified_linear_form3_sign_f64(
        coefficients: [f64; 4],
        point: [f64; 3],
    ) -> Option<RealSign> {
        Self::certified_linear_form3_sign_f64_with_input_error(
            coefficients,
            point,
            [0.0; 3],
        )
    }

    #[inline]
    fn exact_rational_real_f64_with_error(value: &Real) -> Option<(f64, f64)> {
        let rational = value.exact_rational_ref()?;
        debug_assert!(value.computable.is_none());
        if rational.has_relative_f64_filter_view() {
            // Direct Rational conversion canonicalizes lazy ratios and learns
            // dyadic shape on every attempt. Its success therefore cannot
            // appear after an earlier generic-cache fallback for this
            // immutable rational: any existing exact-rational `Real` cache
            // was seeded by the same bounded direct route.
            crate::trace_dispatch!(
                "real",
                "rational-relative-filter-view",
                "retained"
            );
            return Self::rational_approximation_with_error(
                value.to_f64_lossy()?,
                rational.is_zero(),
            );
        }
        Self::establish_exact_rational_real_f64_with_error(value, rational)
    }

    #[inline(never)]
    fn establish_exact_rational_real_f64_with_error(
        value: &Real,
        rational: &Rational,
    ) -> Option<(f64, f64)> {
        // Establish the same direct Rational conversion bound used before
        // consulting `Real`'s scalar-local approximation cache. The first
        // successful proof installs that directly bounded value; every later
        // call may then consume the cached view as predicate input.
        let approximation = rational.to_f64_lossy()?;
        let certified =
            Self::rational_approximation_with_error(approximation, rational.is_zero())?;
        rational.mark_relative_f64_filter_view();
        crate::trace_dispatch!(
            "real",
            "rational-relative-filter-view",
            "established"
        );
        value
            .primitive_approx_cache
            .set(PrimitiveApproxCache::F64(Some(approximation)));
        Some(certified)
    }

    #[inline]
    fn rational_approximation_with_error(
        approximation: f64,
        exact_zero: bool,
    ) -> Option<(f64, f64)> {
        if !approximation.is_finite() {
            return None;
        }
        if approximation == 0.0 {
            return exact_zero.then_some((0.0, 0.0));
        }

        // The direct rational route rounds the exact ratio to nearest,
        // using exact quotient rounding when independent limb conversions
        // could round twice. Use a conservative 32-epsilon relative radius.
        // Requiring the radius itself to remain normal excludes the
        // underflow-sensitive cases from this relative filter.
        let error =
            approximation.abs() * (32.0 * f64::EPSILON);
        error.is_normal().then_some((approximation, error))
    }

    #[inline]
    fn rational_f64_for_relative_filter(value: &Rational) -> Option<f64> {
        // Four-term filters consume only the proved relative conversion bound;
        // their shared normalizer rejects every exponent span that could make
        // a nonzero product subnormal. Interval filters call the wrapper above
        // to additionally require a representable absolute-error radius.
        let approximation = value.to_f64_lossy()?;
        if !approximation.is_finite() {
            return None;
        }
        if approximation == 0.0 {
            return value.is_zero().then_some(0.0);
        }
        approximation.is_normal().then_some(approximation)
    }

    #[inline]
    fn certified_linear_form3_sign_f64_with_input_error(
        coefficients: [f64; 4],
        point: [f64; 3],
        point_error: [f64; 3],
    ) -> Option<RealSign> {
        let [a, b, c, d] = coefficients;
        let [x, y, z] = point;
        let [x_error, y_error, z_error] = point_error;
        let ax = Self::normal_product_f64(a, x)?;
        let by = Self::normal_product_f64(b, y)?;
        let cz = Self::normal_product_f64(c, z)?;
        let ab = Self::normal_add_f64(ax, by)?;
        let abc = Self::normal_add_f64(ab, cz)?;
        let value = Self::normal_add_f64(abc, d)?;

        let magnitude_sum = Self::normal_add_f64(
            Self::normal_add_f64(Self::normal_add_f64(ax.abs(), by.abs())?, cz.abs())?,
            d.abs(),
        )?;

        // Four rounded products (the constant is multiplication by one) and
        // three rounded additions are bounded by a gamma_7-style absolute
        // term sum. Eight machine epsilons deliberately cover conversion from
        // the computed product magnitudes to the exact magnitudes as well.
        const ERROR_FACTOR: f64 = 8.0 * f64::EPSILON;
        let arithmetic_error =
            Self::normal_product_f64(ERROR_FACTOR, magnitude_sum)?;
        let input_error = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(a.abs(), x_error)?,
                Self::normal_product_f64(b.abs(), y_error)?,
            )?,
            Self::normal_product_f64(c.abs(), z_error)?,
        )?;
        let error_bound =
            Self::normal_add_f64(arithmetic_error, input_error)?;
        if value > error_bound {
            Some(RealSign::Positive)
        } else if -value > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    #[inline(always)]
    fn rational_linear_form4_value_with_error_f64(
        coefficients: [f64; 4],
        point: [f64; 4],
    ) -> Option<(f64, f64)> {
        let products = [
            coefficients[0] * point[0],
            coefficients[1] * point[1],
            coefficients[2] * point[2],
            coefficients[3] * point[3],
        ];
        const MIN_NORMAL_MAGNITUDE_BITS: u64 =
            f64::MIN_POSITIVE.to_bits();
        const INFINITY_MAGNITUDE_BITS: u64 = f64::INFINITY.to_bits();
        const NORMAL_MAGNITUDE_RANGE: u64 =
            INFINITY_MAGNITUDE_BITS - MIN_NORMAL_MAGNITUDE_BITS;
        // Preparation scales both vectors by exact positive powers of two and
        // keeps every nonzero input lane normal. Products and intermediate
        // sums may nevertheless underflow when the two vectors have a large
        // combined exponent span; the absolute floor below covers every such
        // rounded product/sum instead of rejecting unrelated safe lane pairs.
        let magnitude_sum = products[0].abs()
            + products[1].abs()
            + products[2].abs()
            + products[3].abs();
        let value =
            ((products[0] + products[1]) + products[2]) + products[3];

        // Each rational conversion is bounded by 32 eps. For one normal product,
        // coefficient and point conversion therefore contribute at most
        // (64 eps + 1024 eps^2) times its magnitude. Four rounded products,
        // the magnitude accumulation, and the value accumulation remain below
        // another 18 eps. A single 82-eps radius covers all of these errors
        // while avoiding per-lane interval arithmetic in this hot filter. The
        // absolute floor covers at most four underflowing products and the
        // seven sum operations with margin; it is too small to affect a normal
        // relative bound outside that boundary.
        const ERROR_FACTOR: f64 = 82.0 * f64::EPSILON;
        const UNDERFLOW_ERROR_FLOOR: f64 =
            16.0 * f64::MIN_POSITIVE;
        let error_bound = ERROR_FACTOR * magnitude_sum + UNDERFLOW_ERROR_FLOOR;
        let error_magnitude_bits =
            error_bound.to_bits() & i64::MAX as u64;
        if error_magnitude_bits
            .wrapping_sub(MIN_NORMAL_MAGNITUDE_BITS)
            >= NORMAL_MAGNITUDE_RANGE
        {
            return None;
        }
        Some((value, error_bound))
    }

    #[inline]
    fn certified_rational_linear_form4_sign_f64(
        coefficients: [f64; 4],
        point: [f64; 4],
    ) -> Option<RealSign> {
        let (value, error_bound) =
            Self::rational_linear_form4_value_with_error_f64(coefficients, point)?;
        if value > error_bound {
            Some(RealSign::Positive)
        } else if -value > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    fn normalize_rational_linear_form4_values(
        mut values: [f64; 4],
    ) -> Option<[f64; 4]> {
        const EXPONENT_MASK: u64 = 0x7ff0_0000_0000_0000;
        const MIN_NORMAL_MAGNITUDE_BITS: u64 =
            f64::MIN_POSITIVE.to_bits();
        let max_magnitude_bits = values
            .iter()
            .map(|value| value.to_bits() & i64::MAX as u64)
            .max()
            .unwrap_or(0);
        if max_magnitude_bits == 0 {
            return Some(values);
        }
        let scale_bits = max_magnitude_bits & EXPONENT_MASK;
        if scale_bits == 0 || scale_bits == EXPONENT_MASK {
            return None;
        }
        // Normal reciprocals have biased exponent 2046 - E; the largest scale
        // has the lone exact subnormal reciprocal 2^-1023.
        let inverse_scale_bits = ((2046_u64 << 52) - scale_bits).max(1_u64 << 51);
        let inverse_scale = f64::from_bits(inverse_scale_bits);
        for value in &mut values {
            let was_nonzero = value.to_bits() << 1 != 0;
            *value *= inverse_scale;
            let magnitude_bits =
                value.to_bits() & i64::MAX as u64;
            if was_nonzero
                && magnitude_bits < MIN_NORMAL_MAGNITUDE_BITS
            {
                return None;
            }
        }
        Some(values)
    }

    #[inline]
    fn certified_rational_line2_sign_f64(
        from: [f64; 2],
        from_errors: [f64; 2],
        to: [f64; 2],
        to_errors: [f64; 2],
        point: [f64; 2],
        point_errors: [f64; 2],
    ) -> Option<RealSign> {
        let (direction, direction_errors) = Self::rational_line2_direction_f64(
            from,
            from_errors,
            to,
            to_errors,
        )?;
        Self::certified_rational_line2_sign_from_direction_f64(
            from,
            from_errors,
            direction,
            direction_errors,
            point,
            point_errors,
        )
    }

    #[inline]
    fn rational_line2_direction_f64(
        from: [f64; 2],
        from_errors: [f64; 2],
        to: [f64; 2],
        to_errors: [f64; 2],
    ) -> Option<([f64; 2], [f64; 2])> {
        let (x, x_error) = Self::difference_f64_with_error(
            to[0],
            to_errors[0],
            from[0],
            from_errors[0],
        )?;
        let (y, y_error) = Self::difference_f64_with_error(
            to[1],
            to_errors[1],
            from[1],
            from_errors[1],
        )?;
        Some(([x, y], [x_error, y_error]))
    }

    #[inline]
    fn certified_rational_line2_sign_from_direction_f64(
        from: [f64; 2],
        from_errors: [f64; 2],
        direction: [f64; 2],
        direction_errors: [f64; 2],
        point: [f64; 2],
        point_errors: [f64; 2],
    ) -> Option<RealSign> {
        let (apx, apx_error) = Self::difference_f64_with_error(
            point[0],
            point_errors[0],
            from[0],
            from_errors[0],
        )?;
        let (apy, apy_error) = Self::difference_f64_with_error(
            point[1],
            point_errors[1],
            from[1],
            from_errors[1],
        )?;
        let (left, left_error) = Self::product_f64_with_error(
            direction[0],
            direction_errors[0],
            apy,
            apy_error,
        )?;
        let (right, right_error) = Self::product_f64_with_error(
            direction[1],
            direction_errors[1],
            apx,
            apx_error,
        )?;
        let (value, error) = Self::difference_f64_with_error(
            left,
            left_error,
            right,
            right_error,
        )?;
        if value > error {
            Some(RealSign::Positive)
        } else if -value > error {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    #[inline]
    fn difference_f64_with_error(
        left: f64,
        left_error: f64,
        right: f64,
        right_error: f64,
    ) -> Option<(f64, f64)> {
        let value = Self::normal_add_f64(left, -right)?;
        let magnitude =
            Self::normal_add_f64(left.abs(), right.abs())?;
        let rounding = Self::normal_product_f64(
            4.0 * f64::EPSILON,
            magnitude,
        )?;
        let input = Self::normal_add_f64(left_error, right_error)?;
        Some((value, Self::normal_add_f64(rounding, input)?))
    }

    #[inline]
    fn product_f64_with_error(
        left: f64,
        left_error: f64,
        right: f64,
        right_error: f64,
    ) -> Option<(f64, f64)> {
        let value = Self::normal_product_f64(left, right)?;
        let left_and_error =
            Self::normal_add_f64(left.abs(), left_error)?;
        let propagated = Self::normal_add_f64(
            Self::normal_product_f64(left_and_error, right_error)?,
            Self::normal_product_f64(right.abs(), left_error)?,
        )?;
        let rounding = Self::normal_product_f64(
            4.0 * f64::EPSILON,
            value.abs(),
        )?;
        Some((
            value,
            Self::normal_add_f64(propagated, rounding)?,
        ))
    }

    /// Try to certify the sign of the affine 2x2 determinant
    /// `(b - a) x (c - a)` without constructing an exact determinant.
    ///
    /// This filter accepts `Real` coordinates and succeeds only when every
    /// coordinate has an exactly representable primitive view and a
    /// conservative floating error bound separates the determinant from zero.
    /// Every other case returns `None` so callers can retain their existing
    /// exact or bounded-refinement path.
    #[inline]
    pub fn certified_affine_det2_sign(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
    ) -> Option<RealSign> {
        let [cx, cy, bx, by, ax, ay] = Self::exact_dyadic_f64([
            c[0], c[1], b[0], b[1], a[0], a[1],
        ])?;
        Self::certified_affine_det2_sign_f64([ax, ay], [bx, by], [cx, cy])
    }

    /// Certify an affine 2x2 determinant from retained exact-dyadic
    /// binary64 coordinates.
    ///
    /// Callers must have obtained every coordinate through a lossless exact
    /// dyadic conversion such as [`Real::to_f64_exact_dyadic`]. The same
    /// conservative roundoff bound as [`Self::certified_affine_det2_sign`] is
    /// applied, and an inconclusive determinant returns `None`.
    #[inline]
    #[doc(hidden)]
    pub fn certified_affine_det2_sign_exact_dyadic_f64(
        a: [f64; 2],
        b: [f64; 2],
        c: [f64; 2],
    ) -> Option<RealSign> {
        Self::certified_affine_det2_sign_f64(a, b, c)
    }

    #[inline]
    fn certified_affine_det2_sign_f64(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<RealSign> {
        let [ax, ay] = a;
        let [bx, by] = b;
        let abx = bx - ax;
        let aby = by - ay;
        if !Self::normal_or_zero_f64(abx) || !Self::normal_or_zero_f64(aby) {
            return None;
        }
        Self::certified_affine_det2_sign_from_direction_f64([ax, ay], [abx, aby], c)
    }

    #[inline]
    fn certified_affine_det2_signs_f64(
        a: [f64; 2],
        b: [f64; 2],
        points: [[f64; 2]; 2],
    ) -> (Option<RealSign>, Option<RealSign>) {
        let [ax, ay] = a;
        let [bx, by] = b;
        let abx = bx - ax;
        let aby = by - ay;
        if !Self::normal_or_zero_f64(abx) || !Self::normal_or_zero_f64(aby) {
            return (None, None);
        }
        let direction = [abx, aby];
        (
            Self::certified_affine_det2_sign_from_direction_f64(a, direction, points[0]),
            Self::certified_affine_det2_sign_from_direction_f64(a, direction, points[1]),
        )
    }

    #[inline]
    fn certified_affine_det2_sign_from_direction_f64(
        a: [f64; 2],
        direction: [f64; 2],
        c: [f64; 2],
    ) -> Option<RealSign> {
        let [ax, ay] = a;
        let [abx, aby] = direction;
        let [cx, cy] = c;
        let acx = cx - ax;
        let acy = cy - ay;
        if !Self::normal_or_zero_f64(acx) || !Self::normal_or_zero_f64(acy) {
            return None;
        }

        let left = abx * acy;
        let right = aby * acx;
        let det = left - right;
        let magnitude_sum = left.abs() + right.abs();
        if !Self::normal_or_zero_f64(magnitude_sum) {
            return None;
        }

        // Three rounded operations contribute to each product-difference
        // decision. This is the conservative one-branch determinant bound used
        // by adaptive robust-predicate filters, with an absolute product sum.
        // Once that bound is normal it also dominates the absolute rounding
        // error of any subnormal product or difference, so those intermediates
        // need no separate classification. An overflowed product makes the
        // magnitude non-normal above.
        const THETA: f64 = 3.330_669_062_177_372_2e-16;
        let error_bound = THETA * magnitude_sum;
        if magnitude_sum != 0.0 && !error_bound.is_normal() {
            return None;
        }
        if det > error_bound {
            Some(RealSign::Positive)
        } else if -det > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    /// Try to certify the sign of the affine 3x3 determinant formed by four
    /// exact `Real` points without constructing the exact determinant.
    ///
    /// As with [`Self::certified_affine_det2_sign`], success requires exact
    /// primitive views and a conservative error bound. `None` leaves the
    /// caller's exact or bounded-refinement path fully intact.
    #[inline]
    pub fn certified_affine_det3_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
    ) -> Option<RealSign> {
        let [dx, dy, dz, cx, cy, cz, bx, by, bz, ax, ay, az] = Self::exact_dyadic_f64([
            d[0], d[1], d[2], c[0], c[1], c[2], b[0], b[1], b[2], a[0], a[1], a[2],
        ])?;
        Self::certified_affine_det3_sign_f64(
            [ax, ay, az],
            [bx, by, bz],
            [cx, cy, cz],
            [dx, dy, dz],
        )
    }

    #[inline]
    fn certified_affine_det3_sign_f64(
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        d: [f64; 3],
    ) -> Option<RealSign> {
        let [ax, ay, az] = a;
        let [bx, by, bz] = b;
        let [cx, cy, cz] = c;
        let [dx, dy, dz] = d;

        let adx = ax - dx;
        let bdx = bx - dx;
        let cdx = cx - dx;
        let ady = ay - dy;
        let bdy = by - dy;
        let cdy = cy - dy;
        let adz = az - dz;
        let bdz = bz - dz;
        let cdz = cz - dz;
        if ![adx, bdx, cdx, ady, bdy, cdy, adz, bdz, cdz]
            .into_iter()
            .all(Self::normal_or_zero_f64)
        {
            return None;
        }

        let bdxcdy = Self::normal_product_f64(bdx, cdy)?;
        let cdxbdy = Self::normal_product_f64(cdx, bdy)?;
        let cdxady = Self::normal_product_f64(cdx, ady)?;
        let adxcdy = Self::normal_product_f64(adx, cdy)?;
        let adxbdy = Self::normal_product_f64(adx, bdy)?;
        let bdxady = Self::normal_product_f64(bdx, ady)?;
        let bc = bdxcdy - cdxbdy;
        let ca = cdxady - adxcdy;
        let ab = adxbdy - bdxady;
        let adet = Self::normal_product_f64(adz, bc)?;
        let bdet = Self::normal_product_f64(bdz, ca)?;
        let cdet = Self::normal_product_f64(cdz, ab)?;
        let det_ab = adet + bdet;
        let det = det_ab + cdet;
        let permanent_a =
            Self::normal_product_f64(bdxcdy.abs() + cdxbdy.abs(), adz.abs())?;
        let permanent_b =
            Self::normal_product_f64(cdxady.abs() + adxcdy.abs(), bdz.abs())?;
        let permanent_c =
            Self::normal_product_f64(adxbdy.abs() + bdxady.abs(), cdz.abs())?;
        let permanent_ab = permanent_a + permanent_b;
        let permanent = permanent_ab + permanent_c;
        if [
            bdxcdy,
            cdxbdy,
            cdxady,
            adxcdy,
            adxbdy,
            bdxady,
            bc,
            ca,
            ab,
            adet,
            bdet,
            cdet,
            det_ab,
            det,
            permanent_a,
            permanent_b,
            permanent_c,
            permanent_ab,
            permanent,
        ]
        .into_iter()
        .any(|value| !Self::normal_or_zero_f64(value))
        {
            return None;
        }

        const EPSILON: f64 = 1.110_223_024_625_156_5e-16;
        const ERROR_FACTOR: f64 = (7.0 + 56.0 * EPSILON) * EPSILON;
        let error_bound = ERROR_FACTOR * permanent;
        if permanent != 0.0 && !error_bound.is_normal() {
            return None;
        }
        if det > error_bound {
            Some(RealSign::Positive)
        } else if -det > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    /// Try to certify the sign of the translated in-circle determinant for
    /// four exact `Real` points without constructing its lifted polynomial.
    ///
    /// This is a proof shortcut only: coordinates must have exact primitive
    /// views, every intermediate must avoid overflow and underflow, and the
    /// determinant must clear a conservative rounding-error bound. All other
    /// inputs return `None` for the caller's exact fallback.
    #[inline]
    pub fn certified_incircle2_sign(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
        d: [&Real; 2],
    ) -> Option<RealSign> {
        Self::certified_incircle2d_sign(a, b, c, d)
    }

    #[inline]
    fn certified_incircle2d_sign(
        a: [&Real; 2],
        b: [&Real; 2],
        c: [&Real; 2],
        d: [&Real; 2],
    ) -> Option<RealSign> {
        let [dx, dy, cx, cy, bx, by, ax, ay] = Self::exact_dyadic_f64([
            d[0], d[1], c[0], c[1], b[0], b[1], a[0], a[1],
        ])?;
        Self::certified_incircle2d_sign_f64([ax, ay], [bx, by], [cx, cy], [dx, dy])
    }

    #[inline]
    fn certified_incircle2d_sign_f64(
        a: [f64; 2],
        b: [f64; 2],
        c: [f64; 2],
        d: [f64; 2],
    ) -> Option<RealSign> {
        let [ax, ay] = a;
        let [bx, by] = b;
        let [cx, cy] = c;
        let [dx, dy] = d;

        let adx = ax - dx;
        let bdx = bx - dx;
        let cdx = cx - dx;
        let ady = ay - dy;
        let bdy = by - dy;
        let cdy = cy - dy;
        if [adx, bdx, cdx, ady, bdy, cdy]
            .into_iter()
            .any(|value| !Self::normal_or_zero_f64(value))
        {
            return None;
        }

        let bdxcdy = Self::normal_product_f64(bdx, cdy)?;
        let cdxbdy = Self::normal_product_f64(cdx, bdy)?;
        let cdxady = Self::normal_product_f64(cdx, ady)?;
        let adxcdy = Self::normal_product_f64(adx, cdy)?;
        let adxbdy = Self::normal_product_f64(adx, bdy)?;
        let bdxady = Self::normal_product_f64(bdx, ady)?;

        let adx2 = Self::normal_product_f64(adx, adx)?;
        let ady2 = Self::normal_product_f64(ady, ady)?;
        let bdx2 = Self::normal_product_f64(bdx, bdx)?;
        let bdy2 = Self::normal_product_f64(bdy, bdy)?;
        let cdx2 = Self::normal_product_f64(cdx, cdx)?;
        let cdy2 = Self::normal_product_f64(cdy, cdy)?;
        let alift = adx2 + ady2;
        let blift = bdx2 + bdy2;
        let clift = cdx2 + cdy2;

        let bc = bdxcdy - cdxbdy;
        let ca = cdxady - adxcdy;
        let ab = adxbdy - bdxady;
        let adet = Self::normal_product_f64(alift, bc)?;
        let bdet = Self::normal_product_f64(blift, ca)?;
        let cdet = Self::normal_product_f64(clift, ab)?;
        let det_ab = adet + bdet;
        let det = det_ab + cdet;

        let permanent_a =
            Self::normal_product_f64(bdxcdy.abs() + cdxbdy.abs(), alift)?;
        let permanent_b =
            Self::normal_product_f64(cdxady.abs() + adxcdy.abs(), blift)?;
        let permanent_c =
            Self::normal_product_f64(adxbdy.abs() + bdxady.abs(), clift)?;
        let permanent_ab = permanent_a + permanent_b;
        let permanent = permanent_ab + permanent_c;
        if [
            alift,
            blift,
            clift,
            bc,
            ca,
            ab,
            det_ab,
            det,
            permanent_ab,
            permanent,
        ]
        .into_iter()
        .any(|value| !Self::normal_or_zero_f64(value))
        {
            return None;
        }

        const EPSILON: f64 = 1.110_223_024_625_156_5e-16;
        const ERROR_FACTOR: f64 = (10.0 + 96.0 * EPSILON) * EPSILON;
        let error_bound = ERROR_FACTOR * permanent;
        if permanent != 0.0 && !error_bound.is_normal() {
            return None;
        }
        if det > error_bound {
            Some(RealSign::Positive)
        } else if -det > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    /// Try to certify the sign of the translated in-sphere determinant for
    /// five exact `Real` points without constructing its lifted polynomial.
    ///
    /// Primitive arithmetic is used only when it is an exact-input,
    /// range-checked proof shortcut with a conservative rounding-error bound.
    /// Uncertain, non-dyadic, overflowing, and underflowing cases return `None`.
    #[inline]
    pub fn certified_insphere3_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
        e: [&Real; 3],
    ) -> Option<RealSign> {
        Self::certified_insphere3d_sign(a, b, c, d, e)
    }

    #[inline]
    fn certified_insphere3d_sign(
        a: [&Real; 3],
        b: [&Real; 3],
        c: [&Real; 3],
        d: [&Real; 3],
        e: [&Real; 3],
    ) -> Option<RealSign> {
        let [ex, ey, ez, dx, dy, dz, cx, cy, cz, bx, by, bz, ax, ay, az] =
            Self::exact_dyadic_f64([
                e[0], e[1], e[2], d[0], d[1], d[2], c[0], c[1], c[2], b[0], b[1], b[2],
                a[0], a[1], a[2],
            ])?;
        Self::certified_insphere3d_sign_f64(
            [ax, ay, az],
            [bx, by, bz],
            [cx, cy, cz],
            [dx, dy, dz],
            [ex, ey, ez],
        )
    }

    #[inline]
    fn certified_insphere3d_sign_f64(
        a: [f64; 3],
        b: [f64; 3],
        c: [f64; 3],
        d: [f64; 3],
        e: [f64; 3],
    ) -> Option<RealSign> {
        let [ax, ay, az] = a;
        let [bx, by, bz] = b;
        let [cx, cy, cz] = c;
        let [dx, dy, dz] = d;
        let [ex, ey, ez] = e;

        let aex = ax - ex;
        let bex = bx - ex;
        let cex = cx - ex;
        let dex = dx - ex;
        let aey = ay - ey;
        let bey = by - ey;
        let cey = cy - ey;
        let dey = dy - ey;
        let aez = az - ez;
        let bez = bz - ez;
        let cez = cz - ez;
        let dez = dz - ez;
        if [aex, bex, cex, dex, aey, bey, cey, dey, aez, bez, cez, dez]
            .into_iter()
            .any(|value| !Self::normal_or_zero_f64(value))
        {
            return None;
        }

        let aexbey = Self::normal_product_f64(aex, bey)?;
        let bexaey = Self::normal_product_f64(bex, aey)?;
        let bexcey = Self::normal_product_f64(bex, cey)?;
        let cexbey = Self::normal_product_f64(cex, bey)?;
        let cexdey = Self::normal_product_f64(cex, dey)?;
        let dexcey = Self::normal_product_f64(dex, cey)?;
        let dexaey = Self::normal_product_f64(dex, aey)?;
        let aexdey = Self::normal_product_f64(aex, dey)?;
        let aexcey = Self::normal_product_f64(aex, cey)?;
        let cexaey = Self::normal_product_f64(cex, aey)?;
        let bexdey = Self::normal_product_f64(bex, dey)?;
        let dexbey = Self::normal_product_f64(dex, bey)?;
        let ab = Self::normal_add_f64(aexbey, -bexaey)?;
        let bc = Self::normal_add_f64(bexcey, -cexbey)?;
        let cd = Self::normal_add_f64(cexdey, -dexcey)?;
        let da = Self::normal_add_f64(dexaey, -aexdey)?;
        let ac = Self::normal_add_f64(aexcey, -cexaey)?;
        let bd = Self::normal_add_f64(bexdey, -dexbey)?;

        let abc = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(aez, bc)?,
                -Self::normal_product_f64(bez, ac)?,
            )?,
            Self::normal_product_f64(cez, ab)?,
        )?;
        let bcd = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(bez, cd)?,
                -Self::normal_product_f64(cez, bd)?,
            )?,
            Self::normal_product_f64(dez, bc)?,
        )?;
        let cda = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(cez, da)?,
                Self::normal_product_f64(dez, ac)?,
            )?,
            Self::normal_product_f64(aez, cd)?,
        )?;
        let dab = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(dez, ab)?,
                Self::normal_product_f64(aez, bd)?,
            )?,
            Self::normal_product_f64(bez, da)?,
        )?;

        let alift = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(aex, aex)?,
                Self::normal_product_f64(aey, aey)?,
            )?,
            Self::normal_product_f64(aez, aez)?,
        )?;
        let blift = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(bex, bex)?,
                Self::normal_product_f64(bey, bey)?,
            )?,
            Self::normal_product_f64(bez, bez)?,
        )?;
        let clift = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(cex, cex)?,
                Self::normal_product_f64(cey, cey)?,
            )?,
            Self::normal_product_f64(cez, cez)?,
        )?;
        let dlift = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(dex, dex)?,
                Self::normal_product_f64(dey, dey)?,
            )?,
            Self::normal_product_f64(dez, dez)?,
        )?;

        let det = Self::normal_add_f64(
            Self::normal_add_f64(
                Self::normal_product_f64(dlift, abc)?,
                -Self::normal_product_f64(clift, dab)?,
            )?,
            Self::normal_add_f64(
                Self::normal_product_f64(blift, cda)?,
                -Self::normal_product_f64(alift, bcd)?,
            )?,
        )?;

        let permanent_a = Self::normal_product_f64(
            Self::normal_add_f64(
                Self::normal_add_f64(
                    Self::normal_product_f64(
                        Self::normal_add_f64(cexdey.abs(), dexcey.abs())?,
                        bez.abs(),
                    )?,
                    Self::normal_product_f64(
                        Self::normal_add_f64(dexbey.abs(), bexdey.abs())?,
                        cez.abs(),
                    )?,
                )?,
                Self::normal_product_f64(
                    Self::normal_add_f64(bexcey.abs(), cexbey.abs())?,
                    dez.abs(),
                )?,
            )?,
            alift,
        )?;
        let permanent_b = Self::normal_product_f64(
            Self::normal_add_f64(
                Self::normal_add_f64(
                    Self::normal_product_f64(
                        Self::normal_add_f64(dexaey.abs(), aexdey.abs())?,
                        cez.abs(),
                    )?,
                    Self::normal_product_f64(
                        Self::normal_add_f64(aexcey.abs(), cexaey.abs())?,
                        dez.abs(),
                    )?,
                )?,
                Self::normal_product_f64(
                    Self::normal_add_f64(cexdey.abs(), dexcey.abs())?,
                    aez.abs(),
                )?,
            )?,
            blift,
        )?;
        let permanent_c = Self::normal_product_f64(
            Self::normal_add_f64(
                Self::normal_add_f64(
                    Self::normal_product_f64(
                        Self::normal_add_f64(aexbey.abs(), bexaey.abs())?,
                        dez.abs(),
                    )?,
                    Self::normal_product_f64(
                        Self::normal_add_f64(bexdey.abs(), dexbey.abs())?,
                        aez.abs(),
                    )?,
                )?,
                Self::normal_product_f64(
                    Self::normal_add_f64(dexaey.abs(), aexdey.abs())?,
                    bez.abs(),
                )?,
            )?,
            clift,
        )?;
        let permanent_d = Self::normal_product_f64(
            Self::normal_add_f64(
                Self::normal_add_f64(
                    Self::normal_product_f64(
                        Self::normal_add_f64(bexcey.abs(), cexbey.abs())?,
                        aez.abs(),
                    )?,
                    Self::normal_product_f64(
                        Self::normal_add_f64(cexaey.abs(), aexcey.abs())?,
                        bez.abs(),
                    )?,
                )?,
                Self::normal_product_f64(
                    Self::normal_add_f64(aexbey.abs(), bexaey.abs())?,
                    cez.abs(),
                )?,
            )?,
            dlift,
        )?;
        let permanent = Self::normal_add_f64(
            Self::normal_add_f64(permanent_a, permanent_b)?,
            Self::normal_add_f64(permanent_c, permanent_d)?,
        )?;

        const EPSILON: f64 = 1.110_223_024_625_156_5e-16;
        const ERROR_FACTOR: f64 = (16.0 + 224.0 * EPSILON) * EPSILON;
        let error_bound = ERROR_FACTOR * permanent;
        if permanent != 0.0 && !error_bound.is_normal() {
            return None;
        }
        if det > error_bound {
            Some(RealSign::Positive)
        } else if -det > error_bound {
            Some(RealSign::Negative)
        } else {
            None
        }
    }

    #[inline]
    fn exact_dyadic_f64<const N: usize>(values: [&Real; N]) -> Option<[f64; N]> {
        let mut result = [0.0; N];
        for (index, value) in values.into_iter().enumerate() {
            result[index] = value.exact_dyadic_f64_cached()?;
        }
        Some(result)
    }

    #[inline]
    fn normal_or_zero_f64(value: f64) -> bool {
        value == 0.0 || value.is_normal()
    }

    #[inline]
    fn normal_product_f64(left: f64, right: f64) -> Option<f64> {
        let product = left * right;
        if !Self::normal_or_zero_f64(product)
            || (product == 0.0 && left != 0.0 && right != 0.0)
        {
            return None;
        }
        Some(product)
    }

    #[inline]
    fn normal_add_f64(left: f64, right: f64) -> Option<f64> {
        let sum = left + right;
        Self::normal_or_zero_f64(sum).then_some(sum)
    }

    /// Return `a * b + c`, preserving zero products before building the sum.
    pub fn mul_add(a: &Real, b: &Real, c: &Real) -> Real {
        let Some(product) = Self::product_term([a, b]) else {
            crate::trace_dispatch!("real", "product_sum", "mul-add-zero-product");
            return c.clone();
        };

        if c.definitely_zero() {
            crate::trace_dispatch!("real", "product_sum", "mul-add-zero-offset");
            return product;
        }

        crate::trace_dispatch!("real", "product_sum", "mul-add");
        &product + c
    }

    /// Return the pairwise product sum `sum(left[i] * right[i])`.
    pub fn sum_products(left: &[Real], right: &[Real]) -> Result<Real, Problem> {
        if left.len() != right.len() {
            return Err(Problem::ParseError);
        }

        match left.len() {
            0 => Ok(Real::zero()),
            1 => Ok(Self::product_term([&left[0], &right[0]]).unwrap_or_else(Real::zero)),
            2 => Ok(Self::dot2_refs([&left[0], &left[1]], [&right[0], &right[1]])),
            3 => Ok(Self::dot3_refs(
                [&left[0], &left[1], &left[2]],
                [&right[0], &right[1], &right[2]],
            )),
            4 => Ok(Self::dot4_refs(
                [&left[0], &left[1], &left[2], &left[3]],
                [&right[0], &right[1], &right[2], &right[3]],
            )),
            _ => {
                crate::trace_dispatch!("real", "product_sum", "sum-products-generic");
                let mut total = None;
                for (l, r) in left.iter().zip(right) {
                    let Some(term) = Self::product_term([l, r]) else {
                        continue;
                    };
                    total = Some(match total.take() {
                        Some(total) => &total + &term,
                        None => term,
                    });
                }
                Ok(total.unwrap_or_else(Real::zero))
            }
        }
    }

    /// Return `a * b - c * d`.
    ///
    /// Structurally identical products cancel exactly, including reversed
    /// factor order, without refining the factors.
    #[inline]
    pub fn diff_of_products(a: &Real, b: &Real, c: &Real, d: &Real) -> Real {
        if let (Some(a), Some(b), Some(c), Some(d)) = (
            a.exact_rational_ref(),
            b.exact_rational_ref(),
            c.exact_rational_ref(),
            d.exact_rational_ref(),
        ) {
            crate::trace_dispatch!("real", "product_sum", "diff-of-products-exact-rational");
            return Real::new(Rational::signed_product_sum(
                [true, false],
                [[a, b], [c, d]],
            ));
        }

        crate::trace_dispatch!("real", "product_sum", "diff-of-products");
        Self::signed_product_sum2([true, false], [[a, b], [c, d]])
    }

    /// Evaluate a polynomial in constant-first coefficient order.
    ///
    /// `coeffs = [c0, c1, c2]` evaluates as `c0 + c1*x + c2*x^2`.
    pub fn eval_poly(coeffs: &[Real], x: &Real) -> Real {
        let Some((last, rest)) = coeffs.split_last() else {
            crate::trace_dispatch!("real", "polynomial", "eval-poly-empty");
            return Real::zero();
        };

        if let Some(x) = x.exact_rational_ref() {
            if x.is_zero() {
                crate::trace_dispatch!("real", "polynomial", "eval-poly-zero-argument");
                return coeffs[0].clone();
            }
            if x.is_one() {
                crate::trace_dispatch!("real", "polynomial", "eval-poly-unit-argument");
                return Self::sum_refs(coeffs);
            }
            if coeffs.iter().all(|coeff| coeff.exact_rational_ref().is_some()) {
                crate::trace_dispatch!("real", "polynomial", "eval-poly-exact-rational");
                // Short polynomials benefit from the scalar kernels' native
                // arithmetic and retained products. Longer evaluations avoid
                // reducing every intermediate fraction independently.
                if coeffs.len() <= 5 {
                    let mut value = last.exact_rational_ref().unwrap().clone();
                    for coefficient in rest.iter().rev() {
                        value = &value * x + coefficient.exact_rational_ref().unwrap();
                    }
                    return Real::new(value);
                }
                return Real::new(Rational::eval_polynomial(
                    coeffs.iter().map(|coeff| {
                        coeff
                            .exact_rational_ref()
                            .expect("checked exact rational coefficients")
                    }),
                    x,
                ));
            }

            let mut power = Rational::one();
            let mut rational_value = Rational::zero();
            let mut symbolic_total = None::<Real>;

            for coeff in coeffs {
                if let Some(coeff) = coeff.exact_rational_ref() {
                    rational_value = &rational_value + &(coeff * &power);
                } else {
                    let term = coeff.scaled_by_rational(&power);
                    symbolic_total = Some(match symbolic_total.take() {
                        Some(total) => &total + &term,
                        None => term,
                    });
                }
                power = &power * x;
            }

            crate::trace_dispatch!("real", "polynomial", "eval-poly-rational-x-split");
            return match (symbolic_total, rational_value.sign()) {
                (Some(total), Sign::NoSign) => total,
                (Some(total), _) => &total + &Real::new(rational_value),
                (None, _) => Real::new(rational_value),
            };
        }

        if let [constant, linear, quadratic] = coeffs
            && coeffs.iter().any(|coeff| coeff.exact_rational_ref().is_none())
        {
            // Completing the square preserves the shared radical witness of
            // a represented quadratic root. Normalize before testing the
            // residual so a symbolic leading factor cannot hide exact zero.
            // Keep Horner for every nonzero or still-uncertified residual.
            // Checked division leaves zero/uncertified leading terms untouched.
            let twice_quadratic = Real::from(2_i8) * quadratic;
            let vertex = (-linear.clone()) / &twice_quadratic;
            let normalized_constant = constant / quadratic;
            if let (Ok(vertex), Ok(normalized_constant)) = (vertex, normalized_constant) {
                let offset = x - &vertex;
                let square = offset.make_computable(Computable::square);
                let residual = square - (&vertex * &vertex - normalized_constant);
                if residual.structural_facts().zero == ZeroKnowledge::Zero {
                    crate::trace_dispatch!("real", "polynomial", "eval-poly-completed-square");
                    return Real::zero();
                }
            }
        }

        // Long Horner chains make every multiplication request three more
        // guard bits from the complete suffix. Split even and odd powers over
        // a shared x^(2^k) ladder instead, bounding expression depth
        // logarithmically without materializing coefficient sub-vectors.
        const BALANCED_THRESHOLD: usize = 64;
        const HORNER_LEAF: usize = 8;
        if coeffs.len() >= BALANCED_THRESHOLD {
            fn balanced(
                coeffs: &[Real],
                offset: usize,
                stride: usize,
                count: usize,
                powers: &[Real],
                level: usize,
            ) -> Real {
                if count <= HORNER_LEAF {
                    let mut value = coeffs[offset + (count - 1) * stride].clone();
                    for index in (0..count - 1).rev() {
                        value = Real::mul_add(
                            &value,
                            &powers[level],
                            &coeffs[offset + index * stride],
                        );
                    }
                    return value;
                }

                let next_stride = stride * 2;
                let even = balanced(
                    coeffs,
                    offset,
                    next_stride,
                    count.div_ceil(2),
                    powers,
                    level + 1,
                );
                let odd = balanced(
                    coeffs,
                    offset + stride,
                    next_stride,
                    count / 2,
                    powers,
                    level + 1,
                );
                Real::mul_add(&odd, &powers[level], &even)
            }

            let mut powers = vec![x.clone()];
            let mut count = coeffs.len();
            while count > HORNER_LEAF {
                let previous = powers
                    .last()
                    .expect("a nonempty power ladder retains its last power");
                powers.push(previous * previous);
                count = count.div_ceil(2);
            }
            crate::trace_dispatch!("real", "polynomial", "eval-poly-balanced");
            return balanced(coeffs, 0, 1, coeffs.len(), &powers, 0);
        }

        crate::trace_dispatch!("real", "polynomial", "eval-poly-horner");
        rest.iter()
            .rev()
            .fold(last.clone(), |acc, coeff| Self::mul_add(&acc, x, coeff))
    }

    /// Evaluate a rational polynomial `num(x) / den(x)`.
    pub fn eval_rational_poly(
        num_coeffs: &[Real],
        den_coeffs: &[Real],
        x: &Real,
    ) -> Result<Real, Problem> {
        crate::trace_dispatch!("real", "polynomial", "eval-rational-poly");
        Self::eval_poly(num_coeffs, x) / Self::eval_poly(den_coeffs, x)
    }

    /// Return `sqrt(x*x + y*y) - x`, using the rationalized form when `x > 0`.
    pub fn hypot_minus(x: &Real, y: &Real) -> Result<Real, Problem> {
        if x.rational.is_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot-minus-zero-x");
            return Ok(y.abs());
        }
        if y.rational.is_zero() {
            return match x.operation_sign_if_known() {
                Some(Sign::Plus | Sign::NoSign) => {
                    crate::trace_dispatch!("real", "hypot", "hypot-minus-zero-y-nonnegative-x");
                    Ok(Real::zero())
                }
                Some(Sign::Minus) => {
                    crate::trace_dispatch!("real", "hypot", "hypot-minus-zero-y-negative-x");
                    Ok(-x - x)
                }
                None => {
                    crate::trace_dispatch!("real", "hypot", "hypot-minus-zero-y-generic");
                    Ok(x.abs() - x)
                }
            };
        }

        let hypot = Self::hypot2(x, y)?;
        if x.operation_sign_if_known() == Some(Sign::Plus) {
            crate::trace_dispatch!("real", "hypot", "hypot-minus-rationalized");
            let y_squared = y.clone().powi(BigInt::from(2_u8))?;
            return y_squared / (&hypot + x);
        }

        crate::trace_dispatch!("real", "hypot", "hypot-minus-generic");
        Ok(hypot - x)
    }

    /// Euclidean norm of a 2D vector, `sqrt(x*x + y*y)`.
    pub fn hypot2(x: &Real, y: &Real) -> Result<Real, Problem> {
        if x.definitely_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot2-zero-x");
            return Ok(y.abs());
        }
        if y.definitely_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot2-zero-y");
            return Ok(x.abs());
        }

        crate::trace_dispatch!("real", "hypot", "hypot2-dot-sqrt");
        Self::dot2_refs([x, y], [x, y]).sqrt()
    }

    /// Euclidean norm of a 3D vector, `sqrt(x*x + y*y + z*z)`.
    pub fn hypot3(x: &Real, y: &Real, z: &Real) -> Result<Real, Problem> {
        if x.definitely_zero() && y.definitely_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot3-zero-xy");
            return Ok(z.abs());
        }
        if x.definitely_zero() && z.definitely_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot3-zero-xz");
            return Ok(y.abs());
        }
        if y.definitely_zero() && z.definitely_zero() {
            crate::trace_dispatch!("real", "hypot", "hypot3-zero-yz");
            return Ok(x.abs());
        }

        crate::trace_dispatch!("real", "hypot", "hypot3-dot-sqrt");
        Self::dot3_refs([x, y, z], [x, y, z]).sqrt()
    }

    /// Return the two-lane dot product of borrowed reals.
    ///
    /// Sibling of [`Self::dot3_refs`] / [`Self::dot4_refs`] for the
    /// two-component case (2D coordinates, complex products, planar dot
    /// products, etc.). Same exact-rational shared-denominator fast path;
    /// same symbolic fallback policy.
    pub fn dot2_refs(left: [&Real; 2], right: [&Real; 2]) -> Real {
        if let (Some(l0), Some(l1), Some(r0), Some(r1)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
        ) {
            crate::trace_dispatch!("real", "dot_product", "dot2-exact-rational-shared-denom");
            return Real::new(Rational::dot_products([l0, l1], [r0, r1]));
        }

        Self::dot2_refs_fallback(left, right)
    }

    /// Return a two-lane dot product whose lanes were already classified active.
    ///
    /// See [`Self::active_dot3_refs`].
    pub fn active_dot2_refs(left: [&Real; 2], right: [&Real; 2]) -> Real {
        if let (Some(l0), Some(l1), Some(r0), Some(r1)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
        ) {
            crate::trace_dispatch!("real", "dot_product", "active-dot2-exact-rational");
            return Real::new(Rational::dot_products([l0, l1], [r0, r1]));
        }

        crate::trace_dispatch!("real", "dot_product", "active-dot2-real-tree");
        Self::sum_dot2_terms(
            Some(Self::dot_product_active_term(left[0], right[0])),
            Some(Self::dot_product_active_term(left[1], right[1])),
        )
    }

    #[inline(never)]
    fn dot2_refs_fallback(left: [&Real; 2], right: [&Real; 2]) -> Real {
        // See `dot3_refs_fallback` for the code-layout rationale.
        if Self::dot_product_has_structural_term(left[0], right[0])
            || Self::dot_product_has_structural_term(left[1], right[1])
        {
            crate::trace_dispatch!("real", "dot_product", "dot2-structural-real-tree");
            return Self::sum_dot2_terms(
                Self::dot_product_term(left[0], right[0]),
                Self::dot_product_term(left[1], right[1]),
            );
        }

        if left[0].rational.sign() == Sign::NoSign
            || right[0].rational.sign() == Sign::NoSign
            || left[1].rational.sign() == Sign::NoSign
            || right[1].rational.sign() == Sign::NoSign
        {
            let p0 = Self::dot_product_term(left[0], right[0]);
            let p1 = Self::dot_product_term(left[1], right[1]);
            let active_terms = usize::from(p0.is_some()) + usize::from(p1.is_some());

            match active_terms {
                0 => {
                    crate::trace_dispatch!("real", "dot_product", "dot2-all-zero-real-tree");
                    return Real::zero();
                }
                1 => {
                    crate::trace_dispatch!("real", "dot_product", "dot2-generic-real-tree-sparse");
                    return Self::sum_dot2_terms(p0, p1);
                }
                _ => {
                    crate::trace_dispatch!("real", "dot_product", "dot2-generic-real-tree");
                    return Self::sum_dot2_terms(p0, p1);
                }
            }
        }

        let p0 = left[0] * right[0];
        let p1 = left[1] * right[1];
        crate::trace_dispatch!("real", "dot_product", "dot2-generic-real-tree");
        &p0 + &p1
    }

    /// Return the three-lane dot product of borrowed reals.
    ///
    /// Exact-rational lanes are accumulated with one shared denominator and a
    /// single final canonicalization. This is the vector/matrix analogue of the
    /// fraction-delaying exact linear-algebra algorithms discussed around
    /// fraction-free elimination and common factors. The
    /// fallback intentionally preserves the previous product-then-pairwise-add
    /// tree for non-rational symbolic values; sharing that path with the
    /// rational fast path regressed expression-heavy scalar rows. Mixed
    /// symbolic/rational lanes use a narrower structural fallback: exact
    /// rational scales are applied directly and exact-zero terms are omitted,
    /// but dense symbolic lanes still take the original tree. 2026-05
    /// scalar_micro, 200 samples/8s: mixed dot3/dot4 moved from ~848 ns/~1.006
    /// us to ~697 ns/~753 ns; dense dot3/dot4 moved from ~4.01 us/~7.72 us
    /// to ~3.95 us/~7.11 us.
    pub fn dot3_refs(left: [&Real; 3], right: [&Real; 3]) -> Real {
        if let (Some(l0), Some(l1), Some(l2), Some(r0), Some(r1), Some(r2)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            left[2].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
            right[2].exact_rational_ref(),
        ) {
            if std::ptr::eq(left[0], right[0])
                && std::ptr::eq(left[1], right[1])
                && std::ptr::eq(left[2], right[2])
                && let Some(result) = Rational::self_dot_if_reused([l0, l1, l2])
            {
                crate::trace_dispatch!("real", "dot_product", "dot3-retained-self");
                return Real::new(result);
            }
            crate::trace_dispatch!("real", "dot_product", "dot3-exact-rational-shared-denom");
            return Real::new(Rational::dot_products([l0, l1, l2], [r0, r1, r2]));
        }

        Self::dot3_refs_fallback(left, right)
    }

    /// Return a three-lane dot product whose lanes were already classified active.
    ///
    /// This is for callers that already paid for zero-lane facts. It preserves
    /// the shared-denominator exact-rational reducer while avoiding fresh
    /// scalar zero probes in fixed-size matrix lanes.
    pub fn active_dot3_refs(left: [&Real; 3], right: [&Real; 3]) -> Real {
        if let (Some(l0), Some(l1), Some(l2), Some(r0), Some(r1), Some(r2)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            left[2].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
            right[2].exact_rational_ref(),
        ) {
            crate::trace_dispatch!("real", "dot_product", "active-dot3-exact-rational");
            return Real::new(Rational::dot_products([l0, l1, l2], [r0, r1, r2]));
        }

        let retained_form = if left
            .iter()
            .all(|value| value.exact_rational_ref().is_none())
            && right
                .iter()
                .all(|value| value.exact_rational_ref().is_some())
        {
            Some((
                std::array::from_fn(|index| left[index].fold_ref()),
                std::array::from_fn(|index| {
                    right[index]
                        .exact_rational_ref()
                        .expect("mixed dot lane was classified exact")
                        .clone()
                }),
            ))
        } else if left
            .iter()
            .all(|value| value.exact_rational_ref().is_some())
            && right
                .iter()
                .all(|value| value.exact_rational_ref().is_none())
        {
            Some((
                std::array::from_fn(|index| right[index].fold_ref()),
                std::array::from_fn(|index| {
                    left[index]
                        .exact_rational_ref()
                        .expect("mixed dot lane was classified exact")
                        .clone()
                }),
            ))
        } else {
            None
        };
        if let Some((coefficients, values)) = retained_form {
            crate::trace_dispatch!("real", "dot_product", "active-dot3-retained-form");
            return Real {
                rational: Rational::one(),
                class: Irrational,
                computable: Some(Computable::linear_combination3(
                    coefficients,
                    values,
                )),
                primitive_approx_cache: AtomicPrimitiveApproxCache::new(
                    PrimitiveApproxCache::Empty,
                ),
            };
        }

        crate::trace_dispatch!("real", "dot_product", "active-dot3-real-tree");
        Self::sum_dot3_terms(
            Some(Self::dot_product_active_term(left[0], right[0])),
            Some(Self::dot_product_active_term(left[1], right[1])),
            Some(Self::dot_product_active_term(left[2], right[2])),
        )
    }

    #[inline(never)]
    fn dot3_refs_fallback(left: [&Real; 3], right: [&Real; 3]) -> Real {
        // Keep the symbolic fallback out of line so the matrix hot path that
        // exits through the exact-rational branch above remains small enough
        // for LLVM to inline consistently. An inline prototype improved mixed
        // symbolic dots but regressed hyperlattice hyperreal mat4 borrowed
        // multiply by ~2.6% through code layout alone.
        // Keep zero-sparse symbolic rows fast by skipping exact-zero lanes
        // before building intermediate symbolic terms.
        if Self::dot_product_has_structural_term(left[0], right[0])
            || Self::dot_product_has_structural_term(left[1], right[1])
            || Self::dot_product_has_structural_term(left[2], right[2])
        {
            crate::trace_dispatch!("real", "dot_product", "dot3-structural-real-tree");
            return Self::sum_dot3_terms(
                Self::dot_product_term(left[0], right[0]),
                Self::dot_product_term(left[1], right[1]),
                Self::dot_product_term(left[2], right[2]),
            );
        }

        if left[0].rational.sign() == Sign::NoSign
            || right[0].rational.sign() == Sign::NoSign
            || left[1].rational.sign() == Sign::NoSign
            || right[1].rational.sign() == Sign::NoSign
            || left[2].rational.sign() == Sign::NoSign
            || right[2].rational.sign() == Sign::NoSign
        {
            let p0 = Self::dot_product_term(left[0], right[0]);
            let p1 = Self::dot_product_term(left[1], right[1]);
            let p2 = Self::dot_product_term(left[2], right[2]);
            let active_terms =
                usize::from(p0.is_some()) + usize::from(p1.is_some()) + usize::from(p2.is_some());

            match active_terms {
                0 => {
                    crate::trace_dispatch!("real", "dot_product", "dot3-all-zero-real-tree");
                    return Real::zero();
                }
                1..=2 => {
                    crate::trace_dispatch!("real", "dot_product", "dot3-generic-real-tree-sparse");
                    return Self::sum_dot3_terms(p0, p1, p2);
                }
                _ => {
                    crate::trace_dispatch!("real", "dot_product", "dot3-generic-real-tree");
                    return Self::sum_dot3_terms(p0, p1, p2);
                }
            }
        }

        let p0 = left[0] * right[0];
        let p1 = left[1] * right[1];
        let p2 = left[2] * right[2];
        crate::trace_dispatch!("real", "dot_product", "dot3-generic-real-tree");
        let sum01 = &p0 + &p1;
        &sum01 + &p2
    }

    /// Return the four-lane dot product of borrowed reals.
    ///
    /// See [`Self::dot3_refs`] for the performance policy. Four-lane matrix
    /// multiplication gets the largest win from delaying rational
    /// canonicalization because each output cell otherwise builds four product
    /// rationals plus three partial-sum rationals.
    ///
    /// 2026-05 hyperlattice benchmarks: mat4 mul refs on hyperreal moved
    /// from roughly 10.46 us to 4.33 us after this path, and trace constructors
    /// for one borrowed mat4 multiply dropped from 448 rational Reals to 64.
    pub fn dot4_refs(left: [&Real; 4], right: [&Real; 4]) -> Real {
        if let (Some(l0), Some(l1), Some(l2), Some(l3), Some(r0), Some(r1), Some(r2), Some(r3)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            left[2].exact_rational_ref(),
            left[3].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
            right[2].exact_rational_ref(),
            right[3].exact_rational_ref(),
        ) {
            if std::ptr::eq(left[0], right[0])
                && std::ptr::eq(left[1], right[1])
                && std::ptr::eq(left[2], right[2])
                && std::ptr::eq(left[3], right[3])
                && let Some(result) = Rational::self_dot_if_reused([l0, l1, l2, l3])
            {
                crate::trace_dispatch!("real", "dot_product", "dot4-retained-self");
                return Real::new(result);
            }
            crate::trace_dispatch!("real", "dot_product", "dot4-exact-rational-shared-denom");
            return Real::new(Rational::dot_products([l0, l1, l2, l3], [r0, r1, r2, r3]));
        }

        Self::dot4_refs_fallback(left, right)
    }

    /// Return a four-lane dot product whose lanes were already classified active.
    ///
    /// See [`Self::active_dot3_refs`].
    pub fn active_dot4_refs(left: [&Real; 4], right: [&Real; 4]) -> Real {
        if let (Some(l0), Some(l1), Some(l2), Some(l3), Some(r0), Some(r1), Some(r2), Some(r3)) = (
            left[0].exact_rational_ref(),
            left[1].exact_rational_ref(),
            left[2].exact_rational_ref(),
            left[3].exact_rational_ref(),
            right[0].exact_rational_ref(),
            right[1].exact_rational_ref(),
            right[2].exact_rational_ref(),
            right[3].exact_rational_ref(),
        ) {
            crate::trace_dispatch!("real", "dot_product", "active-dot4-exact-rational");
            return Real::new(Rational::dot_products([l0, l1, l2, l3], [r0, r1, r2, r3]));
        }

        crate::trace_dispatch!("real", "dot_product", "active-dot4-real-tree");
        Self::sum_dot4_terms(
            Some(Self::dot_product_active_term(left[0], right[0])),
            Some(Self::dot_product_active_term(left[1], right[1])),
            Some(Self::dot_product_active_term(left[2], right[2])),
            Some(Self::dot_product_active_term(left[3], right[3])),
        )
    }

    /// Return the three-lane affine combination `c0 * x0 + c1 * x1 + c2 * x2`.
    ///
    /// The first increment keeps the representation boundary: these forms are
    /// currently delegates so existing transform callers can target a named
    /// constructor before stronger symbolic preservation is introduced.
    pub fn linear_combination3_refs(coeffs: [&Real; 3], values: [&Real; 3]) -> Real {
        Self::dot3_refs(coeffs, values)
    }

    /// Return a three-lane linear combination whose lanes were already classified active.
    pub fn active_linear_combination3_refs(coeffs: [&Real; 3], values: [&Real; 3]) -> Real {
        Self::active_dot3_refs(coeffs, values)
    }

    /// Return the four-lane affine combination `c0 * x0 + c1 * x1 + c2 * x2 + c3 * x3`.
    ///
    /// As with [`Self::linear_combination3_refs`], this is intentionally a
    /// thin constructor for the representation slotting work.
    pub fn linear_combination4_refs(coeffs: [&Real; 4], values: [&Real; 4]) -> Real {
        Self::dot4_refs(coeffs, values)
    }

    /// Return a four-lane linear combination whose lanes were already classified active.
    pub fn active_linear_combination4_refs(coeffs: [&Real; 4], values: [&Real; 4]) -> Real {
        Self::active_dot4_refs(coeffs, values)
    }

    /// Return the three-lane affine sum with an explicit offset.
    pub fn affine_combination3_refs(coeffs: [&Real; 3], values: [&Real; 3], offset: &Real) -> Real {
        let zero0 = coeffs[0].definitely_zero() || values[0].definitely_zero();
        let zero1 = coeffs[1].definitely_zero() || values[1].definitely_zero();
        let zero2 = coeffs[2].definitely_zero() || values[2].definitely_zero();
        if zero0 && zero1 && zero2 {
            crate::trace_dispatch!("real", "affine_combination", "affine-combination3-all-zero");
            return offset.clone();
        }

        if offset.definitely_zero() {
            crate::trace_dispatch!(
                "real",
                "affine_combination",
                "affine-combination3-offset-zero"
            );
            return Self::masked_linear_combination3_refs(coeffs, values, [zero0, zero1, zero2]);
        }

        let linear = Self::masked_linear_combination3_refs(coeffs, values, [zero0, zero1, zero2]);
        crate::trace_dispatch!("real", "affine_combination", "affine-combination3");
        offset + linear
    }

    /// Return the four-lane affine sum with an explicit offset.
    pub fn affine_combination4_refs(coeffs: [&Real; 4], values: [&Real; 4], offset: &Real) -> Real {
        let zero0 = coeffs[0].definitely_zero() || values[0].definitely_zero();
        let zero1 = coeffs[1].definitely_zero() || values[1].definitely_zero();
        let zero2 = coeffs[2].definitely_zero() || values[2].definitely_zero();
        let zero3 = coeffs[3].definitely_zero() || values[3].definitely_zero();
        if zero0 && zero1 && zero2 && zero3 {
            crate::trace_dispatch!("real", "affine_combination", "affine-combination4-all-zero");
            return offset.clone();
        }

        if offset.definitely_zero() {
            crate::trace_dispatch!(
                "real",
                "affine_combination",
                "affine-combination4-offset-zero"
            );
            return Self::masked_linear_combination4_refs(
                coeffs,
                values,
                [zero0, zero1, zero2, zero3],
            );
        }

        let linear =
            Self::masked_linear_combination4_refs(coeffs, values, [zero0, zero1, zero2, zero3]);
        crate::trace_dispatch!("real", "affine_combination", "affine-combination4");
        offset + linear
    }

    #[inline]
    fn masked_linear_combination3_refs(
        coeffs: [&Real; 3],
        values: [&Real; 3],
        zero: [bool; 3],
    ) -> Real {
        if !zero[0] && !zero[1] && !zero[2] {
            return Self::active_linear_combination3_refs(coeffs, values);
        }

        crate::trace_dispatch!(
            "real",
            "affine_combination",
            "active-linear-combination3-sparse"
        );
        Self::sum_dot3_terms(
            (!zero[0]).then(|| Self::dot_product_active_term(coeffs[0], values[0])),
            (!zero[1]).then(|| Self::dot_product_active_term(coeffs[1], values[1])),
            (!zero[2]).then(|| Self::dot_product_active_term(coeffs[2], values[2])),
        )
    }

    #[inline]
    fn masked_linear_combination4_refs(
        coeffs: [&Real; 4],
        values: [&Real; 4],
        zero: [bool; 4],
    ) -> Real {
        if !zero[0] && !zero[1] && !zero[2] && !zero[3] {
            return Self::active_linear_combination4_refs(coeffs, values);
        }

        crate::trace_dispatch!(
            "real",
            "affine_combination",
            "active-linear-combination4-sparse"
        );
        Self::sum_dot4_terms(
            (!zero[0]).then(|| Self::dot_product_active_term(coeffs[0], values[0])),
            (!zero[1]).then(|| Self::dot_product_active_term(coeffs[1], values[1])),
            (!zero[2]).then(|| Self::dot_product_active_term(coeffs[2], values[2])),
            (!zero[3]).then(|| Self::dot_product_active_term(coeffs[3], values[3])),
        )
    }

    #[inline(never)]
    fn dot4_refs_fallback(left: [&Real; 4], right: [&Real; 4]) -> Real {
        // See `dot3_refs_fallback` for the code-layout rationale.
        if Self::dot_product_has_structural_term(left[0], right[0])
            || Self::dot_product_has_structural_term(left[1], right[1])
            || Self::dot_product_has_structural_term(left[2], right[2])
            || Self::dot_product_has_structural_term(left[3], right[3])
        {
            crate::trace_dispatch!("real", "dot_product", "dot4-structural-real-tree");
            return Self::sum_dot4_terms(
                Self::dot_product_term(left[0], right[0]),
                Self::dot_product_term(left[1], right[1]),
                Self::dot_product_term(left[2], right[2]),
                Self::dot_product_term(left[3], right[3]),
            );
        }

        if left[0].rational.sign() == Sign::NoSign
            || right[0].rational.sign() == Sign::NoSign
            || left[1].rational.sign() == Sign::NoSign
            || right[1].rational.sign() == Sign::NoSign
            || left[2].rational.sign() == Sign::NoSign
            || right[2].rational.sign() == Sign::NoSign
            || left[3].rational.sign() == Sign::NoSign
            || right[3].rational.sign() == Sign::NoSign
        {
            let p0 = Self::dot_product_term(left[0], right[0]);
            let p1 = Self::dot_product_term(left[1], right[1]);
            let p2 = Self::dot_product_term(left[2], right[2]);
            let p3 = Self::dot_product_term(left[3], right[3]);
            let active_terms = usize::from(p0.is_some())
                + usize::from(p1.is_some())
                + usize::from(p2.is_some())
                + usize::from(p3.is_some());

            match active_terms {
                0 => {
                    crate::trace_dispatch!("real", "dot_product", "dot4-all-zero-real-tree");
                    return Real::zero();
                }
                1..=3 => {
                    crate::trace_dispatch!("real", "dot_product", "dot4-generic-real-tree-sparse");
                    return Self::sum_dot4_terms(p0, p1, p2, p3);
                }
                _ => {
                    crate::trace_dispatch!("real", "dot_product", "dot4-generic-real-tree");
                    return Self::sum_dot4_terms(p0, p1, p2, p3);
                }
            }
        }
        let p0 = left[0] * right[0];
        let p1 = left[1] * right[1];
        let p2 = left[2] * right[2];
        let p3 = left[3] * right[3];
        let sum01 = &p0 + &p1;
        let sum23 = &p2 + &p3;
        crate::trace_dispatch!("real", "dot_product", "dot4-generic-real-tree");
        &sum01 + &sum23
    }

    #[inline]
    fn dot_product_has_structural_term(left: &Real, right: &Real) -> bool {
        // Gate only on the symbolic class. A broader rational-sign precheck
        // also caught malformed zero-scaled symbolic terms, but the extra
        // field reads regressed the dense symbolic dot3 probe by about 4%.
        // Normal `Real` constructors canonicalize exact zero as `Class::One`,
        // so this still covers the practical zero-term shortcut.
        matches!(left.class, One) || matches!(right.class, One)
    }

    #[inline]
    fn dot_product_term(left: &Real, right: &Real) -> Option<Real> {
        if left.rational.sign() == Sign::NoSign || right.rational.sign() == Sign::NoSign {
            return None;
        }
        Some(Self::dot_product_active_term(left, right))
    }

    #[inline]
    fn dot_product_active_term(left: &Real, right: &Real) -> Real {
        if matches!(left.class, One) {
            return right.scaled_by_rational(&left.rational);
        }
        if matches!(right.class, One) {
            return left.scaled_by_rational(&right.rational);
        }
        left * right
    }

    #[inline]
    fn product_term<const FACTORS: usize>(factors: [&Real; FACTORS]) -> Option<Real> {
        let mut product = None::<Real>;
        for factor in factors {
            if factor.rational.sign() == Sign::NoSign {
                return None;
            }

            product = Some(match product.take() {
                None => factor.clone(),
                Some(product) if matches!(factor.class, One) => {
                    product.scaled_by_rational(&factor.rational)
                }
                Some(product) if matches!(product.class, One) => {
                    factor.scaled_by_rational(&product.rational)
                }
                Some(product) => &product * factor,
            });
        }

        product
    }

    #[inline]
    fn signed_product_sum2(signs: [bool; 2], terms: [[&Real; 2]; 2]) -> Real {
        if Self::opposite_products_cancel(signs, terms) {
            return Real::zero();
        }
        let first = Self::product_term(terms[0]).map(|term| if signs[0] { term } else { -term });
        let second = Self::product_term(terms[1]).map(|term| if signs[1] { term } else { -term });
        Self::sum_dot2_terms(first, second)
    }

    #[inline]
    fn sum_dot2_terms(p0: Option<Real>, p1: Option<Real>) -> Real {
        match (p0, p1) {
            (None, None) => Real::zero(),
            (Some(p), None) | (None, Some(p)) => p,
            (Some(a), Some(b)) => &a + &b,
        }
    }

    #[inline]
    fn sum_dot3_terms(p0: Option<Real>, p1: Option<Real>, p2: Option<Real>) -> Real {
        match (p0, p1, p2) {
            (None, None, None) => Real::zero(),
            (Some(p), None, None) | (None, Some(p), None) | (None, None, Some(p)) => p,
            (Some(a), Some(b), None) | (Some(a), None, Some(b)) | (None, Some(a), Some(b)) => {
                &a + &b
            }
            (Some(p0), Some(p1), Some(p2)) => {
                let sum01 = &p0 + &p1;
                &sum01 + &p2
            }
        }
    }

    #[inline]
    fn sum_dot4_terms(
        p0: Option<Real>,
        p1: Option<Real>,
        p2: Option<Real>,
        p3: Option<Real>,
    ) -> Real {
        match (p0, p1, p2, p3) {
            (None, None, None, None) => Real::zero(),
            (Some(p0), Some(p1), Some(p2), Some(p3)) => {
                let sum01 = &p0 + &p1;
                let sum23 = &p2 + &p3;
                &sum01 + &sum23
            }
            (p0, p1, p2, p3) => Self::sum_dot_terms([p0, p1, p2, p3]),
        }
    }

    #[inline]
    fn sum_dot_terms<const N: usize>(terms: [Option<Real>; N]) -> Real {
        let mut total = None;
        for term in terms {
            let Some(term) = term else {
                continue;
            };
            total = Some(match total.take() {
                Some(total) => &total + &term,
                None => term,
            });
        }
        total.unwrap_or_else(Real::zero)
    }

}

/// Structural scale recognition without refining symbolic bases.
impl Real {
    /// Certify the sign of a nonzero rational factor taking `source` to `target`.
    ///
    /// Corresponding entries must share their retained symbolic basis or
    /// both have zero rational coefficients. The first nonzero coefficient
    /// pair fixes the factor. Exact cross products check all later pairs
    /// without dividing by a possibly zero symbolic value.
    ///
    /// Returns only `Positive`, `Negative` or `None`. Empty arrays, all-zero
    /// coefficients and unrecognized relations give `None`. A factor does
    /// not certify either array as a nonzero vector. An opaque basis can
    /// itself vanish. Graph comparisons and rational products have no
    /// total work or memory limit.
    #[must_use]
    pub fn structural_scale_sign<const N: usize>(
        source: &[Self; N],
        target: &[Self; N],
    ) -> Option<RealSign> {
        let mut pivot: Option<(&Rational, &Rational)> = None;
        for (left, right) in source.iter().zip(target) {
            if left.has_zero_scale() && right.has_zero_scale() {
                continue;
            }
            if left.has_zero_scale() || right.has_zero_scale() || !left.same_symbolic_basis(right) {
                return None;
            }
            let (a, b) = (&left.rational, &right.rational);
            if let Some((x, y)) = pivot {
                if a * y != b * x {
                    return None;
                }
            } else {
                pivot = Some((a, b));
            }
        }
        pivot.map(|(a, b)| {
            if a.is_negative() == b.is_negative() {
                RealSign::Positive
            } else {
                RealSign::Negative
            }
        })
    }

    /// Returns whether both values have the same exact symbolic basis and
    /// opposite rational scales.
    ///
    /// This is a structural exactness query: `true` certifies `self == -other`
    /// without constructing a negated [`Real`], while `false` does not rule out
    /// equality through a more general symbolic identity.
    #[must_use]
    #[inline]
    pub fn is_structural_negation_of(&self, other: &Self) -> bool {
        if !self.same_symbolic_basis(other) {
            return false;
        }
        let left = &self.rational;
        let right = &other.rational;
        if left.is_zero() || right.is_zero() {
            return left.is_zero() && right.is_zero();
        }
        left.is_negative() != right.is_negative()
            && left.numerator() == right.numerator()
            && left.denominator() == right.denominator()
    }
}

/// Select a borrowed operand only when its numerical order is proved.
impl Real {
    /// Return the smaller operand, keeping `self` on a proved tie.
    /// Return `None` if [`Self::certified_cmp_until`] cannot decide at the
    /// requested binary floor. Use that query directly for the certificate.
    /// The floor does not bound total work or memory.
    pub fn min_until<'a>(&'a self, other: &'a Self, min_precision: i32) -> Option<&'a Self> {
        match self.certified_cmp_until(other, min_precision).ordering()? {
            Ordering::Greater => Some(other),
            _ => Some(self),
        }
    }

    /// Return the larger operand, keeping `self` on a proved tie.
    /// Return `None` if [`Self::certified_cmp_until`] cannot decide at the
    /// requested binary floor. Use that query directly for the certificate.
    /// The floor does not bound total work or memory.
    pub fn max_until<'a>(&'a self, other: &'a Self, min_precision: i32) -> Option<&'a Self> {
        match self.certified_cmp_until(other, min_precision).ordering()? {
            Ordering::Less => Some(other),
            _ => Some(self),
        }
    }
}

/// Conservative representation equality: equal rational scales and matching symbolic bases.
/// Named bases compare their class parameters; opaque bases compare retained graph
/// structure. Independently built three-term dot products match when their exact
/// weights and coefficient graphs match lane by lane. A failed match leaves
/// semantic equality open. Use [`Real::certified_eq_until`] for a qualified
/// semantic decision. For order use [`Real::certified_cmp_until`].
/// Numerical equality can hold across distinct representations. Projecting
/// it to `Some(Equal)` in `PartialOrd` would conflict with structural `==`.
/// Import a finite float with [`Real::try_from`] before ordering it.
///
/// ```compile_fail
/// use hyperreal::Real;
/// fn ordered<T: PartialOrd>() {}
/// ordered::<Real>();
/// ```
///
/// ```compile_fail
/// use hyperreal::Real;
/// let _ = Real::pi() < 4.0_f64;
/// ```
///
/// ```compile_fail
/// use hyperreal::Real;
/// let _ = 3.0_f64 < Real::pi();
/// ```
impl PartialEq for Real {
    /// Compare scales first, then basis identity; do not run numerical refinement.
    fn eq(&self, other: &Self) -> bool {
        self.rational == other.rational && self.same_symbolic_basis(other)
    }
}

/// Compare against the exact binary value of a finite f64 through structural Real equality.
/// NaN and either infinity compare false. Decimal 0.1 and 0.1_f64 need not agree:
/// this conversion preserves the binary fraction rather than rounding to a decimal.
impl PartialEq<f64> for Real {
    /// Convert the float exactly; conversion rejection maps to false for this trait.
    fn eq(&self, other: &f64) -> bool {
        Real::try_from(*other).is_ok_and(|other| self == &other)
    }
}

/// Symmetric float-left form of Real structural equality with an exact finite float import.
impl PartialEq<Real> for f64 {
    /// Delegate to the Real-left implementation, including its nonfinite rejection.
    fn eq(&self, other: &Real) -> bool {
        other == self
    }
}

/// Recognize a Rational only when the Real already uses the unit basis and equal scale.
/// Other bases decline without attempting semantic reduction, even if their value is rational.
impl PartialEq<Rational> for Real {
    /// Require Class::One before comparing the exact rational coefficient.
    fn eq(&self, other: &Rational) -> bool {
        self.class == Class::One && self.rational == *other
    }
}

/// Symmetric Rational-left unit-basis recognition; no approximation or general identity search.
impl PartialEq<Real> for Rational {
    /// Require the Real unit basis, then compare the retained exact rational value.
    fn eq(&self, other: &Real) -> bool {
        other.class == Class::One && *self == other.rational
    }
}

/// A borrowed scalar with an optional change of sign.
///
/// Negating the view only changes its direction. This preserves the source
/// definition, including a symbolic basis and its shared precision evidence.
/// Use [`Self::value`] when an operation needs the signed scalar.
///
/// ```
/// use hyperreal::{Real, SignedRealRef};
/// let x = Real::from(7);
/// let opposite = -SignedRealRef::from(&x);
/// assert_eq!(opposite.source(), &x);
/// assert_eq!(*opposite.value(), Real::from(-7));
/// ```
#[derive(Clone, Copy, Debug)]
pub enum SignedRealRef<'a> {
    /// Use the source as given, including its sign.
    Direct(
        /// Exact scalar borrowed for the lifetime of this view.
        &'a Real,
    ),
    /// Use the additive inverse of the source, which may itself be negative.
    Negated(
        /// Exact scalar before the sign change.
        &'a Real,
    ),
}

/// Interpret an ordinary borrow without changing its sign.
impl<'a> From<&'a Real> for SignedRealRef<'a> {
    /// Borrow the original definition without cloning or evaluating it.
    fn from(value: &'a Real) -> Self {
        Self::Direct(value)
    }
}

/// Inspect the defining scalar or evaluate the indicated change of sign.
impl<'a> SignedRealRef<'a> {
    /// Return the original scalar, before any sign change.
    pub const fn source(self) -> &'a Real {
        match self {
            Self::Direct(value) | Self::Negated(value) => value,
        }
    }

    /// Borrow a direct coefficient or construct its additive inverse.
    /// Negation can allocate a rational scale and has no fallible
    /// allocation or work budget contract. Call `into_owned()` on the
    /// result to take the inverse or clone the borrowed value.
    pub fn value(self) -> std::borrow::Cow<'a, Real> {
        match self {
            Self::Direct(value) => std::borrow::Cow::Borrowed(value),
            Self::Negated(value) => std::borrow::Cow::Owned(-value),
        }
    }
}

/// Reverse the view without allocating or inspecting the scalar.
impl std::ops::Neg for SignedRealRef<'_> {
    /// The same source with opposite sign convention.
    type Output = Self;

    /// Two negations restore the original variant even for zero.
    fn neg(self) -> Self {
        match self {
            Self::Direct(value) => Self::Negated(value),
            Self::Negated(value) => Self::Direct(value),
        }
    }
}

/// Compare the signed values using [`Real`] structural equality.
/// Distinct symbolic bases may represent equal numbers. As for the
/// source queries, inspecting a lazy rational can require reduction.
impl PartialEq for SignedRealRef<'_> {
    /// Compare scales on the same basis without constructing an inverse.
    fn eq(&self, other: &Self) -> bool {
        match (*self, *other) {
            (Self::Direct(a), Self::Direct(b)) | (Self::Negated(a), Self::Negated(b)) => a == b,
            (Self::Direct(a), Self::Negated(b)) | (Self::Negated(a), Self::Direct(b)) => {
                a.is_structural_negation_of(b)
            }
        }
    }
}

//! Source-unit and rule-provenance carriers for exact geometry adapters.
//!
//! These types are intentionally small metadata packets. Parsed source scalars
//! enter the hyperreal domain here and retain source-grid information for
//! downstream geometry and rule code.

use hyperreal::{Rational, Real};

/// Unit family attached to coordinates parsed from an EDA or fabrication file.
///
/// The value is advisory scheduling metadata. It lets repeated DRC predicates
/// distinguish KiCad millimeter grids, Gerber coordinate grids, Excellon drill
/// coordinates, and primitive-float compatibility inputs without exposing a
/// topology decision. Source structure is preserved so an exact arithmetic
/// package can be selected later.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SourceUnit {
    /// The parser has not retained a unit family.
    Unknown,
    /// KiCad board-space millimeters.
    KiCadMillimeter,
    /// Gerber coordinate units.
    Gerber,
    /// Excellon drill/rout coordinate units.
    Excellon,
    /// A primitive floating-point compatibility boundary.
    PrimitiveFloat,
}

/// How an edge coordinate was lifted before an exact predicate consumed it.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExactLiftKind {
    /// No common representation is recorded. Individual values can still be exact.
    Unknown,
    /// A finite primitive float was lifted exactly as an IEEE-754 dyadic.
    FinitePrimitiveDyadic,
    /// A positive source grid denominator was retained and can be used
    /// to select shared-denominator exact comparisons.
    SourceGridDenominator,
}

/// Conservative source-grid facts for a family of coordinates.
///
/// A retained positive denominator scales each source coordinate to an
/// integer. It records resolution, including trailing decimal zeros.
/// A missing denominator says nothing about the exactness of a value.
/// These facts alone cannot reconstruct a token from a rounded coordinate.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct SourceGridFacts {
    /// Unit family that produced the coordinates.
    pub unit: SourceUnit,
    /// Shared denominator per source unit, when retained by the parser.
    pub denominator_per_unit: Option<u64>,
    /// Exact-lift route currently available at this boundary.
    pub lift_kind: ExactLiftKind,
}

impl Default for SourceGridFacts {
    /// Start without a known unit or lift route.
    fn default() -> Self {
        Self::UNKNOWN
    }
}

impl SourceGridFacts {
    /// Unknown source-unit facts.
    pub const UNKNOWN: Self = Self {
        unit: SourceUnit::Unknown,
        denominator_per_unit: None,
        lift_kind: ExactLiftKind::Unknown,
    };

    /// Primitive-float compatibility input lifted as finite IEEE-754 dyadics.
    pub const PRIMITIVE_FLOAT_EDGE: Self = Self {
        unit: SourceUnit::PrimitiveFloat,
        denominator_per_unit: None,
        lift_kind: ExactLiftKind::FinitePrimitiveDyadic,
    };

    /// Primitive-float compatibility input with a known source unit family.
    pub const fn primitive_float_edge(unit: SourceUnit) -> Self {
        Self {
            unit,
            denominator_per_unit: None,
            lift_kind: ExactLiftKind::FinitePrimitiveDyadic,
        }
    }

    /// Record a positive denominator. Zero preserves the unit alone.
    pub const fn source_grid(unit: SourceUnit, denominator_per_unit: u64) -> Self {
        if denominator_per_unit == 0 {
            return Self {
                unit,
                ..Self::UNKNOWN
            };
        }
        Self {
            unit,
            denominator_per_unit: Some(denominator_per_unit),
            lift_kind: ExactLiftKind::SourceGridDenominator,
        }
    }

    /// Read the grid of a signed ASCII decimal with an optional base-ten
    /// exponent. Count all fractional digits before shifting the decimal
    /// point. For example `1.20e-1` has grid denominator 1000.
    /// Invalid syntax, nondecimal fractions, an exponent outside `i64`
    /// or a denominator outside `u64` gives `None`. This only describes
    /// resolution. Use [`SourceScalar::parse`] to validate and import a value.
    pub fn decimal_token(unit: SourceUnit, token: &str) -> Option<Self> {
        decimal_denominator_per_unit(token).map(|denominator| Self::source_grid(unit, denominator))
    }

    /// Returns whether repeated coordinates can share one source denominator.
    pub const fn has_shared_denominator(self) -> bool {
        matches!(self.lift_kind, ExactLiftKind::SourceGridDenominator)
            && matches!(self.denominator_per_unit, Some(1..))
    }

    /// Combine facts for coordinates that will be consumed by one predicate.
    ///
    /// Different units lose all common facts. Two valid grids in the same
    /// unit combine by checked least common multiple. Two primitive edges
    /// retain their lift. Overflow, mixed routes and inconsistent public
    /// fields retain just the common unit.
    pub fn combine(self, other: Self) -> Self {
        if self.unit != other.unit {
            return Self::UNKNOWN;
        }
        let unit = self.unit;
        if self.has_shared_denominator()
            && other.has_shared_denominator()
            && let (Some(left), Some(right)) =
                (self.denominator_per_unit, other.denominator_per_unit)
            && let Some(scale) = checked_lcm(left, right)
        {
            return Self::source_grid(unit, scale);
        }
        if self == Self::primitive_float_edge(unit) && self == other {
            return self;
        }
        Self {
            unit,
            ..Self::UNKNOWN
        }
    }

    /// Lift a finite compatibility `f64` into the hyperreal stack.
    ///
    /// Import the exact binary value independently of grid metadata.
    /// Nonfinite values give `None`. In particular `0.1_f64` differs from
    /// the exact decimal `"0.1"` accepted by [`SourceScalar::parse`].
    pub fn lift_f64(self, value: f64) -> Option<Real> {
        let _ = self;
        Real::try_from(value).ok()
    }
}

/// A parsed scalar retained exactly from its source token.
#[derive(Clone, Debug, PartialEq)]
pub struct SourceScalar {
    /// Exact source-token value.
    pub value: Real,
    /// Source-grid facts associated with this scalar.
    pub grid: SourceGridFacts,
}

impl SourceScalar {
    /// Import an integer, decimal, scientific literal or fraction through
    /// [`Rational`]. Return `None` on a rejected token or expansion failure.
    /// Record the written denominator of a fraction or the decimal grid
    /// when it fits. Preserve the unit and exact value if the grid is lost.
    pub fn parse(unit: SourceUnit, token: &str) -> Option<Self> {
        let value = token.parse::<Rational>().ok().map(Real::from)?;
        let grid = SourceGridFacts::decimal_token(unit, token)
            .or_else(|| {
                let (_, denominator) = token.split_once('/')?;
                Some(SourceGridFacts::source_grid(
                    unit,
                    denominator.parse().ok()?,
                ))
            })
            .unwrap_or(SourceGridFacts {
                unit,
                ..SourceGridFacts::UNKNOWN
            });
        Some(Self { value, grid })
    }

    /// Request a binary64 approximation, which can underflow or be
    /// unavailable. Consumers requiring finite values must check the result.
    ///
    /// New internal decision models must retain [`Self::value`] instead.
    pub(crate) fn to_f64_compatibility(&self) -> Option<f64> {
        self.value.to_f64_lossy()
    }
}

/// Rule-local provenance for an exact geometry adapter call.
///
/// Checks can carry this next to exact predicate calls to make the source unit,
/// rule identity, and lift route explicit in code. It is not a proof
/// certificate; predicate reports from `hyperlimit` remain the topology
/// certificates.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct RuleGeometryProvenance {
    /// Stable rule or helper identifier.
    pub rule_id: &'static str,
    /// Source-grid facts available to this rule boundary.
    pub grid: SourceGridFacts,
}

impl RuleGeometryProvenance {
    /// Construct rule provenance for an exact geometry adapter.
    pub const fn new(rule_id: &'static str, grid: SourceGridFacts) -> Self {
        Self { rule_id, grid }
    }

    /// Import the binary value without rescaling it. Nonfinite inputs give `None`.
    pub fn lift_f64(self, value: f64) -> Option<Real> {
        self.grid.lift_f64(value)
    }
}

/// Compute 10 raised to the nonnegative part of the fractional digit
/// count minus the exponent. Avoid narrowing an unbounded digit count.
fn decimal_denominator_per_unit(token: &str) -> Option<u64> {
    let token = token.strip_prefix(['+', '-']).unwrap_or(token);
    let (digits, exponent) = match token.split_once(['e', 'E']) {
        Some((digits, exponent)) => (digits, exponent.parse::<i64>().ok()?),
        None => (token, 0),
    };
    let (whole, fraction) = digits.split_once('.').unwrap_or((digits, ""));
    if whole.is_empty() && fraction.is_empty()
        || !whole
            .bytes()
            .chain(fraction.bytes())
            .all(|c| c.is_ascii_digit())
    {
        return None;
    }
    let places = (fraction.len() as i128 - i128::from(exponent)).max(0);
    10_u64.checked_pow(u32::try_from(places).ok()?)
}

/// Divide by the shared factor before multiplying. Zero and overflow fail.
fn checked_lcm(left: u64, right: u64) -> Option<u64> {
    if left == 0 || right == 0 {
        return None;
    }
    left.checked_div(gcd(left, right))?.checked_mul(right)
}

/// Euclidean reduction of two positive grid denominators.
fn gcd(mut left: u64, mut right: u64) -> u64 {
    while right != 0 {
        let remainder = left % right;
        left = right;
        right = remainder;
    }
    left
}

/// Exercise source resolution independently of coordinate representation.
#[cfg(test)]
mod tests {
    use super::*;

    /// Preserve the decimal resolution under an exponent, even for zero.
    #[test]
    fn scientific_grid_tracks_authored_places() {
        let unit = SourceUnit::KiCadMillimeter;
        for (token, scale) in [
            ("-1.200e-2", 100000),
            ("12.00E+1", 10),
            (".3e4", 1),
            ("0e-19", 10_000_000_000_000_000_000),
        ] {
            let scalar = SourceScalar::parse(unit, token).unwrap();
            assert_eq!(scalar.grid, SourceGridFacts::source_grid(unit, scale));
        }
    }

    /// Exact fractions and very fine decimals never came from binary64.
    #[test]
    fn unavailable_grid_does_not_imply_dyadic_provenance() {
        let unit = SourceUnit::Excellon;
        for token in ["0.00000000000000000001", "1e-20", "1/18446744073709551616"] {
            let grid = SourceScalar::parse(unit, token).unwrap().grid;
            assert_eq!(grid.unit, unit);
            assert_eq!(grid.lift_kind, ExactLiftKind::Unknown);
            assert!(!grid.has_shared_denominator());
        }
        let third = SourceScalar::parse(unit, "1/3").unwrap().grid;
        assert_eq!(
            third
                .combine(SourceGridFacts::source_grid(unit, 10))
                .denominator_per_unit,
            Some(30)
        );
        assert_eq!(
            third
                .combine(SourceGridFacts::primitive_float_edge(unit))
                .lift_kind,
            ExactLiftKind::Unknown
        );
    }

    /// Reject inconsistent claims and malformed decimal spellings.
    #[test]
    fn denominator_requires_a_positive_source_grid() {
        let unit = SourceUnit::Gerber;
        for token in ["-+1.2", "1e", "1e-", "-.e1", "1e2.0"] {
            assert_eq!(SourceGridFacts::decimal_token(unit, token), None);
        }
        assert!(!SourceGridFacts::source_grid(unit, 0).has_shared_denominator());
        let invalid = SourceGridFacts {
            denominator_per_unit: Some(2),
            ..SourceGridFacts::primitive_float_edge(unit)
        };
        assert!(!invalid.has_shared_denominator());
        assert!(
            !invalid
                .combine(SourceGridFacts::source_grid(unit, 3))
                .has_shared_denominator()
        );
    }

    /// A million subunits remain available for integer comparisons.
    #[test]
    fn source_grid_facts_leave_space_for_shared_denominator_routes() {
        let facts = SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 1_000_000);

        assert!(facts.has_shared_denominator());
        assert_eq!(facts.denominator_per_unit, Some(1_000_000));
        assert_eq!(facts.lift_kind, ExactLiftKind::SourceGridDenominator);
    }

    /// The signed rational value and the token resolution are independent.
    #[test]
    fn decimal_tokens_retain_exact_source_grid_facts() {
        let scalar = SourceScalar::parse(SourceUnit::KiCadMillimeter, "-12.345")
            .expect("plain KiCad decimal token should parse");

        assert_eq!(
            scalar.value,
            Real::from(Rational::fraction(-12_345, 1_000).unwrap())
        );
        assert_eq!(
            scalar.grid,
            SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 1_000)
        );
    }

    /// A finer divisible grid already covers the coarser input.
    #[test]
    fn source_grid_facts_combine_decimal_denominators() {
        let left = SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 10);
        let right = SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 1_000);

        assert_eq!(
            left.combine(right),
            SourceGridFacts::source_grid(SourceUnit::KiCadMillimeter, 1_000)
        );
    }

    /// A compatibility edge can retain its unit without claiming a grid.
    #[test]
    fn primitive_float_edges_can_retain_source_unit_family() {
        let facts = SourceGridFacts::primitive_float_edge(SourceUnit::KiCadMillimeter);

        assert_eq!(facts.unit, SourceUnit::KiCadMillimeter);
        assert_eq!(facts.denominator_per_unit, None);
        assert_eq!(facts.lift_kind, ExactLiftKind::FinitePrimitiveDyadic);
        assert!(!facts.has_shared_denominator());
    }

    /// The rule wrapper preserves dyadics and rejects NaN.
    #[test]
    fn rule_provenance_lifts_finite_float_edges_exactly() {
        let provenance = RuleGeometryProvenance::new(
            "outline-rect-fast-path",
            SourceGridFacts::PRIMITIVE_FLOAT_EDGE,
        );

        let lifted = provenance
            .lift_f64(0.5)
            .expect("finite primitive edge value should lift");
        assert_eq!(
            lifted,
            Real::from(hyperreal::Rational::fraction(1, 2).unwrap())
        );
        assert!(provenance.lift_f64(f64::NAN).is_none());
    }
}

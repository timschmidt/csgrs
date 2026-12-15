//! Fixed strict workloads shared by Criterion and the integration replay.
//!
//! Each closure returns the same value to both consumers. Check the
//! declared output, including negative decisions and retained evidence,
//! before interpreting the timing. These finite examples give no global
//! degree, precision or completion bound.

use hyperlimit::Point2;
use hyperreal::{Rational, Real};

/// Require certified bounds for a fixed benchmark segment, including points.
macro_rules! strict_segment {
    ($start:expr, $end:expr $(,)?) => {
        hyperpath::LinePathSegment::new($start, $end, hyperlimit::PredicatePolicy::STRICT)
            .expect("strict benchmark segment bounds")
    };
}

/// Supply the strict policy as the last constructor argument.
/// The call site handles any domain error from the concrete type.
macro_rules! strict_new {
    ($type:ty; $($argument:expr),+ $(,)?) => {
        <$type>::new(
            $($argument,)*
            hyperlimit::PredicatePolicy::STRICT,
        )
    };
}

mod arcs;
mod bezier;
mod cam;
mod lines;
mod pcb;
mod routing;
mod specctra;

/// Run a fixed operation and validate its result outside any timed loop.
pub(super) trait Cases {
    /// Register a unique label, the measured operation and its acceptance
    /// check. A runner may filter labels before invoking either closure.
    fn case<T>(&mut self, name: &'static str, run: impl Fn() -> T, check: impl FnOnce(&T));

    /// Require a successful return. A report inside that result can still
    /// encode rejection or uncertainty, which the supplied check must inspect.
    fn fallible<T, E: std::fmt::Debug>(
        &mut self,
        name: &'static str,
        run: impl Fn() -> Result<T, E>,
        check: impl FnOnce(&T),
    ) {
        self.case(name, run, |result| match result {
            Ok(value) => check(value),
            Err(error) => panic!("{name} failed to produce a report with {error:?}"),
        });
    }
}

/// Register fixtures in benchmark order, including deliberately failing
/// candidates alongside the corresponding accepted constructions.
pub(super) fn register(c: &mut impl Cases) {
    lines::register(c);
    bezier::register(c);
    arcs::register(c);
    pcb::register(c);
    routing::register(c);
    specctra::register(c);
    cam::register(c);
}

/// Retain the measured integer-to-rational construction even for zero and one.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Form an exact ratio. Every fixture uses a positive denominator.
fn rq(numerator: i64, denominator: i64) -> Real {
    Real::new(Rational::new(numerator) / Rational::new(denominator))
}

/// Construct a point from signed grid coordinates.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Lift two rational coordinates with independent positive denominators.
fn pq(x_num: i64, x_den: i64, y_num: i64, y_den: i64) -> Point2 {
    Point2::new(rq(x_num, x_den), rq(y_num, y_den))
}

/// Check the number and nesting of bounded walks. The fixtures here have
/// only material boundaries and first-level holes. Every remaining walk
/// must be exterior, without a containment blocker.
fn roles(
    roles: &[hyperpath::CurveArrangementLoopRoleReport],
    material: usize,
    holes: usize,
    exterior: usize,
) {
    use hyperpath::CurveArrangementLoopRoleClass::{Exterior, Hole, Material};
    assert_eq!(roles.len(), material + holes + exterior);
    for (class, expected) in [(Material, material), (Hole, holes), (Exterior, exterior)] {
        assert_eq!(
            roles.iter().filter(|role| role.class == class).count(),
            expected
        );
    }
    for role in roles {
        assert!(role.blocker.is_none());
        match role.class {
            Material => assert_eq!(role.containment_depth, Some(0)),
            Hole => assert_eq!(role.containment_depth, Some(1)),
            Exterior => assert!(role.containment_depth.is_none()),
            hyperpath::CurveArrangementLoopRoleClass::Uncertain => panic!("undecided loop role"),
        }
    }
}

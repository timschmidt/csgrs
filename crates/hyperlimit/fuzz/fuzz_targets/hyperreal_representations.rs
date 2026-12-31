//! Fuzz predicate consumption of 20 fixed scalar recipes and four opaque graph recipes.
//!
//! The fixed recipes assert all eight public structural kinds before nonzero
//! rational scaling. They do not enumerate every private certificate or arbitrary
//! composition. Each decoded input visits 24 carriers and one rotated partner per
//! carrier, under STRICT or APPROXIMATE_512 selected by the stride byte's high bit.
//! Translation/shear fixtures compare orientation reversal and scalar/sequential/
//! parallel batch values, and require a source point to classify On its line.
//! All orientations must be certified with the sign of the integer determinant
//! of the edge deltas. Disjoint rational intervals for the unscaled recipes
//! determine signs and pairwise order, reversed together for negative scales.
//!
//! The typed libFuzzer macro rejects short/undecodable bytes before these checks.
//! Its generated initializer configures libFuzzer; its input function can instead
//! write decoded-input diagnostics when RUST_LIBFUZZER_DEBUG_PATH is set, then
//! reject the input. The generated inner runner contains the body below. Those
//! functions are inside an anonymous constant; source module documentation does
//! not provide attached Rustdoc for every generated item.
//!
//! Graph depth is limited to 1–8 update rounds, but no independent total work,
//! memory, cancellation, or execution-time budget is enforced here. External fuzz
//! containment is needed; policy precision alone does not bound the whole target.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(input: Input) -> ()`")]
#![no_main]

#[path = "../../tests/support/certified.rs"]
mod receipt;

use arbitrary::Arbitrary;
use hyperlimit::{
    LineSide, Point2, Sign, classify_point_line, classify_real_sign, compare_reals, orient2,
    orient2_batch, orient2_batch_parallel,
};
use hyperreal::{Rational, Real, StructuralKind};
use libfuzzer_sys::fuzz_target;
use receipt::certified;

/// Byte-derived controls for carrier scale, edge deltas, pairing, policy, and graph shape.
///
/// The same stride byte selects policy, pairing, and recursive depth; these choices
/// are correlated. Signed shear is also reinterpreted as u8 for graph opcodes.
#[derive(Clone, Copy, Debug, Arbitrary)]
struct Input {
    /// Signed numerator for the rational offset added only to edge y deltas.
    offset_numerator: i16,
    /// Offset denominator minus one, admitting denominators 1..=256.
    offset_denominator: u8,
    /// Signed scale numerator; zero is replaced by one, then divided by two.
    scale: i8,
    /// Selects a positive rational x step with magnitude numerator 1..=7.
    x_step: u8,
    /// Selects a negative rational y step with magnitude numerator 1..=7.
    y_step: u8,
    /// Integer shear in triangle deltas and, cast to u8, opaque update selector.
    shear: i8,
    /// Partner rotation modulo 24, policy high bit, and graph depth modulo eight.
    representation_stride: u8,
}

impl Input {
    /// Return order keys for the 24 scaled values. Each entry before scaling
    /// is floor(1000 times the unscaled value). The bins are disjoint within
    /// a packet. The sole zero bin is the exact unit-circle identity.
    /// Nonzero scaling preserves order up to the sign of the scale.
    ///
    /// The archived bounds.py checks these bins by rational interval arithmetic
    /// with Taylor remainders. The keys only supply expected comparisons.
    /// Predicate operands retain their original exact representations.
    fn order_keys(self) -> [i32; 24] {
        /// The twenty fixed carriers followed by sin(e), cos(e), and zero.
        const FIXED: [i32; 23] = [
            1500, 3141, 9869, 318, 8539, 865, 4442, 26828, 141, 37941, 1414, 7389, 1098, 1693, 761,
            301, 1584, 587, 726, 841, 410, -912, 0,
        ];
        /// First opcode by row and number of updates minus one by column.
        const RECURSIVE: [[i32; 8]; 4] = [
            [-481, 886, 1197, 285, 281, 960, 1333, 421],
            [877, 1180, 268, 265, 965, 1342, 430, 417],
            [661, -250, -248, 969, 1350, 439, 425, 910],
            [-1413, -988, 550, 714, -198, -197, 980, 1372],
        ];
        let mut keys = [0; 24];
        keys[..23].copy_from_slice(&FIXED);
        keys[23] = RECURSIVE[usize::from(self.shear as u8 % 4)]
            [usize::from(self.representation_stride % 8)];
        if self.scale < 0 {
            keys.map(|key| -key)
        } else {
            keys
        }
    }

    /// Sign of the determinant after cancelling the two shared translations.
    /// Multiply by the positive product of the three input denominators. All
    /// products fit i64 for byte-sized steps, signed shear and an i16 offset.
    fn orientation(self) -> Sign {
        let x_num = i64::from(self.x_step % 7) + 1;
        let x_den = i64::from(self.x_step % 5) + 1;
        let y_num = -(i64::from(self.y_step % 7) + 1);
        let y_den = i64::from(self.y_step % 5) + 1;
        let offset_num = i64::from(self.offset_numerator);
        let offset_den = i64::from(self.offset_denominator) + 1;
        let shear = i64::from(self.shear);
        // The edges are (x, shear + offset) and (-shear, y + offset).
        let determinant = x_num * (y_num * offset_den + offset_num * y_den)
            + shear * (shear * offset_den + offset_num) * x_den * y_den;
        match determinant.cmp(&0) {
            std::cmp::Ordering::Less => Sign::Negative,
            std::cmp::Ordering::Equal => Sign::Zero,
            std::cmp::Ordering::Greater => Sign::Positive,
        }
    }
}

fuzz_target!(|input: Input| {
    let scale = if input.scale == 0 { 1 } else { input.scale };
    let scale = rational(i16::from(scale), 1);
    let offset = rational(input.offset_numerator, input.offset_denominator);
    // Nonzero rational scaling is intended to retain each recipe's certificate
    // family, though kinds are asserted only before scaling. Keep the arbitrary
    // offset in edge deltas: adding it to carriers can change certificate families.
    let mut representatives = representative_values();
    representatives.extend(opaque_graph_values(
        input.representation_stride,
        input.shear as u8,
    ));
    let values: Vec<_> = representatives
        .into_iter()
        .map(|value| value * scale.clone())
        .collect();
    let x_step = signed_step(input.x_step, false);
    let y_step = signed_step(input.y_step, true);
    let shear = Real::from(i32::from(input.shear));
    let policy = if input.representation_stride & 0x80 != 0 {
        hyperlimit::PredicatePolicy::STRICT
    } else {
        hyperlimit::PredicatePolicy::APPROXIMATE_512
    };

    let expected = input.orientation();
    let keys = input.order_keys();
    assert_eq!(values.len(), keys.len());
    let stride = usize::from(input.representation_stride) % values.len();
    for (index, left) in values.iter().enumerate() {
        // Visit each recipe with one rotated partner per input. Across possible
        // strides every recipe pair is selectable without a quadratic inner loop;
        // this does not assert that a particular fuzz run visits every pair.
        let partner = (index + stride) % values.len();
        let right = &values[partner];
        let a = Point2::new(left.clone(), right.clone());
        let b = Point2::new(left + &x_step, right + &shear + &offset);
        let c = Point2::new(left - &shear, right + &y_step + &offset);

        assert_eq!(certified(orient2(&a, &b, &c, policy)), expected);
        assert_eq!(certified(orient2(&a, &c, &b, policy)), expected.reversed());
        let case = (a.clone(), b.clone(), c.clone());
        for results in [
            orient2_batch(core::slice::from_ref(&case), policy),
            orient2_batch_parallel(core::slice::from_ref(&case), policy),
        ] {
            assert_eq!(results.len(), 1);
            assert_eq!(certified(results[0]), expected);
        }
        assert_eq!(
            certified(classify_point_line(&a, &b, &a, policy)),
            LineSide::On
        );

        let sign = match keys[index].cmp(&0) {
            std::cmp::Ordering::Less => Sign::Negative,
            std::cmp::Ordering::Equal => Sign::Zero,
            std::cmp::Ordering::Greater => Sign::Positive,
        };
        assert_eq!(certified(classify_real_sign(left, policy)), sign);
        assert_eq!(
            certified(compare_reals(left, right, policy)),
            keys[index].cmp(&keys[partner])
        );
    }
});

/// Construct numerator / (denominator + 1) exactly, with denominator in 1..=256.
///
/// Unlike the invariant target's helper, this does not reduce the input byte modulo
/// 16. The positive denominator justifies the constructor expect.
fn rational(numerator: i16, denominator: u8) -> Real {
    Real::new(
        Rational::fraction(i64::from(numerator), u64::from(denominator) + 1)
            .expect("nonzero fuzz denominator"),
    )
}

/// Construct a nonzero signed step using numerator 1..=7 and denominator 1..=5.
///
/// Both are derived from the same raw byte; negative chooses the numerator sign.
fn signed_step(raw: u8, negative: bool) -> Real {
    let magnitude = i16::from(raw % 7) + 1;
    rational(if negative { -magnitude } else { magnitude }, raw % 5)
}

/// Build 20 fixed recipes and assert their ordered public structural kinds.
///
/// Includes rational, pi powers/inverse, constant products/offsets, roots,
/// exponential/logarithmic, rational-angle trig, and opaque sin(1) values. The
/// expected kind list covers eight public kinds, not all private class tags: the
/// separate integration corpus also contains Pow10 and Pow2 recipes. Assertions
/// precede fuzzed scaling and do not check the resulting scaled representation.
///
/// Expects fixed valid domains for roots, logarithms, inverse/division, and tangent;
/// panics if construction fails or a recipe's public kind changes.
fn representative_values() -> Vec<Real> {
    let pi = Real::pi();
    let e = Real::e();
    let pi_squared = &pi * &pi;
    let sqrt_two = Real::from(2_i32).sqrt().expect("positive");
    let ln_two = Real::from(2_i32).ln().expect("positive");
    let ln_three = Real::from(3_i32).ln().expect("positive");
    let values = vec![
        Real::new(Rational::fraction(3, 2).expect("valid rational")),
        pi.clone(),
        pi_squared.clone(),
        pi.clone().inverse().expect("pi is nonzero"),
        &pi * &e,
        (&e / &pi).expect("pi is nonzero"),
        &pi * &sqrt_two,
        &pi_squared * &e,
        &pi - Real::from(3_i32),
        &(&pi_squared * &e) * &sqrt_two,
        sqrt_two,
        Real::from(2_i32).exp().expect("finite exponential"),
        ln_three.clone(),
        (Real::from(2_i32) * &e)
            .ln()
            .expect("positive logarithm input"),
        &ln_two * &ln_three,
        Real::from(2_i32).log10().expect("positive"),
        Real::from(3_i32).log2().expect("positive"),
        Real::new(Rational::fraction(1, 5).expect("valid rational")).sin_pi(),
        Real::new(Rational::fraction(1, 5).expect("valid rational"))
            .tan_pi()
            .expect("not a pole"),
        Real::new(Rational::one()).sin(),
    ];
    assert_eq!(
        values
            .iter()
            .map(|value| value.detailed_facts().symbolic.kind)
            .collect::<Vec<_>>(),
        vec![
            StructuralKind::ExactRational,
            StructuralKind::PiLike,
            StructuralKind::PiLike,
            StructuralKind::PiLike,
            StructuralKind::ExpLike,
            StructuralKind::ExpLike,
            StructuralKind::SqrtLike,
            StructuralKind::ProductConstant,
            StructuralKind::ProductConstant,
            StructuralKind::ProductConstant,
            StructuralKind::SqrtLike,
            StructuralKind::ExpLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::LogLike,
            StructuralKind::TrigExact,
            StructuralKind::TrigExact,
            StructuralKind::ComputableOpaque,
        ]
    );
    values
}

/// Construct sin(e), cos(e), their squared-norm-minus-one identity, and a recursive graph.
///
/// The identity remains ComputableOpaque and must certify zero after scaling.
/// The fourth recipe starts at sin(e)+cos(e), then
/// applies 1–8 updates chosen cyclically among sine, cosine, squaring-plus-sine,
/// and addition of cosine. Squaring uses two references to the same predecessor.
/// All four public kinds must be opaque or this helper panics. The depth bound
/// limits recipe construction rounds, not total evaluation work or memory.
fn opaque_graph_values(depth_seed: u8, opcode_seed: u8) -> Vec<Real> {
    let sine = Real::e().sin();
    let cosine = Real::e().cos();
    let terminal_identity = &sine * &sine + &cosine * &cosine - Real::one();
    let mut recursive = &sine + &cosine;

    // Computable expression trees have no finite exhaustive enumeration. Grow
    // a bounded but variable-depth DAG on every execution so libFuzzer can
    // explore nesting, sharing, unary kernels, and binary graph composition in
    // addition to the finite class/node discriminant matrices in integration
    // tests.
    for level in 0..=usize::from(depth_seed % 8) {
        recursive = match (usize::from(opcode_seed) + level) % 4 {
            0 => recursive.sin(),
            1 => recursive.cos(),
            2 => &recursive * &recursive + &sine,
            3 => &recursive + &cosine,
            _ => unreachable!(),
        };
    }

    let values = vec![sine, cosine, terminal_identity, recursive];
    assert!(
        values.iter().all(|value| {
            value.detailed_facts().symbolic.kind == StructuralKind::ComputableOpaque
        })
    );
    values
}

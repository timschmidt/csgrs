//! Canonical scalar policy for HyperDRC.
//!
//! Internal measurements, coordinates, rule values, and computed quantities
//! use [`Scalar`]. Primitive floats are reserved for named input/output
//! adapters that must interoperate with finite external formats.
//!
//! The Boolean helpers test for positive proof under STRICT. If the
//! comparison is unresolved, both a relation and its opposite return false.
//! Use `try_compare` for required orderings so the caller can surface
//! uncertainty. These optional queries alone provide no work budget.

#[cfg(test)]
use hyperreal::Rational;
use hyperreal::Real;
use serde::{Deserialize, Deserializer};
use std::cmp::Ordering;

use hyperlimit::{PredicatePolicy, Sign};

/// HyperDRC's sole internal scalar type.
pub type Scalar = Real;

/// Return the STRICT ordering if decided, discarding the reason on refusal.
pub(crate) fn compare(left: &Scalar, right: &Scalar) -> Option<Ordering> {
    compare_with_policy(left, right, crate::PREDICATE_POLICY)
}

/// Required scalar ordering, retaining uncertainty and shared-budget denial.
pub(crate) fn try_compare(
    left: &Scalar,
    right: &Scalar,
) -> Result<Ordering, crate::PcbGeometryUncertainty> {
    crate::operations::evaluate("scalar-comparison", None, || {
        compare(left, right).ok_or_else(|| {
            crate::operations::failure(
                "scalar-comparison",
                None,
                "ordering unavailable under STRICT",
            )
        })
    })
}

/// Required scalar ratio, retaining a denied or invalid division.
pub(crate) fn try_divide(
    numerator: &Scalar,
    denominator: &Scalar,
) -> Result<Scalar, crate::PcbGeometryUncertainty> {
    crate::operations::evaluate("scalar-division", None, || {
        (numerator / denominator)
            .map_err(|error| crate::operations::failure("scalar-division", None, error))
    })
}

/// Keep a decided ordering under the supplied policy and map unknown to `None`.
/// This drops the receipt, including any qualification allowed by the policy.
pub(crate) fn compare_with_policy(
    left: &Scalar,
    right: &Scalar,
    policy: PredicatePolicy,
) -> Option<Ordering> {
    hyperlimit::compare_reals(left, right, policy).value()
}

/// Return the STRICT sign if decided, discarding the reason on refusal.
pub(crate) fn sign(value: &Scalar) -> Option<Sign> {
    sign_with_policy(value, crate::PREDICATE_POLICY)
}

/// Extract the decided sign or `None`, losing the policy receipt and refusal reason.
pub(crate) fn sign_with_policy(value: &Scalar, policy: PredicatePolicy) -> Option<Sign> {
    hyperlimit::classify_real_sign(value, policy).value()
}

/// Whether two internal scalars are certified equal under the workspace policy.
pub(crate) fn eq(left: &Scalar, right: &Scalar) -> bool {
    compare(left, right) == Some(Ordering::Equal)
}

/// Whether two internal scalars are certified unequal under the workspace policy.
pub(crate) fn ne(left: &Scalar, right: &Scalar) -> bool {
    matches!(
        compare(left, right),
        Some(Ordering::Less | Ordering::Greater)
    )
}

/// Require certified strict ordering in impedance tests and the finite
/// distance reference. An undecided order returns false.
#[cfg(test)]
pub(crate) fn lt(left: &Scalar, right: &Scalar) -> bool {
    compare(left, right) == Some(Ordering::Less)
}

/// Whether `left <= right` is certified under the workspace policy.
pub(crate) fn le(left: &Scalar, right: &Scalar) -> bool {
    matches!(compare(left, right), Some(Ordering::Less | Ordering::Equal))
}

/// Whether `left > right` is certified under the workspace policy.
pub(crate) fn gt(left: &Scalar, right: &Scalar) -> bool {
    compare(left, right) == Some(Ordering::Greater)
}

/// Whether `left >= right` is certified under the workspace policy.
pub(crate) fn ge(left: &Scalar, right: &Scalar) -> bool {
    matches!(
        compare(left, right),
        Some(Ordering::Greater | Ordering::Equal)
    )
}

/// Trim surrounding whitespace and parse the exact source spelling, retaining
/// syntax, zero-denominator and construction errors for input diagnostics.
pub(crate) fn parse_source_value(token: &str) -> Result<Scalar, hyperreal::Problem> {
    token.trim().parse()
}

/// Accept the same scalar syntax at boundaries that only distinguish success
/// from rejection. A successful parse never rounds through a binary float.
pub(crate) fn parse_source_scalar(token: &str) -> Option<Scalar> {
    parse_source_value(token).ok()
}

/// Construct an exact scalar from a trusted integer, decimal, fraction or
/// scientific literal with optional surrounding whitespace.
///
/// # Panics
///
/// Panics on invalid input or scalar construction failure. For untrusted
/// text use `token.trim().parse::<Scalar>()` to retain the error.
pub fn scalar(token: &str) -> Scalar {
    parse_source_scalar(token).expect("trusted HyperDRC scalar literal must be a rational")
}

/// Divide an internal scalar by the exact, nonzero integer two.
///
/// Keeping this invariant operation infallible prevents callers from silently
/// discarding geometry through a `Real` division error branch that cannot be
/// reached for this denominator.
pub(crate) fn half(value: &Scalar) -> Scalar {
    (value.clone() / Scalar::from(2_u8))
        .expect("division by the exact nonzero scalar two cannot fail")
}

/// Map JSON null to absence and parse a numeric token directly as a [`Scalar`].
///
/// Read the original spelling before a generic JSON number can round it.
/// A prebuilt JSON value can supply only its retained digits. Strings,
/// containers and booleans fail scalar parsing. Malformed JSON fails in
/// the deserializer. The raw token is owned to support reader input.
pub(crate) fn deserialize_optional<'de, D>(deserializer: D) -> Result<Option<Scalar>, D::Error>
where
    D: Deserializer<'de>,
{
    let token = Option::<Box<serde_json::value::RawValue>>::deserialize(deserializer)?;
    token
        .map(|raw| parse_source_value(raw.get()).map_err(serde::de::Error::custom))
        .transpose()
}

#[cfg(test)]
/// Exercise exact scalar input through text, JSON and resolved rule thresholds.
mod tests {
    use super::*;

    /// Check one tenth against an independently constructed fraction.
    #[test]
    fn decimal_input_is_retained_exactly() {
        let parsed = parse_source_scalar("0.1").expect("decimal should parse");
        let expected = Scalar::new(Rational::fraction(1, 10).unwrap());

        assert_eq!(parsed, expected);
    }

    /// Reject nonfinite spellings at the source boundary.
    #[test]
    fn primitive_float_spellings_are_not_internal_scalars() {
        assert!(parse_source_scalar("NaN").is_none());
        assert!(parse_source_scalar("inf").is_none());
    }

    /// Protect adjacent decimal thresholds, wide integers and exponents outside binary64.
    #[test]
    fn json_rule_tokens_survive_loading_and_override_resolution() {
        use crate::config::{RuleConfig, RuleOverrides, effective_rules};

        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("rules.json");
        std::fs::write(
            &path,
            r#"{
                "clearance":0.10000000000000001,
                "keepout":0.1,
                "min_area":1e-400,
                "max_layer_area":18446744073709551617,
                "min_width":null,
                "assembly":{"component_edge_clearance":0.20000000000000001},
                "stackup":{"finished_thickness":1.60000000000000001}
            }"#,
        )
        .unwrap();
        let config = RuleConfig::load(&path).unwrap();
        let rules = effective_rules(&config, RuleOverrides::default());
        assert_eq!(
            rules.clearance,
            scalar("10000000000000001/100000000000000000")
        );
        assert!(
            try_compare(&rules.clearance, &rules.keepout)
                .unwrap()
                .is_gt()
        );
        assert_eq!(rules.min_area * scalar("1e400"), Scalar::from(1));
        assert_eq!(
            config.max_layer_area.unwrap(),
            Scalar::from(u64::MAX) + Scalar::from(2)
        );
        assert_eq!(
            rules.assembly.component_edge_clearance,
            scalar("20000000000000001/100000000000000000")
        );
        assert_eq!(
            config.stackup.unwrap().finished_thickness,
            Some(scalar("160000000000000001/100000000000000000"))
        );
        assert_eq!(config.min_width, None);
    }

    /// Accept unquoted JSON numbers only, preserving the distinction between null and zero.
    #[test]
    fn json_rule_syntax_remains_numeric() {
        use crate::config::RuleConfig;

        for token in [
            r#""0.1""#, r#""1/3""#, "true", "{}", "[]", "1/3", "1e", "NaN",
        ] {
            let text = format!(r#"{{"clearance":{token}}}"#);
            assert!(serde_json::from_str::<RuleConfig>(&text).is_err(), "{text}");
        }
        for token in ["-0", "0.0", "0E+9"] {
            let text = format!(r#"{{"clearance":{token}}}"#);
            let rules: RuleConfig = serde_json::from_reader(text.as_bytes()).unwrap();
            assert_eq!(rules.clearance, Some(Scalar::from(0)));
        }
    }

    /// Exercise decimal and negative-exponent tokens on an optional field.
    #[test]
    fn json_number_deserialization_preserves_decimal_value() {
        #[derive(Deserialize)]
        /// Minimal rule field using the same adapter as full configurations.
        struct Input {
            /// Optional exact threshold decoded from a JSON number.
            #[serde(default, deserialize_with = "deserialize_optional")]
            value: Option<Scalar>,
        }

        let input: Input = serde_json::from_str(r#"{"value": 0.1}"#).unwrap();
        assert_eq!(input.value, Some(scalar("0.1")));

        let input: Input = serde_json::from_str(r#"{"value": 7.78437e-005}"#).unwrap();
        assert_eq!(input.value, Some(scalar("0.0000778437")));
    }

    /// Require exact powers of ten for both signs of the exponent.
    #[test]
    fn scientific_input_is_retained_as_an_exact_power_of_ten() {
        assert_eq!(parse_source_scalar("1e-9"), Some(scalar("0.000000001")));
        assert_eq!(parse_source_scalar("2.5E3"), Some(scalar("2500")));
    }
}

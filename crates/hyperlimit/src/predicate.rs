//! Predicate values, local certainty receipts and policy-controlled escalation.
//!
//! These records describe decisions about the supplied geometry. They do not
//! validate that geometry, retain its construction history, or enforce a total
//! resource budget. Public outcome constructors trust their caller's evidence.

/// A negative, zero or positive classification, interpreted with its certainty.
///
/// In a certified outcome this is the mathematical sign. An approximate
/// terminal may report [`Self::Zero`] for an enclosure containing zero without
/// proving equality; keep the accompanying [`Certainty`].
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Sign {
    /// Strictly negative.
    Negative,
    /// Zero; exact equality only when the accompanying decision is certified.
    Zero,
    /// Strictly positive.
    Positive,
}

impl Sign {
    /// Returns the opposite sign.
    pub const fn reversed(self) -> Self {
        match self {
            Self::Negative => Self::Positive,
            Self::Zero => Self::Zero,
            Self::Positive => Self::Negative,
        }
    }
}

/// Qualification of the local predicate decision, separate from its dispatch stage.
///
/// Both [`Self::Exact`] and [`Self::Filtered`] certify the reported value.
/// [`Self::Approximate`] records use of an authorized terminal, including the
/// conservative qualification of a replayed composite predicate. None of these
/// variants certifies the fidelity or topology of the input construction.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Certainty {
    /// The result follows from structural information, exact arithmetic or certified refinement.
    Exact,
    /// A conservative filter certifies the result, for example from term signs or enclosures.
    Filtered,
    /// The result follows from a policy-authorized terminal approximation.
    Approximate,
}

/// What a Real value or predicate currently knows about a sign.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum SignKnowledge {
    /// The sign is known with the given certainty.
    Known {
        /// Known sign.
        sign: Sign,
        /// Certainty level for the sign.
        certainty: Certainty,
    },
    /// The value is known to be nonzero but its sign has not been exposed.
    NonZero,
    /// The sign cannot be decided without escalation.
    Unknown,
}

impl SignKnowledge {
    /// Construct exactly known sign knowledge.
    pub const fn exact(sign: Sign) -> Self {
        Self::Known {
            sign,
            certainty: Certainty::Exact,
        }
    }

    /// Construct sign knowledge produced by a conservative filter.
    pub const fn filtered(sign: Sign) -> Self {
        Self::Known {
            sign,
            certainty: Certainty::Filtered,
        }
    }

    /// Return the concrete sign if known, discarding its certainty qualification.
    ///
    /// Match [`Self::Known`] directly when subsequent decisions need the receipt.
    pub const fn sign(self) -> Option<Sign> {
        match self {
            Self::Known { sign, .. } => Some(sign),
            Self::NonZero | Self::Unknown => None,
        }
    }
}

/// Dispatch metadata for a decision or non-decision, independent of certainty.
///
/// This is not a proof object or a chronological trace. In particular, exact
/// normal-form work may run after refinement, and composite outcomes retain a
/// ranked stage rather than every child's history.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum Escalation {
    /// Decided using structural Real facts.
    Structural,
    /// A predicate-specific filter decided or stopped evaluation.
    Filter,
    /// Decided using exact Real arithmetic.
    Exact,
    /// Refinement or the policy-authorized terminal supplied the result.
    Refined,
    /// Not decided by the enabled stages.
    Undecided,
}

/// Exact determinant kernel selected for a predicate.
///
/// This is intentionally a predicate-layer description, not a scalar or matrix
/// implementation type. Higher layers can observe which certified geometric
/// schedule decided the topology without depending on the internal `Real`
/// expression tree or on a particular determinant storage representation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ExactPredicateKernel {
    /// Rational 2x2 determinant for 2D orientation.
    Orient2RationalDet2,
    /// Rational translated 3x3 determinant for 3D orientation.
    Orient3RationalDet3,
    /// Rational lifted 3x3 determinant for the 2D in-circle predicate.
    Incircle2RationalLiftedDet3,
    /// Rational lifted 4x4 determinant for the 3D in-sphere predicate.
    Insphere3RationalLiftedDet4,
}

/// Advisory determinant schedule selected from retained geometric facts.
///
/// This is a schedule hint, not a correctness certificate. It lets retained
/// predicates and higher crates reuse object-level facts such as sparse support,
/// dyadic coordinates, or shared denominators before constructing generic
/// `Real` expressions. The exact predicate report remains the certificate for
/// any topology decision. This preserves the exact-computation boundary between
/// geometric object structure and arithmetic packages.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum DeterminantScheduleHint {
    /// Some fixed points have certified sparse support and no fixed point has
    /// unknown zero status, so a sparse determinant schedule is a candidate.
    ///
    /// Sparse exact determinant formulas are classical arithmetic-package
    /// choices. They should still be paired with exact reduction schedules such
    /// as fraction-free elimination when appropriate.
    SparseSupportCandidate {
        /// Exact predicate kernel shape that would consume the schedule.
        kernel: ExactPredicateKernel,
        /// Number of fixed points with origin or one-hot support.
        fixed_sparse_points: u32,
    },
    /// Every fixed coordinate has one shared reduced denominator.
    ///
    /// Keep the borrowed geometric-object scale available instead of immediately expanding every
    /// coordinate as an independent scalar rational.
    SharedDenominatorCandidate {
        /// Exact predicate kernel shape that would consume the schedule.
        kernel: ExactPredicateKernel,
    },
    /// Every fixed coordinate is dyadic, allowing shift-oriented exact rational
    /// schedules when the query coordinates are compatible.
    DyadicCandidate {
        /// Exact predicate kernel shape that would consume the schedule.
        kernel: ExactPredicateKernel,
    },
    /// Fixed coordinates are exact rational, but no more specific retained
    /// structure has been exposed.
    ExactRationalKernel {
        /// Exact predicate kernel shape that would consume the schedule.
        kernel: ExactPredicateKernel,
    },
    /// The retained facts do not certify a fixed exact-rational determinant
    /// schedule; the generic `Real` predicate path is the honest fallback.
    GenericRealFallback,
}

/// Predicate result carrying local certainty or an explicit unresolved outcome.
///
/// A decided result can be approximate; inspect `certainty` before using it as
/// an exact fact. These publicly constructible records do not verify evidence,
/// input identity, policy admissibility or consistency between value and stage.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum PredicateOutcome<T> {
    /// The predicate was decided.
    Decided {
        /// Decided predicate value.
        value: T,
        /// Certainty level for the result.
        certainty: Certainty,
        /// Stage reported for this decision. A composite can report the
        /// highest-ranked stage it consumed, even if another comparison
        /// supplied the decisive separation.
        stage: Escalation,
    },
    /// Evaluation stopped before a complete decision or report was available.
    Unknown {
        /// Capability or storage required to complete the result.
        needed: RefinementNeed,
        /// Stage at which evaluation stopped.
        stage: Escalation,
    },
}

impl<T> PredicateOutcome<T> {
    /// Construct a decided predicate outcome.
    ///
    /// Stores the supplied fields without validating the claimed proof or policy.
    pub const fn decided(value: T, certainty: Certainty, stage: Escalation) -> Self {
        Self::Decided {
            value,
            certainty,
            stage,
        }
    }

    /// Construct an undecided predicate outcome.
    ///
    /// Stores the caller's diagnostic hint; it does not establish impossibility
    /// or that a particular resource limit was reached.
    pub const fn unknown(needed: RefinementNeed, stage: Escalation) -> Self {
        Self::Unknown { needed, stage }
    }

    /// Return the decided value, or `None` when the outcome is unknown.
    ///
    /// Consumes the outcome and drops certainty, escalation and unresolved-reason
    /// metadata. Match the enum when downstream work must preserve those claims.
    #[inline]
    pub fn value(self) -> Option<T> {
        match self {
            Self::Decided { value, .. } => Some(value),
            Self::Unknown { .. } => None,
        }
    }
}

impl PredicateOutcome<bool> {
    /// Combine two predicate outcomes with logical conjunction.
    ///
    /// A decided `false` operand is sufficient even when the other operand is
    /// unknown. Two decided `true` operands retain the weaker certainty and
    /// later escalation stage.
    /// Both operands have already been evaluated. When both are false, the left
    /// receipt wins; otherwise an unresolved result preserves the first unknown
    /// operand. This is sufficient evidence for the conjunction, not a history
    /// of all computations or a search for the strongest available receipt.
    pub const fn and(self, other: Self) -> Self {
        match (self, other) {
            (
                Self::Decided {
                    value: false,
                    certainty,
                    stage,
                },
                _,
            )
            | (
                _,
                Self::Decided {
                    value: false,
                    certainty,
                    stage,
                },
            ) => Self::decided(false, certainty, stage),
            (
                Self::Decided {
                    value: true,
                    certainty: left_certainty,
                    stage: left_stage,
                },
                Self::Decided {
                    value: true,
                    certainty: right_certainty,
                    stage: right_stage,
                },
            ) => Self::decided(
                true,
                weaker_certainty(left_certainty, right_certainty),
                later_stage(left_stage, right_stage),
            ),
            (Self::Unknown { needed, stage }, _) | (_, Self::Unknown { needed, stage }) => {
                Self::unknown(needed, stage)
            }
        }
    }

    /// Combine two predicate outcomes with logical disjunction.
    ///
    /// A decided `true` operand is sufficient even when the other operand is
    /// unknown. Two decided `false` operands retain the weaker certainty and
    /// later escalation stage.
    /// Both operands have already been evaluated. When both are true, the left
    /// receipt wins; otherwise an unresolved result preserves the first unknown
    /// operand. No child predicate is evaluated lazily by this method.
    pub const fn or(self, other: Self) -> Self {
        match (self, other) {
            (
                Self::Decided {
                    value: true,
                    certainty,
                    stage,
                },
                _,
            )
            | (
                _,
                Self::Decided {
                    value: true,
                    certainty,
                    stage,
                },
            ) => Self::decided(true, certainty, stage),
            (
                Self::Decided {
                    value: false,
                    certainty: left_certainty,
                    stage: left_stage,
                },
                Self::Decided {
                    value: false,
                    certainty: right_certainty,
                    stage: right_stage,
                },
            ) => Self::decided(
                false,
                weaker_certainty(left_certainty, right_certainty),
                later_stage(left_stage, right_stage),
            ),
            (Self::Unknown { needed, stage }, _) | (_, Self::Unknown { needed, stage }) => {
                Self::unknown(needed, stage)
            }
        }
    }
}

/// Join required child receipts in the order Exact, Filtered, Approximate.
const fn weaker_certainty(left: Certainty, right: Certainty) -> Certainty {
    match (left, right) {
        (Certainty::Approximate, _) | (_, Certainty::Approximate) => Certainty::Approximate,
        (Certainty::Filtered, _) | (_, Certainty::Filtered) => Certainty::Filtered,
        (Certainty::Exact, Certainty::Exact) => Certainty::Exact,
    }
}

/// Retain the higher-ranked stage, with a left bias on ties; this is not elapsed order.
const fn later_stage(left: Escalation, right: Escalation) -> Escalation {
    if escalation_rank(left) >= escalation_rank(right) {
        left
    } else {
        right
    }
}

/// Rank stage labels for composite metadata, placing Undecided after all decision stages.
const fn escalation_rank(stage: Escalation) -> u8 {
    match stage {
        Escalation::Structural => 0,
        Escalation::Filter => 1,
        Escalation::Exact => 2,
        Escalation::Refined => 3,
        Escalation::Undecided => 4,
    }
}

/// Capability or storage needed to complete a predicate or its report.
///
/// This is not an exhaustive error taxonomy, an exhaustion receipt or a promise
/// that further work will decide the result. Inspect the individual classifier's
/// input contract: some use [`Self::Unsupported`] for invalid input as well.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum RefinementNeed {
    /// Exact arithmetic is needed.
    ExactArithmetic,
    /// More Real refinement is needed.
    RealRefinement,
    /// The Real-backed predicate pipeline cannot decide this case.
    Unsupported,
    /// A required buffer could not be reserved. The requested capacity may
    /// be unrepresentable or the allocator may have refused it. Retry only
    /// if the storage conditions change. Increasing precision cannot help.
    StorageUnavailable,
}

/// Diagnostic carried from an unresolved predicate into a consuming operation.
///
/// Both fields come from one [`PredicateOutcome::Unknown`]. A
/// [`RefinementNeed::StorageUnavailable`] records a failed reservation.
/// It carries neither the allocator error nor a configured budget. Other
/// needs describe missing capabilities. None guarantees a successful retry.
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct PredicateRefinement {
    /// Capability or storage requested by the classifier for this input.
    pub needed: RefinementNeed,
    /// Dispatch stage reported for the unresolved decision.
    pub stage: Escalation,
}

impl core::fmt::Display for PredicateRefinement {
    /// Keep both classifier labels visible when a consumer prints its cause.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "refinement request {:?} at stage {:?}",
            self.needed, self.stage
        )
    }
}

/// Expose the outstanding request as the cause of a required decision failure.
impl core::error::Error for PredicateRefinement {}

/// Predicate escalation policy shared with downstream geometry algorithms.
///
/// The private byte representation keeps operation contexts compact and prevents
/// callers from constructing policy states that Hyperlimit does not understand.
/// It selects terminal permission, not a cumulative work, memory or cancellation
/// budget. Permitting approximation does not make every decision approximate.
#[repr(transparent)]
#[derive(Clone, Copy, Debug, Eq, Hash, PartialEq)]
pub struct PredicatePolicy(
    /// Terminal permission: zero is certified-only and one permits the -512 terminal.
    u8,
);

impl PredicatePolicy {
    /// Topology is decided only by exact or certified-refinement paths.
    pub const STRICT: Self = Self(0);

    /// Permit a terminal at computable precision -512 after the enabled proof attempts fail.
    ///
    /// The sign resolver uses a certified rational enclosure and reports zero
    /// when it contains zero; that terminal result is marked approximate. The
    /// precision is an exponent in the scalar computation, not a universal
    /// absolute geometric tolerance or 512 significant digits.
    pub const APPROXIMATE_512: Self = Self(1);

    /// Minimum precision exponent requested by the shared sign resolvers.
    ///
    /// This bounds their refinement request, not total work or retained memory;
    /// subsequent exact normal-form and field algorithms have separate costs.
    pub const MAX_REFINEMENT_PRECISION: i32 = -512;

    /// Restricts this policy to certified stages, disabling its approximate
    /// terminal. Exact algebraic certificates may require this subpolicy even
    /// when their caller permits a qualified terminal predicate.
    pub const fn certified_only(self) -> Self {
        Self(self.0 & !Self::APPROXIMATE_512.0)
    }

    /// Terminal approximation precision, when one is authorized.
    ///
    /// Returns `None` for STRICT and `Some(-512)` for APPROXIMATE_512. The panic
    /// arm guards an invalid private byte state, unavailable through the public API.
    pub const fn final_approximation_precision(self) -> Option<i32> {
        match self.0 {
            0 => None,
            1 => Some(Self::MAX_REFINEMENT_PRECISION),
            _ => unreachable!(),
        }
    }

    /// Return whether this policy permits a result at `certainty`.
    ///
    /// Checks the label only; it does not verify the evidence or upgrade a result.
    pub const fn accepts(self, certainty: Certainty) -> bool {
        !matches!((self.0, certainty), (0, Certainty::Approximate))
    }
}

#[cfg(test)]
/// Source witnesses for policy representation, receipt composition and warm-state isolation.
mod tests {
    use super::*;

    /// Require a warm terminal identity to stay unresolved under certified-only policy.
    #[test]
    fn certified_subpolicy_refuses_a_warm_terminal_without_losing_exact_decisions() {
        use hyperreal::Real;
        let zero = (Real::e() + Real::one()).sin()
            - Real::e().sin() * Real::one().cos()
            - Real::e().cos() * Real::one().sin();
        assert!(matches!(
            crate::compare_reals(&zero, &Real::zero(), PredicatePolicy::APPROXIMATE_512),
            PredicateOutcome::Decided {
                certainty: Certainty::Approximate,
                ..
            }
        ));
        let certified = PredicatePolicy::APPROXIMATE_512.certified_only();
        assert!(matches!(
            crate::compare_reals(&zero, &Real::zero(), certified),
            PredicateOutcome::Unknown { .. }
        ));
        assert!(matches!(
            crate::compare_reals(&Real::one(), &Real::zero(), certified),
            PredicateOutcome::Decided {
                value: std::cmp::Ordering::Greater,
                certainty: Certainty::Exact | Certainty::Filtered,
                ..
            }
        ));
        assert_eq!(certified.certified_only(), certified);
        assert_eq!(
            PredicatePolicy::STRICT.certified_only(),
            PredicatePolicy::STRICT
        );
    }

    #[test]
    /// Check compact storage and the two supported terminal-precision settings.
    fn predicate_policy_is_one_byte_and_has_no_hidden_state() {
        assert_eq!(core::mem::size_of::<PredicatePolicy>(), 1);
        assert_eq!(
            PredicatePolicy::STRICT.final_approximation_precision(),
            None
        );
        assert_eq!(
            PredicatePolicy::APPROXIMATE_512.final_approximation_precision(),
            Some(PredicatePolicy::MAX_REFINEMENT_PRECISION)
        );
    }

    #[test]
    /// Check sufficient Boolean evidence, joined receipts and certainty admission.
    fn boolean_outcome_combinators_preserve_certainty_and_short_circuit_unknowns() {
        let exact_true = PredicateOutcome::decided(true, Certainty::Exact, Escalation::Structural);
        let filtered_true =
            PredicateOutcome::decided(true, Certainty::Filtered, Escalation::Filter);
        let approximate_true =
            PredicateOutcome::decided(true, Certainty::Approximate, Escalation::Refined);
        let exact_false = PredicateOutcome::decided(false, Certainty::Exact, Escalation::Exact);
        let filtered_false =
            PredicateOutcome::decided(false, Certainty::Filtered, Escalation::Filter);
        let approximate_false =
            PredicateOutcome::decided(false, Certainty::Approximate, Escalation::Refined);
        let unknown =
            PredicateOutcome::unknown(RefinementNeed::RealRefinement, Escalation::Undecided);

        assert_eq!(
            exact_true.and(approximate_true),
            PredicateOutcome::decided(true, Certainty::Approximate, Escalation::Refined)
        );
        assert_eq!(
            exact_true.and(filtered_true),
            PredicateOutcome::decided(true, Certainty::Filtered, Escalation::Filter)
        );
        assert_eq!(exact_false.and(unknown), exact_false);
        assert_eq!(unknown.and(exact_false), exact_false);
        assert_eq!(unknown.and(exact_true), unknown);
        assert_eq!(unknown.or(exact_true), exact_true);
        assert_eq!(exact_true.or(unknown), exact_true);
        assert_eq!(exact_false.or(unknown), unknown);
        assert_eq!(unknown.or(exact_false), unknown);
        assert_eq!(
            exact_false.or(filtered_false),
            PredicateOutcome::decided(false, Certainty::Filtered, Escalation::Exact)
        );
        assert_eq!(approximate_false.or(filtered_false), approximate_false);
        assert_eq!(filtered_true.and(approximate_true), approximate_true);
        assert_eq!(exact_true.and(exact_true), exact_true);
        assert_eq!(
            exact_true.and(PredicateOutcome::decided(
                true,
                Certainty::Exact,
                Escalation::Undecided,
            )),
            PredicateOutcome::decided(true, Certainty::Exact, Escalation::Undecided)
        );

        assert!(PredicatePolicy::STRICT.accepts(Certainty::Exact));
        assert!(PredicatePolicy::STRICT.accepts(Certainty::Filtered));
        assert!(!PredicatePolicy::STRICT.accepts(Certainty::Approximate));
        assert!(PredicatePolicy::APPROXIMATE_512.accepts(Certainty::Approximate));
    }

    #[test]
    #[should_panic(expected = "internal error: entered unreachable code")]
    /// Exercise the internal invariant panic for a byte value public callers cannot construct.
    fn invalid_private_policy_state_is_rejected() {
        let _ = PredicatePolicy(2).final_approximation_precision();
    }

    /// The storage diagnostic has its own wire spelling. Older requests
    /// keep their previous names and round-trip with the unresolved stage.
    #[cfg(feature = "serde")]
    #[test]
    fn refinement_names_round_trip() {
        for (needed, name) in [
            (RefinementNeed::ExactArithmetic, "ExactArithmetic"),
            (RefinementNeed::RealRefinement, "RealRefinement"),
            (RefinementNeed::Unsupported, "Unsupported"),
            (RefinementNeed::StorageUnavailable, "StorageUnavailable"),
        ] {
            let request = PredicateRefinement {
                needed,
                stage: Escalation::Undecided,
            };
            let value = serde_json::to_value(request).unwrap();
            assert_eq!(
                value,
                serde_json::json!({"needed":name,"stage":"Undecided"})
            );
            assert_eq!(
                serde_json::from_value::<PredicateRefinement>(value).unwrap(),
                request
            );
        }
    }
}

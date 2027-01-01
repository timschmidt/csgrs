//! Symbolic constraints, exact polynomial computations and candidate certification.
//!
//! Build a [`Problem`] from [`Expr`] residuals and inspect its structure with
//! [`ProblemAnalysis`]. The [`direct`] solvers recognize particular equation
//! families. [`run_proposal`] reports numerical proposal diagnostics.
//! Convergence alone cannot establish feasibility. Check a candidate against
//! the original constraints and their domains with [`certification`] and
//! [`domain_certification`], retaining unresolved decisions and their reasons.
//!
//! [`root_isolation`] locates univariate roots. [`represented_root`] and
//! [`algebraic_fiber`] support further arithmetic and sign queries on selected
//! roots. A defining polynomial can have several real solutions. Retain the
//! isolating interval, point witness when present and required source relations
//! when passing a result to another operation. Each query specifies which
//! selection proofs the caller supplies and which checks it repeats.
//!
//! For a linear solve, inspect the candidate's residual replay and its
//! certainty. For [`project_origin_onto_simplex`], only
//! [`SimplexProjectionStatus::Certified`] proves minimal distance.
//! An unresolved comparison can leave a feasible point and an upper bound.
//!
//! Inspect [`PredicateOutcome`] for the certainty of a local decision.
//! The optional `expression-program` feature adds owned evaluation graphs.
//! Graph limits, enclosure precision and [`work_budget`] counters cover
//! different resources. None gives a total time or memory bound.

pub mod active_set;
pub mod affine;
pub mod algebraic;
pub mod algebraic_binary;
pub mod algebraic_fiber;
pub mod algebraic_mobius;
pub mod algebraic_polynomial_image;
pub mod algebraic_rational_image;
pub mod algebraic_sqrt;
pub mod algebraic_tensor_image;
pub mod alpha;
pub mod analysis;
pub mod bareiss;
pub mod batch;
pub mod bivariate_arithmetic;
pub mod bivariate_components;
pub mod bivariate_topology;
pub mod branches;
pub mod certification;
pub mod classification;
pub mod curve_resultant;
pub mod curve_substitution;
pub mod diagnostics;
pub mod direct;
pub mod domain;
pub mod domain_certification;
pub mod eval;
pub mod exact_factor;
#[cfg(feature = "expression-program")]
pub mod expression_program;
pub mod failed_constraints;
mod integer_interpolation;
pub mod interval;
pub mod jacobian;
pub mod linalg;
pub mod model;
pub mod modular_gcd;
pub mod ordered_field_resultant;
pub mod ordered_field_roots;
mod policy_division;
pub mod polynomial;
pub mod predicates;
pub mod quotient_ring;
pub mod radical_expression;
pub mod rank;
pub mod real_interval;
pub mod recursive_quadratic_field;
pub mod represented_root;
pub mod residual_replay;
pub mod resultant;
pub mod root_isolation;
mod root_sign;
pub mod selected_polynomial_field;
pub mod simplex_projection;
pub mod sketch;
mod sketch_arc_incidence;
mod sketch_arc_length;
mod sketch_arc_tangent;
pub mod sketch_builders;
pub mod sketch_certificates;
mod sketch_circle_tangent;
mod sketch_cubic_tangent;
pub mod sketch_degeneracy;
pub mod sketch_domains;
pub mod sketch_entity_domains;
pub mod sketch_failed_constraints;
pub mod sketch_fixtures;
mod sketch_oriented_angle;
mod sketch_projection;
pub mod sketch_units;
mod sketch_workplane_symmetry;
pub mod sketch_workplanes;
pub mod solver;
pub mod solver_block;
pub mod sparse_pattern;
mod sparse_rows;
pub mod symbolic;
pub mod tensor_resultant;
pub mod tensor_support;
#[cfg(test)]
mod test_support;
pub mod trivariate_arithmetic;
pub mod work_budget;

/// Reports supplied and required flag counts before any constraint replay.
///
pub use active_set::ActiveMaskLengthError;
/// Retains the active affine solve and any resulting candidate and full audit.
///
pub use active_set::ActiveSetAffineRegenerationReport;
/// Distinguishes mask and solve failures from rejection or uncertainty during replay.
///
pub use active_set::ActiveSetAffineRegenerationStatus;
/// Counts mask mismatches separately from violations, unknowns and replay failures.
///
pub use active_set::ActiveSetAuditReport;
/// Associates one source constraint and active flag with its residual and outcome.
///
pub use active_set::ActiveSetAuditRow;
/// Sets the replay policy and maximum number of mask updates.
///
pub use active_set::ActiveSetLoopConfig;
/// Pairs the mask entering a step with the proposed changes at the current candidate.
///
pub use active_set::ActiveSetLoopIteration;
/// Retains the iteration history and a final mask when one is available.
///
pub use active_set::ActiveSetLoopReport;
/// Separates a stable mask from a stopped, rejected or inconclusive iteration.
///
pub use active_set::ActiveSetLoopStatus;
/// Binds one set of quadratic root choices and records the resulting constraint audit.
///
pub use active_set::ActiveSetQuadraticCandidateReport;
/// Distinguishes an inadmissible root combination from one still awaiting a decision.
///
pub use active_set::ActiveSetQuadraticCandidateStatus;
/// Caps the number of regenerated candidates and configures their certification.
///
pub use active_set::ActiveSetQuadraticRegenerationConfig;
/// Retains the direct quadratic results and the audits of generated assignments.
///
pub use active_set::ActiveSetQuadraticRegenerationReport;
/// Separates candidate limits and storage failures from an empty or rejected search.
///
pub use active_set::ActiveSetQuadraticRegenerationStatus;
/// Records the originating row, symbol, root index and exact value of a binding.
///
pub use active_set::ActiveSetQuadraticRootAssignment;
/// Relates residual satisfaction to whether a source row was selected.
///
pub use active_set::ActiveSetRowStatus;
/// Requests a flag change or explains why a candidate cannot supply one.
///
pub use active_set::ActiveSetUpdateAction;
/// Combines row actions with their audit and an optional replacement mask.
///
pub use active_set::ActiveSetUpdateReport;
/// Pairs a current flag with its proposed value and the status that motivated it.
///
pub use active_set::ActiveSetUpdateRow;
/// Checks a supplied flag for every source constraint before reporting residual evidence.
///
pub use active_set::audit_active_mask;
/// Replays constraints in source order using the flags stored on the problem.
///
pub use active_set::audit_active_set;
/// Derives mask changes at a fixed candidate without solving for new bindings.
///
pub use active_set::propose_active_set_update;
/// Solves selected affine equalities and checks the candidate against the original rows.
///
pub use active_set::regenerate_active_set_affine_candidate;
/// Combines active univariate roots within the candidate limit and audits their bindings.
///
pub use active_set::regenerate_active_set_quadratic_candidates;
/// Iterates mask proposals at a candidate without editing the source problem.
///
pub use active_set::run_active_set_update_loop;

/// Stores the constant and variable coefficients of an affine row in problem order.
///
pub use affine::AffineResidual;

/// Bounds a polynomial value when a selected root lacks a usable point witness.
///
pub use algebraic::AlgebraicPolynomialValueInterval;
/// Records a proved scale and shift mapping one selected root to the other.
///
pub use algebraic::AlgebraicRootAffineRelation;
/// Retains affine parameters alongside the attempted transport of root evidence.
///
pub use algebraic::AlgebraicRootAffineTransformReport;
/// Separates zero scale from invalid source or image evidence and exhausted work.
///
pub use algebraic::AlgebraicRootAffineTransformStatus;
/// Selects negation or a binary arithmetic operation on selected roots.
///
pub use algebraic::AlgebraicRootArithmeticOp;
/// Carries an exact scalar or represented result when construction succeeds.
///
pub use algebraic::AlgebraicRootArithmeticReport;
/// Distinguishes unavailable arithmetic from a proved zero divisor or budget denial.
///
pub use algebraic::AlgebraicRootArithmeticStatus;
/// Pairs any established ordering with the reason the comparison stopped.
///
pub use algebraic::AlgebraicRootComparisonReport;
/// Separates recognized identity and proved order from interval overlap or invalid evidence.
///
pub use algebraic::AlgebraicRootComparisonStatus;
/// Records refinement and any signed difference used to settle an ordering.
///
pub use algebraic::AlgebraicRootDifferenceComparisonReport;
/// Reports a point value or interval and any sign established for the polynomial.
///
pub use algebraic::AlgebraicRootPolynomialEvaluationReport;
/// Distinguishes an interval containing zero from a proved strictly signed enclosure.
///
pub use algebraic::AlgebraicRootPolynomialEvaluationStatus;
/// Keeps numerator and denominator evaluations alongside any admissible quotient.
///
pub use algebraic::AlgebraicRootRationalEvaluationReport;
/// Separates a proved pole from failure to exclude a zero denominator.
///
pub use algebraic::AlgebraicRootRationalEvaluationStatus;
/// Sets the policy, number of rounds and steps per round for overlapping isolators.
///
pub use algebraic::AlgebraicRootRefinementComparisonConfig;
/// Retains both narrowed selections and the refinement steps behind the result.
///
pub use algebraic::AlgebraicRootRefinementComparisonReport;
/// Ties ascending polynomial coefficients and an isolator to the originating symbol and row.
///
pub use algebraic::AlgebraicRootRepresentation;
/// Groups the selected roots recovered for a single constraint.
///
pub use algebraic::AlgebraicRootRepresentationReport;
/// Distinguishes no real roots from an identity or missing isolation data.
///
pub use algebraic::AlgebraicRootRepresentationStatus;
/// Records local checks on a polynomial, interval and optional point witness.
///
pub use algebraic::AlgebraicRootValidationReport;
/// Identifies malformed root data, inconsistent witnesses and inconclusive checks.
///
pub use algebraic::AlgebraicRootValidationStatus;
/// Seeks a certified change of scale and origin between selected polynomial roots.
///
pub use algebraic::algebraic_root_affine_relation;
/// Attempts the requested unary or binary operation while reporting arithmetic limitations.
///
pub use algebraic::arithmetic_algebraic_root_representations;
/// Uses available selection and interval evidence without requiring a total order.
///
pub use algebraic::compare_algebraic_root_representations;
/// Tries direct order and common-root evidence before resorting to a signed difference.
///
pub use algebraic::compare_algebraic_root_representations_by_difference;
/// Narrows overlapping isolators within configured rounds and retains the steps.
///
pub use algebraic::compare_algebraic_root_representations_with_refinement;
/// Evaluates ascending coefficients at a witness or bounds the result over its isolator.
///
pub use algebraic::evaluate_polynomial_at_algebraic_root;
/// Checks the denominator at the selected root before reporting a quotient.
///
pub use algebraic::evaluate_rational_expression_at_algebraic_root;
/// Isolates roots of active univariate equalities and associates them with their rows.
///
pub use algebraic::represent_univariate_algebraic_roots;
/// Reuses supplied isolation reports in interval order while checking source associations.
///
pub use algebraic::represent_univariate_algebraic_roots_from_reports;
/// Replays local evidence and uses only certified decisions to compare a root with zero.
///
pub use algebraic::represented_root_sign;
/// Transports a root selection and polynomial through an affine scalar substitution.
///
pub use algebraic::transform_algebraic_root_affine;
/// Recognizes a translation between defining polynomials to recover a root difference.
///
pub use algebraic::translated_algebraic_root_difference;
/// Checks the local polynomial, interval, root count claim and any explicit witness.
///
pub use algebraic::validate_algebraic_root_representation;

/// Records the attempted image of two independently represented operands.
///
pub use algebraic_binary::AlgebraicRootBinaryTransformReport;
/// Distinguishes successful root selection from failures during binary elimination.
///
pub use algebraic_binary::AlgebraicRootBinaryTransformStatus;
/// Attempts a binary arithmetic image of represented roots with rational coefficients.
///
pub use algebraic_binary::transform_algebraic_roots_binary;

/// Retains the residual fiber equation after removing a known diagonal solution.
///
pub use algebraic_fiber::AlgebraicFiberDiagonalDeflationReport;
/// Distinguishes successful removal from an absent root or a fiber vanishing identically.
///
pub use algebraic_fiber::AlgebraicFiberDiagonalDeflationStatus;
/// Limits degrees in the quotient construction independently of coefficient growth.
///
pub use algebraic_fiber::AlgebraicFiberPolynomialImageProjectionConfig;
/// Records candidate image equations after eliminating the fiber coordinate.
///
pub use algebraic_fiber::AlgebraicFiberPolynomialImageProjectionReport;
/// Separates successful projection from zero relations, degree limits and undecided arithmetic.
///
pub use algebraic_fiber::AlgebraicFiberPolynomialImageProjectionStatus;
/// Retains a projection over the original coefficients for a selected parameter.
///
pub use algebraic_fiber::AlgebraicFiberProjectionReport;
/// Identifies whether the quotient construction produced usable projection data.
///
pub use algebraic_fiber::AlgebraicFiberProjectionStatus;
/// Reports whether a quotient on the fiber reduces to a value in the base field.
///
pub use algebraic_fiber::AlgebraicFiberRationalReductionReport;
/// Distinguishes remaining fiber dependence from a zero denominator or invalid equation.
///
pub use algebraic_fiber::AlgebraicFiberRationalReductionStatus;
/// Pairs a distinct-root count with evidence about the specialized equation.
///
pub use algebraic_fiber::AlgebraicFiberRootCountReport;
/// Separates a finite count from a zero fiber, endpoint root or unresolved decision.
///
pub use algebraic_fiber::AlgebraicFiberRootCountStatus;
/// Bounds subdivision when separating roots over a selected parameter.
///
pub use algebraic_fiber::AlgebraicFiberRootIsolationConfig;
/// Retains intervals and construction evidence for the specialized roots.
///
pub use algebraic_fiber::AlgebraicFiberRootIsolationReport;
/// Distinguishes an empty selection from a zero polynomial or a subdivision limit.
///
pub use algebraic_fiber::AlgebraicFiberRootIsolationStatus;
/// Reuses a specialized equation and its arithmetic across successive root refinements.
///
pub use algebraic_fiber::AlgebraicFiberRootRefiner;
/// Reports rejected inputs, indeterminate arithmetic or exhaustion during determinant construction.
///
pub use algebraic_fiber::AlgebraicFiberSubresultantError;
/// Provides strict arithmetic on rational functions of a single selected generator.
///
pub use algebraic_fiber::AlgebraicField;
/// Distinguishes division by zero from unresolved field operations and resource denial.
///
pub use algebraic_fiber::AlgebraicFieldError;
/// Represents a quotient with denominator certified nonzero at the selected generator.
///
pub use algebraic_fiber::AlgebraicFieldValue;
/// Specializes both equations at the same selected parameter before counting shared roots.
///
pub use algebraic_fiber::count_bivariate_common_fiber_roots_at_algebraic_parameter;
/// Counts distinct roots of a specialized equation between nonroot endpoints.
///
pub use algebraic_fiber::count_bivariate_fiber_roots_at_algebraic_parameter;
/// Includes both endpoints in the specialized root count.
///
pub use algebraic_fiber::count_bivariate_fiber_roots_at_algebraic_parameter_closed;
/// Shares specialization work across several open intervals on the same fiber.
///
pub use algebraic_fiber::count_bivariate_fiber_roots_at_algebraic_parameter_intervals;
/// Removes all powers of the correlated root equal to the retained parameter.
///
pub use algebraic_fiber::deflate_bivariate_fiber_diagonal_root_at_algebraic_parameter;
/// Specializes once and separates distinct roots within the requested interval.
///
pub use algebraic_fiber::isolate_bivariate_fiber_roots_at_algebraic_parameter;
/// Eliminates the fiber coordinate to obtain candidate equations for polynomial images.
///
pub use algebraic_fiber::project_algebraic_fiber_polynomial_image;
/// Stops at the image relation over the selected base field.
///
pub use algebraic_fiber::project_algebraic_fiber_polynomial_image_relation;
/// Retains a quotient image relation in the base field with a shared axis order.
///
pub use algebraic_fiber::project_algebraic_fiber_rational_image_relation;
/// Uses a degree-bounded quotient ring to project a specialized bivariate equation.
///
pub use algebraic_fiber::project_bivariate_fiber_at_algebraic_parameter;
/// Reduces a quotient modulo the fiber equation and tests for remaining coordinate dependence.
///
pub use algebraic_fiber::reduce_bivariate_rational_function_at_algebraic_parameter;
/// Builds a subresultant with coefficients reduced against the retained equations.
///
pub use algebraic_fiber::subresultant_in_algebraic_fiber;

/// Records an attempted linear-fractional map and its selected image.
///
pub use algebraic_mobius::AlgebraicRootMobiusTransformReport;
/// Distinguishes an admissible fractional transformation from a failed domain or evidence check.
///
pub use algebraic_mobius::AlgebraicRootMobiusTransformStatus;
/// Clears powers of the denominator when substituting a linear-fractional argument.
///
pub use algebraic_mobius::compose_univariate_polynomial_linear_fractional;
/// Requires a nonsingular map and an admissible denominator at the selected root.
///
pub use algebraic_mobius::transform_algebraic_root_mobius;

/// Associates a polynomial image with its construction status and diagnostic.
///
pub use algebraic_polynomial_image::AlgebraicRootPolynomialImageReport;
/// Separates image isolation failure from unsupported scalar data and exhausted work.
///
pub use algebraic_polynomial_image::AlgebraicRootPolynomialImageStatus;
/// Constructs evidence for a new root by evaluating a polynomial on a selected source.
///
pub use algebraic_polynomial_image::transform_algebraic_root_polynomial_image;

/// Reports the attempted selection of a quotient of two polynomial values.
///
pub use algebraic_rational_image::AlgebraicRootRationalImageReport;
/// Distinguishes target interval exclusion from a failed rational image construction.
///
pub use algebraic_rational_image::AlgebraicRootRationalImageStatus;
/// Reuses a rational eliminant across distinct selections of the same source polynomial.
///
pub use algebraic_rational_image::AlgebraicRootRationalMap;
/// Constructs a selected quotient image subject to the original denominator guard.
///
pub use algebraic_rational_image::transform_algebraic_root_rational_image;
/// Uses a closed target interval to reject provably irrelevant quotient images early.
///
pub use algebraic_rational_image::transform_algebraic_root_rational_image_in_interval;
/// Shares denominator checks and source work across several numerator polynomials.
///
pub use algebraic_rational_image::transform_algebraic_root_rational_images;

/// Records the attempted selection of a signed square root.
///
pub use algebraic_sqrt::AlgebraicRootSquareRootReport;
/// Identifies whether the requested square-root branch could be constructed.
///
pub use algebraic_sqrt::AlgebraicRootSquareRootStatus;
/// Constructs the indicated real square-root branch and canonicalizes zero.
///
pub use algebraic_sqrt::square_root_algebraic_root_representation;

/// Retains construction data for a tensor image with correlated source selections.
///
pub use algebraic_tensor_image::AlgebraicTensorImageReport;
/// Reports whether the tensor relation determined a supported image selection.
///
pub use algebraic_tensor_image::AlgebraicTensorImageStatus;
/// Looks for a linear or quadratic witness while retaining the selected root.
///
pub use algebraic_tensor_image::compact_algebraic_root_low_degree_witness;
/// Uses a tagged norm to remove conjugate components covering the entire target.
///
pub use algebraic_tensor_image::project_selected_tensor_fiber_via_tagged_norm;
/// Selects a value on the last axis using the preceding selected tensor inputs.
///
pub use algebraic_tensor_image::represent_algebraic_tensor_image;

/// Collects sufficient convergence checks for individual quadratic equations.
///
pub use alpha::UnivariateQuadraticAlphaReport;
/// Records an alpha test at a supplied value for one univariate row.
///
pub use alpha::UnivariateQuadraticAlphaRow;
/// Separates exact roots and sufficient bounds from derivative failure or uncertainty.
///
pub use alpha::UnivariateQuadraticAlphaStatus;
/// Checks active univariate quadratic equalities for Newton convergence unless work is denied.
///
pub use alpha::certify_univariate_quadratic_alpha;

/// Caches structural properties of a constraint regardless of its activation flag.
///
pub use analysis::ConstraintFacts;
/// Borrows a problem and provides analyzed rows for solver selection.
///
pub use analysis::ProblemAnalysis;
/// Summarizes model structure for choosing a solution strategy.
///
pub use analysis::ProblemFacts;
/// Tests a symbol against the recorded dependencies of an expression.
///
pub use analysis::facts_depend_on_symbol;

/// Identifies the exact determinant path selected for a square matrix.
///
pub use bareiss::BareissDeterminantMethod;
/// Carries the determinant expression and evidence about its construction.
///
pub use bareiss::BareissDeterminantReport;
/// Distinguishes shape, pivot and arithmetic failures from denied work and unavailable storage.
///
pub use bareiss::BareissError;
/// Records candidate columns and their individual replay qualifications.
///
pub use bareiss::BareissMultiRhsSolveReport;
/// Identifies a selected pivot whose decision is qualified by the solve report.
///
pub use bareiss::BareissPivot;
/// Pairs a dense candidate with determinant construction and residual replay.
///
pub use bareiss::BareissSolveReport;
/// Reports failures preparing or solving an exact system supplied in sparse form.
///
pub use bareiss::SparseBareissError;
/// Retains the dense matrix used by elimination and the sparse replay result.
///
pub use bareiss::SparseBareissSolveReport;
/// Links a deterministic symmetric permutation to the elimination and source solution.
///
pub use bareiss::SparseMinimumDegreeBareissSolveReport;
/// Records upper rows, pivots and the solution in original variable order.
///
pub use bareiss::SparsePatternPreservingBareissSolveReport;
/// Tries fraction-free elimination first to construct a square matrix determinant.
///
pub use bareiss::determinant_bareiss;
/// Seeks a dense solution by fraction-free elimination with candidate replay.
///
pub use bareiss::solve_dense_linear_system_bareiss;
/// Shares coefficient work across right-hand sides and checks each resulting column.
///
pub use bareiss::solve_dense_linear_system_bareiss_multi_rhs;
/// Accumulates duplicate entries into a dense matrix and replays the sparse equations.
///
pub use bareiss::solve_sparse_linear_system_bareiss;
/// Permutes rows and columns together by minimum degree before solving.
///
pub use bareiss::solve_sparse_linear_system_bareiss_minimum_degree;
/// Factors sparse rows under a symbolic pattern check and replays in source order.
///
pub use bareiss::solve_sparse_linear_system_bareiss_pattern_preserving;

/// Counts certified, rejected, unresolved and failed replays in input order.
///
pub use batch::BatchCandidateCertificationReport;
/// Retains one candidate's certification and indices of problematic constraints.
///
pub use batch::BatchCandidateReplay;
/// Separates a candidate violation from uncertainty or a replay failure.
///
pub use batch::BatchCandidateStatus;
/// Bounds the number of active constraints assigned to each work item.
///
pub use batch::BatchPredicateScheduleConfig;
/// Rejects zero chunk sizes and schedules whose storage cannot be reserved.
///
pub use batch::BatchPredicateScheduleError;
/// Records the candidate and active row counts alongside ordered work assignments.
///
pub use batch::BatchPredicateScheduleReport;
/// Identifies a slice of source constraints for one candidate by index.
///
pub use batch::BatchPredicateWorkItem;
/// Replays candidate bindings in order using the default certification settings.
///
pub use batch::certify_candidate_batch;
/// Applies the specified replay settings to each candidate without changing input order.
///
pub use batch::certify_candidate_batch_with_config;
/// Partitions active rows into deterministic chunks separately for each candidate.
///
pub use batch::schedule_candidate_batch_predicates;

/// Counts certified and rejected branches separately from unsupported and rootless rows.
///
pub use branches::ExactBranchEnumerationReport;
/// Reports whether a row produced a usable root and how replay treated it.
///
pub use branches::ExactBranchStatus;
/// Ties a root choice or unsuccessful enumeration to its original equation.
///
pub use branches::ExactSolutionBranch;
/// Generates and checks individual quadratic root choices under default replay settings.
///
pub use branches::enumerate_direct_univariate_quadratic_branches;
/// Retains unsupported rows alongside candidate branches checked with explicit settings.
///
pub use branches::enumerate_direct_univariate_quadratic_branches_with_config;

/// Sets the scalar refinement precision used for residual certification.
///
pub use certification::CandidateCertificationConfig;
/// Records active residual decisions and counts each qualification separately.
///
pub use certification::CandidateCertificationReport;
/// Assigns a radius to an active residual by its ordinal in the replay.
///
pub use certification::CandidateResidualBall;
/// Keeps a constraint's source identity, available residual and certification result.
///
pub use certification::CertifiedCandidateRow;
/// Distinguishes proved satisfaction or violation from unresolved and proposal-only rows.
///
pub use certification::CertifiedCandidateStatus;
/// Identifies a ball whose ordinal lies outside the active row sequence.
///
pub use certification::ResidualBallIndexError;
/// Replays active constraints with the default bound on sign refinement.
///
pub use certification::certify_candidate;
/// Checks the supplied bindings using an explicit residual refinement bound.
///
pub use certification::certify_candidate_with_config;
/// Uses supplied radii for selected active rows and checks their indices.
///
pub use certification::certify_candidate_with_residual_balls;
/// Marks numerical proposal rows as lacking a certification replay.
///
pub use certification::report_lossy_adapter_only_candidate;

/// Indexes exact coefficients by ascending first and second parameter powers.
///
pub use curve_resultant::BivariatePolynomial;
/// Retains shared univariate factors and any reduced pair of equations.
///
pub use curve_resultant::BivariatePolynomialAxisFactorReport;
/// Separates primitive and reduced systems from failed axis factor extraction.
///
pub use curve_resultant::BivariatePolynomialAxisFactorStatus;
/// Records a common component and the residual equations after its removal.
///
pub use curve_resultant::BivariatePolynomialComponentReport;
/// Distinguishes rational and implicit components from inconclusive extraction.
///
pub use curve_resultant::BivariatePolynomialComponentStatus;
/// Expresses an eliminated coordinate as an adjugate ratio where its denominator is valid.
///
pub use curve_resultant::CurveIntersectionParameterLiftMap;
/// Collects rational maps for recovering one eliminated system parameter.
///
pub use curve_resultant::CurveIntersectionParameterLiftReport;
/// Reports whether retained degrees and coefficient decisions allowed a linear lift.
///
pub use curve_resultant::CurveIntersectionParameterLiftStatus;
/// Sets a preliminary refinement bound and a projection degree cap per retained axis.
///
pub use curve_resultant::CurveIntersectionResultantConfig;
/// Records the retained parameter and the outcome of exact curve elimination.
///
pub use curve_resultant::CurveIntersectionResultantReport;
/// Distinguishes a completed eliminant from degree, weight and arithmetic failures.
///
pub use curve_resultant::CurveIntersectionResultantStatus;
/// Chooses which parameter survives a two-curve projection.
///
pub use curve_resultant::CurveResultantParameter;
/// Stores planar coordinates as polynomials in ascending powers of one parameter.
///
pub use curve_resultant::PolynomialParametricCurve2;
/// Retains denied work and refused storage across polynomial proofs.
pub use curve_resultant::PolynomialProofError;
/// Records the projection that removes a constrained fourth coordinate.
///
pub use curve_resultant::QuadrivariateConstraintResultantReport;
/// Collects trivariate coefficients in increasing powers of the fourth variable.
///
pub use curve_resultant::QuadrivariateConstraintSubresultantReport;
/// Indexes exact coefficients by four independent parameter exponents.
///
pub use curve_resultant::QuadrivariatePolynomial;
/// Retains the bivariate projection after eliminating a constrained tensor axis.
///
pub use curve_resultant::TrivariateConstraintResultantReport;
/// Reports whether constrained elimination completed without selecting a real branch.
///
pub use curve_resultant::TrivariateConstraintResultantStatus;
/// Stores the bivariate coefficients of one constrained-axis subresultant.
///
pub use curve_resultant::TrivariateConstraintSubresultantReport;
/// Separates invalid order and constraint data from computational limits.
///
pub use curve_resultant::TrivariateConstraintSubresultantStatus;
/// Groups coefficients by ascending powers of three independent variables.
///
pub use curve_resultant::TrivariatePolynomial;
/// Chooses the variable to eliminate from a three-parameter polynomial.
///
pub use curve_resultant::TrivariatePolynomialAxis;
/// Records the selected subresultant of a pair, with order zero giving the resultant.
///
pub use curve_resultant::TrivariatePolynomialSystemSubresultantReport;
/// Reports order, degree and determinant failures separately from successful reconstruction.
///
pub use curve_resultant::TrivariatePolynomialSystemSubresultantStatus;
/// Checks divisibility of ascending univariate coefficient lists before returning a quotient.
///
pub use curve_resultant::divide_univariate_polynomial_exact;
/// Extracts common univariate factors on either axis of two equations.
///
pub use curve_resultant::extract_bivariate_polynomial_system_axis_factors;
/// Seeks a monic greatest common divisor, returning zero for two zero polynomials.
///
pub use curve_resultant::greatest_common_divisor_univariate_polynomials_exact;
/// Builds rational recovery maps for the coordinate removed by elimination.
///
pub use curve_resultant::linear_parameter_lifts_bivariate_polynomial_system;
/// Extracts a generic common component while retaining the two residual equations.
///
pub use curve_resultant::parameter_component_bivariate_polynomial_system;
/// Remove retained-axis content or report an undecided proof or refused row.
///
pub use curve_resultant::primitive_bivariate_fiber_component_exact;
/// Projects two bivariate equations onto one chosen parameter axis.
///
pub use curve_resultant::resultant_bivariate_polynomial_system;
/// Eliminates one curve parameter from the planar coordinate equalities.
///
pub use curve_resultant::resultant_parametric_curve_intersection;
/// Projects a four-variable polynomial subject to a constraint on its final axis.
///
pub use curve_resultant::resultant_quadrivariate_polynomial_fourth_axis_constraint;
/// Forms homogeneous coordinate equations before eliminating one rational parameter.
///
pub use curve_resultant::resultant_rational_parametric_curve_intersection;
/// Eliminates a chosen tensor axis subject to its univariate equation.
///
pub use curve_resultant::resultant_trivariate_polynomial_univariate_constraint;
/// Removes common axis factors only after excluding zeros throughout the closed box.
///
pub use curve_resultant::saturate_rootless_bivariate_axis_factors;
/// Recovers positive-order coefficients in three variables after constraining the fourth.
///
pub use curve_resultant::subresultant_quadrivariate_polynomial_fourth_axis_constraint;
/// Builds a subresultant retaining both uneliminated axes of the polynomial pair.
///
pub use curve_resultant::subresultant_trivariate_polynomial_system;
/// Computes one subresultant against a univariate constraint on the selected axis.
///
pub use curve_resultant::subresultant_trivariate_polynomial_univariate_constraint;

/// Limits the degree admitted for a Bernstein control net conversion.
///
pub use curve_substitution::BezierPowerBasisSubstitutionConfig;
/// Retains the original controls and any constructed planar coefficient lists.
///
pub use curve_substitution::BezierPowerBasisSubstitutionReport;
/// Separates an empty control net from a degree limit or successful conversion.
///
pub use curve_substitution::BezierPowerBasisSubstitutionStatus;
/// Sets the span degree allowance and precision for knot comparisons.
///
pub use curve_substitution::BsplineKnotSpanSubstitutionConfig;
/// Pairs a selected knot interval with its Bézier controls and power coefficients.
///
pub use curve_substitution::BsplineKnotSpanSubstitutionReport;
/// Identifies invalid knots, undecided order, collapsed spans and arithmetic failures.
///
pub use curve_substitution::BsplineKnotSpanSubstitutionStatus;
/// Stores both weighted numerators and a common projective weight.
///
pub use curve_substitution::HomogeneousCurveControlPoint2;
/// Retains the selected NURBS domain and homogeneous controls for one span.
///
pub use curve_substitution::NurbsKnotSpanSubstitutionReport;
/// Provides exact Cartesian coordinates for polynomial control nets.
///
pub use curve_substitution::PolynomialCurvePoint2;
/// Keeps the weighted controls alongside any homogeneous coefficient polynomials.
///
pub use curve_substitution::RationalBezierPowerBasisSubstitutionReport;
/// Distinguishes completed homogeneous substitution from missing controls or excessive degree.
///
pub use curve_substitution::RationalBezierPowerBasisSubstitutionStatus;
/// Pairs affine control coordinates with the weight used for rational evaluation.
///
pub use curve_substitution::RationalCurveControlPoint2;
/// Stores two numerator polynomials and the shared denominator needed for affine evaluation.
///
pub use curve_substitution::RationalParametricCurve2;
/// Expands a polynomial Bézier control net into ascending powers of its parameter.
///
pub use curve_substitution::substitute_bezier_power_basis;
/// Extracts one polynomial span with its knot domain and normalized Bézier controls.
///
pub use curve_substitution::substitute_bspline_knot_span_power_basis;
/// Converts weighted controls for a single knot span without dividing out the weight.
///
pub use curve_substitution::substitute_nurbs_knot_span_power_basis;
/// Expands numerator coordinates and weights together in the power basis.
///
pub use curve_substitution::substitute_rational_bezier_power_basis;

/// Identifies the numerical stop or typed failure that ended a proposal attempt.
///
pub use diagnostics::ConvergenceReason;
/// Selects the method used to propose candidate coordinates.
///
pub use diagnostics::ProposalEngineKind;
/// Identifies interrupted seed passes and retains their scalar or graph evidence.
///
pub use diagnostics::ProposalPreprocessingFailure;
/// Surfaces exact reductions performed before proposing a numerical step.
///
pub use diagnostics::ProposalPreprocessingReport;
/// Retains the latest available evaluation and diagnostics when iteration stops.
///
pub use diagnostics::SolveReport;

/// Associates a solved single-variable equality with its exact value.
///
pub use direct::DirectAffineSolution;
/// Binds one variable to the value obtained from a square affine system.
///
pub use direct::DirectAffineSystemAssignment;
/// Records the attempted square solve and available variable assignments.
///
pub use direct::DirectAffineSystemReport;
/// Separates successful elimination from incompatible row shapes and solve failures.
///
pub use direct::DirectAffineSystemStatus;
/// Pairs one quadratic root choice with its candidate certification.
///
pub use direct::DirectQuadraticCandidateReport;
/// Describes replay of one root against the problem's active constraints.
///
pub use direct::DirectQuadraticCandidateStatus;
/// Retains the candidate roots for one quadratic equality before full replay.
///
pub use direct::DirectQuadraticSolution;
/// Reports why a direct equation reduction could not produce a candidate.
///
pub use direct::DirectSolveError;
/// Stores a rewritten affine proposal row for later checking against the source.
///
pub use direct::EliminatedAffineRow;
/// Relates two symbols by an exact additive offset.
///
pub use direct::EqualitySubstitution;
/// Groups variables connected by equality offsets around one representative.
///
pub use direct::EqualitySubstitutionClass;
/// Collects per-class binding results for a proposed evaluation context.
///
pub use direct::EqualitySubstitutionClassApplicationReport;
/// Records how one component of linked variables was applied to the candidate.
///
pub use direct::EqualitySubstitutionClassApplicationRow;
/// Separates successful binding from missing, inconsistent or undecided anchors.
///
pub use direct::EqualitySubstitutionClassApplicationStatus;
/// Relates one symbol to its class representative by an offset.
///
pub use direct::EqualitySubstitutionClassMember;
/// Keeps jointly validated equality components disjoint during application and elimination.
pub use direct::EqualitySubstitutionClasses;
/// Identifies a closed substitution path whose offsets need a consistency check.
///
pub use direct::EqualitySubstitutionCycle;
/// Retains affine rewrites without altering the original constraints.
///
pub use direct::EqualitySubstitutionEliminationReport;
/// Identifies a specific conflict or unresolved obligation in a substitution graph.
///
pub use direct::EqualitySubstitutionProblem;
/// Collects the consistency checks needed before applying exact equality rewrites.
///
pub use direct::EqualitySubstitutionValidation;
/// Uses an existing binding to reconstruct and check each connected component.
///
pub use direct::apply_equality_substitution_classes;
/// Overwrites left-hand bindings in one ordered pass without validating consistency.
///
pub use direct::apply_ordered_substitutions;
/// Generates roots of direct quadratic rows and replays each candidate.
///
pub use direct::certify_direct_univariate_quadratic_roots;
/// Applies explicit certification settings to the roots of direct quadratic equations.
///
pub use direct::certify_direct_univariate_quadratic_roots_with_config;
/// Rewrites active affine rows in terms of class representatives and their offsets.
///
pub use direct::eliminate_affine_rows_with_substitution_classes;
/// Builds connected offset classes when the substitution graph is consistent.
///
pub use direct::equality_substitution_classes;
/// Finds closed paths without assuming that every cycle is a contradiction.
///
pub use direct::find_equality_substitution_cycles;
/// Recognizes affine equalities that relate two variables by a constant offset.
///
pub use direct::find_equality_substitutions;
/// Solves individual active affine equalities that involve a single variable.
///
pub use direct::solve_direct_affine_equalities;
/// Requires a square collection of active affine equations for direct elimination.
///
pub use direct::solve_direct_affine_system;
/// Extracts candidate roots from eligible active univariate quadratic rows.
///
pub use direct::solve_direct_univariate_quadratic_equalities;
/// Checks offset consistency before using the proposed substitutions as rewrites.
///
pub use direct::validate_equality_substitutions;

/// Groups two variable handles for constructing planar residuals.
///
pub use domain::geometry::Point2 as SolverPoint2;
/// Creates an active equality with unit weight from a named residual.
///
pub use domain::geometry::named_equation;
/// Builds one coordinate equality per axis for a proposed coincident point pair.
///
pub use domain::geometry::point_coincidence_equations;
/// Constrains the squared separation to the supplied squared target.
///
pub use domain::geometry::squared_distance_equation;
/// Forms a planar squared distance without introducing a square root.
///
pub use domain::geometry::squared_distance_expr;
/// Forms the signed planar determinant of two tangent vectors.
///
pub use domain::geometry::tangent_cross_expr;
/// Forms the unnormalized scalar product of two directions.
///
pub use domain::geometry::tangent_dot_expr;
/// Requires nonnegative dot product, admitting perpendicular and zero vectors.
///
pub use domain::geometry::tangent_nonnegative_dot_constraint;
/// Requires zero cross product and allows either orientation or a zero tangent.
///
pub use domain::geometry::tangent_parallel_equation;

/// Collects mathematical domain checks for the candidate's active expressions.
///
pub use domain_certification::CandidateDomainReport;
/// Records an individual precondition encountered during expression traversal.
///
pub use domain_certification::DomainCheck;
/// Identifies the mathematical restriction imposed by an expression operation.
///
pub use domain_certification::DomainCheckKind;
/// Separates established domain facts from failed or unresolved checks.
///
pub use domain_certification::DomainCheckStatus;
/// Identifies the source row where domain preflight could not store its work.
pub use domain_certification::DomainReportStorageError;
/// Checks active expression domains independently of residual satisfaction.
///
pub use domain_certification::certify_candidate_domains;

/// Distinguishes an interrupted projection from a missing finite estimate.
///
pub use eval::DenseEstimateError;
/// Reports missing bindings, expression failures and proposal construction errors.
///
pub use eval::EvalError;
/// Stores exact symbol bindings and their revision for a candidate evaluation.
///
pub use eval::EvaluationContext;
/// Records one active row after the constraint's one-sided convention is applied.
///
pub use eval::ResidualEvaluation;
/// Copies the current variable values into a context in declaration order.
///
pub use eval::context_from_problem;
/// Evaluates active rows in order and stops on a missing binding or expression error.
///
pub use eval::evaluate_residuals;

/// Collects minimal clearing sets discovered within the cardinality limit.
///
pub use failed_constraints::FailedConstraintMinimalRemovalSearchReport;
/// Records the effect of disabling two blocking rows at the current candidate.
///
pub use failed_constraints::FailedConstraintPairRemovalProbe;
/// Retains the outcomes of deterministic pairwise deactivation trials.
///
pub use failed_constraints::FailedConstraintPairRemovalSearchReport;
/// Pairs one disabled source row with the result of diagnostic replay.
///
pub use failed_constraints::FailedConstraintRemovalProbe;
/// Collects independent single-row deactivation results in deterministic order.
///
pub use failed_constraints::FailedConstraintRemovalSearchReport;
/// Describes whether a trial deactivation cleared the candidate's diagnostics.
///
pub use failed_constraints::FailedConstraintRemovalStatus;
/// Collects candidate failures and structural or rank diagnostics by source row.
///
pub use failed_constraints::FailedConstraintReport;
/// Links a failure or redundancy finding to its original constraint.
///
pub use failed_constraints::FailedConstraintRow;
/// Records the diagnostic result for a chosen set of disabled constraints.
///
pub use failed_constraints::FailedConstraintSetRemovalProbe;
/// Summarizes a search over blocking subsets within a specified size bound.
///
pub use failed_constraints::FailedConstraintSetRemovalSearchReport;
/// Distinguishes model contradictions, candidate violations and affine rank redundancy.
///
pub use failed_constraints::FailedConstraintStatus;
/// Certifies a candidate and identifies problematic rows under default settings.
///
pub use failed_constraints::diagnose_failed_constraints;
/// Reuses a matching certification report to derive source-row diagnostics.
///
pub use failed_constraints::diagnose_failed_constraints_from_certification;
/// Uses supplied replay and rank policies when diagnosing constraints.
///
pub use failed_constraints::diagnose_failed_constraints_with_config;
/// Searches in cardinality order for minimal sets that clear the reported failures.
///
pub use failed_constraints::search_failed_constraint_minimal_removals;
/// Bounds the minimal removal search and configures both certification and rank checks.
///
pub use failed_constraints::search_failed_constraint_minimal_removals_with_config;
/// Disables each pair of blocking rows and checks the unchanged candidate.
///
pub use failed_constraints::search_failed_constraint_pair_removals;
/// Tests every blocking pair with caller-selected replay and rank settings.
///
pub use failed_constraints::search_failed_constraint_pair_removals_with_config;
/// Examines blocking subsets up to the requested cardinality at fixed bindings.
///
pub use failed_constraints::search_failed_constraint_set_removals;
/// Uses explicit certification and rank rules for bounded subset trials.
///
pub use failed_constraints::search_failed_constraint_set_removals_with_config;
/// Disables each blocking row independently and reruns the diagnostics.
///
pub use failed_constraints::search_failed_constraint_single_removals;
/// Checks individual deactivations under caller-specified replay and rank policies.
///
pub use failed_constraints::search_failed_constraint_single_removals_with_config;

/// Qualification of a single decision. Exact and filtered decisions both certify
/// their value. An approximate decision records use of an authorized terminal.
///
pub use hyperlimit::Certainty as PredicateCertainty;
/// Carries a decided value with its certainty and escalation stage, or the
/// refinement need and stage reached by an unresolved predicate.
///
pub use hyperlimit::PredicateOutcome;
/// Selects certified-only decisions or permits a terminal at precision −512.
/// Cumulative refinement and promotion allowances belong to [`work_budget`].
///
pub use hyperlimit::PredicatePolicy;
/// Three-way sign returned with predicate certainty. A terminal zero can mean
/// that the enclosure contains zero, so exact equality requires a certified decision.
///
pub use hyperlimit::Sign as PredicateSign;
/// Classify a scalar relative to zero under the supplied policy, retaining
/// the certainty or refinement need in the returned [`PredicateOutcome`].
///
pub use hyperlimit::classify_real_sign as classify_real_sign_predicate;
/// Order two scalars under the supplied policy. Inspect the returned certainty
/// when consuming equality, especially on the approximate terminal path.
///
pub use hyperlimit::compare_reals as compare_real_predicate;
/// Records an attempted uniqueness proof for a square affine system on a box.
///
pub use interval::AffineKrawczykReport;
/// Distinguishes certified affine root inclusion from failed proof conditions.
///
pub use interval::AffineKrawczykStatus;
/// Retains one variable's displacement for checking affine box containment.
///
pub use interval::AffineKrawczykVariableStep;
/// Selects affine, univariate quadratic or multivariate quadratic enclosure rules.
///
pub use interval::IntervalBoxCertificationPackage;
/// Keeps the supplied variable radii alongside the box certification outcome.
///
pub use interval::IntervalBoxCertificationReport;
/// Distinguishes whole-box evidence, an inconclusive replay and a typed failure.
///
pub use interval::IntervalBoxCertificationStatus;
/// Preserves radius, center binding and work failures for interval proofs.
///
pub use interval::IntervalBoxError;
/// Preserves pivot evidence, scalar failure or work denial for square box proofs.
///
pub use interval::KrawczykSystemError;
/// Retains contraction and enclosure evidence for a square quadratic system.
///
pub use interval::MultivariateQuadraticKrawczykReport;
/// Records one quadratic row's contribution to the joint box proof.
///
pub use interval::MultivariateQuadraticKrawczykResidual;
/// Separates a certified unique solution from unmet multivariate proof conditions.
///
pub use interval::MultivariateQuadraticKrawczykStatus;
/// Records the image bounds used to check one variable's inclusion.
///
pub use interval::MultivariateQuadraticKrawczykVariable;
/// Collects per-row attempts to prove a unique quadratic root.
///
pub use interval::QuadraticKrawczykReport;
/// Stores the quantities used to check one quadratic row's box and contraction.
///
pub use interval::QuadraticKrawczykRow;
/// Separates noncontractive or singular derivatives from inconclusive comparisons.
///
pub use interval::QuadraticKrawczykStatus;
/// Assigns an exact uncertainty radius to one solver variable.
///
pub use interval::VariableBall;
/// Bounds retained affine residuals using radii around candidate bindings.
///
pub use interval::certify_affine_interval_candidate;
/// Tests whether the affine Newton image establishes a unique root in the box.
///
pub use interval::certify_affine_krawczyk_box;
/// Applies the selected polynomial enclosure rules and retains the input box.
///
pub use interval::certify_interval_box_candidate;
/// Bounds residuals over variable boxes using retained linear and quadratic terms.
///
pub use interval::certify_multivariate_quadratic_interval_candidate;
/// Tests image inclusion and contraction for a square system of quadratic rows.
///
pub use interval::certify_multivariate_quadratic_krawczyk_box;
/// Uses retained single-variable quadratic forms to bound candidate residuals.
///
pub use interval::certify_quadratic_interval_candidate;
/// Checks the derivative and image bounds of individual univariate quadratic rows.
///
pub use interval::certify_univariate_quadratic_krawczyk_box;

/// Implements dense proposal steps with binary64 arithmetic.
///
pub use linalg::DenseLinearBackend;
/// Identifies the numerical path that supplied a proposed linear step.
///
pub use linalg::LinearAdapterKind;
/// Marks the arithmetic precision of a linear proposal.
///
pub use linalg::LinearAdapterPrecision;
/// Produces a candidate direction with numerical adapter diagnostics.
///
pub use linalg::LinearBackend;
/// Explains why the dense adapter could not provide a usable step.
///
pub use linalg::LinearSolveError;
/// Describes the numerical solve path independently of exact residual replay.
///
pub use linalg::LinearSolveReport;

/// Associates a symbolic residual with its name, relation and proposal settings.
///
pub use model::Constraint;
/// Defines how the sign of an unweighted active residual affects satisfaction.
///
pub use model::ConstraintKind;
/// Identifies the model table that cannot accept another representable handle.
///
pub use model::HandleCapacityError;
/// Owns variable and constraint tables for analysis and candidate replay.
///
pub use model::Problem;
/// Combines a current exact value with metadata used during solving.
///
pub use model::Variable;
/// Indexes a variable within its originating model.
///
pub use model::VariableId;

/// Separates proved coprimality from possible common factors and inconclusive trials.
///
pub use modular_gcd::ModularCoprimality;
/// Tests rational coefficients at suitable primes for a one-sided coprimality certificate.
///
pub use modular_gcd::univariate_polynomials_modular_coprimality;

/// Reports why exact elimination over the supplied field could not finish.
///
pub use ordered_field_resultant::OrderedFieldResultantError;
/// Computes an exact bivariate resultant using the caller's coefficient arithmetic.
///
pub use ordered_field_resultant::ordered_field_resultant_bivariate;

/// Provides arithmetic and sign decisions while preserving the chosen coefficient field.
///
pub use ordered_field_roots::OrderedFieldPolynomialContext;
/// Controls dyadic separation and refinement of roots with field coefficients.
///
pub use ordered_field_roots::OrderedFieldRootIsolationConfig;
/// Reports intervals and the termination condition of division-free isolation.
///
pub use ordered_field_roots::OrderedFieldRootIsolationReport;
/// Indicates whether isolation completed or stopped without resolving all roots.
///
pub use ordered_field_roots::OrderedFieldRootIsolationStatus;
/// Attempts closed-range isolation by subdivision and coefficient sign tests.
///
pub use ordered_field_roots::isolate_ordered_field_polynomial_roots;
/// Separates distinct roots by Sturm counts with explicit endpoint handling.
///
pub use ordered_field_roots::isolate_ordered_field_polynomial_roots_complete;
/// Limits subdivision depth in the Sturm search over a finite closed interval.
///
pub use ordered_field_roots::isolate_ordered_field_polynomial_roots_complete_with_config;
/// Computes a common divisor of greatest degree without leaving the supplied field.
///
pub use ordered_field_roots::ordered_field_polynomial_gcd;
/// Divides by a monic linear factor and returns the quotient in ascending powers.
///
pub use ordered_field_roots::ordered_field_polynomial_linear_quotient;
/// Reduces a query modulo a polynomial with its sign preserved on the zero set.
///
pub use ordered_field_roots::ordered_field_polynomial_sign_remainder;

/// Records a variable's first-degree contribution to a quadratic row.
///
pub use polynomial::QuadraticLinearTerm;
/// Represents a residual by its constant, linear and pairwise coefficient terms.
///
pub use polynomial::QuadraticResidual;
/// Binds an exact coefficient to a variable pair in a quadratic residual.
///
pub use polynomial::QuadraticTerm;
/// Collects constant, linear and squared coefficients for one variable.
///
pub use polynomial::UnivariateQuadraticResidual;

/// Labels a backend decision about membership or sign, including an unknown result.
///
pub use predicates::Classification;
/// Defines how an adapter classifies an exact scalar and explains its decision.
///
pub use predicates::PredicateBackend;
/// Pairs a backend label with its stated reason.
///
pub use predicates::PredicateReport;

/// Reports available ranks and homogeneous nullity, even when consistency remains undecided.
///
pub use rank::ExactAffineRankReport;
/// Distinguishes consistency and inconsistency from missing forms, open signs and stopped work.
///
pub use rank::ExactAffineRankStatus;
/// Compares coefficient and augmented ranks of retained equality and soft rows.
///
pub use rank::analyze_exact_affine_rank;

/// Stores closed exact bounds whose order remains the caller's responsibility.
///
pub use real_interval::RealInterval;

/// Reuse isolated roots for refinement, interval bounds and selected tensor sign queries.
///
pub use represented_root::*;
/// Distinguishes incompatible shapes and unresolved signs from work or storage refusal.
///
pub use residual_replay::DenseResidualReplayError;
/// Retains residual evidence for a candidate vector against a dense system.
///
pub use residual_replay::DenseResidualReplayReport;
/// Assembles sparse coefficients once for repeated candidate checks.
///
pub use residual_replay::SparseLinearSystem;
/// Associates one candidate vector's position with its sparse replay outcome.
///
pub use residual_replay::SparseResidualBatchReplay;
/// Collects results in candidate order for one assembled sparse system.
///
pub use residual_replay::SparseResidualBatchReport;
/// Separates all-zero residuals from a candidate with a certified nonzero row.
///
pub use residual_replay::SparseResidualBatchStatus;
/// Distinguishes sparse shape and index errors, unresolved signs, denied work and refused storage.
///
pub use residual_replay::SparseResidualReplayError;
/// Collects exact row evaluations against the declared sparse system.
///
pub use residual_replay::SparseResidualReplayReport;
/// Keeps the evidence obtained by evaluating one sparse row.
///
pub use residual_replay::SparseResidualReplayRow;
/// Adds an exact contribution to a matrix entry, allowing repeated coordinates.
///
pub use residual_replay::SparseResidualTerm;
/// Checks dimensions and evaluates dense equations at the proposed vector.
///
pub use residual_replay::replay_dense_linear_residuals;
/// Shares one sparse assembly across an ordered batch of candidate vectors.
///
pub use residual_replay::replay_sparse_linear_residual_batch;
/// Validates the declared shape before checking sparse residuals.
///
pub use residual_replay::replay_sparse_linear_residuals;

/// Locates a failing polynomial within an ordered pair.
///
pub use resultant::ResultantInputSide;
/// Describes why the exact Sylvester resultant could not be constructed.
///
pub use resultant::UnivariateResultantError;
/// Groups two polynomial coefficient lists for scheduled elimination.
///
pub use resultant::UnivariateResultantPairInput;
/// Carries only the proofs and failures available at the completed elimination stage.
pub use resultant::UnivariateResultantPairOutcome;
/// Associates a caller label with the corresponding elimination outcome.
pub use resultant::UnivariateResultantPairReport;
/// Reports an exact determinant construction for a pair of polynomial inputs.
///
pub use resultant::UnivariateResultantReport;
/// Separates failure to reserve the batch from an enclosing work denial.
pub use resultant::UnivariateResultantScheduleError;
/// Collects per-pair elimination outcomes in the requested schedule.
///
pub use resultant::UnivariateResultantScheduleReport;
/// Reports why the fraction-free remainder sequence could not be completed.
///
pub use resultant::UnivariateSubresultantChainError;
/// Retains the successive pseudo-remainders used to examine common factors.
///
pub use resultant::UnivariateSubresultantChainReport;
/// Describes a single degree reduction in a polynomial remainder sequence.
///
pub use resultant::UnivariateSubresultantChainStep;
/// Builds the Sylvester resultant from two ascending coefficient lists.
///
pub use resultant::resultant_univariate_polynomials;
/// Checks multiple polynomial pairs and investigates zero resultants for common factors.
///
pub use resultant::schedule_univariate_resultant_pairs;
/// Forms a pseudo-remainder sequence by scaling before each polynomial reduction.
///
pub use resultant::subresultant_chain_univariate_polynomials;

/// Links an isolated interval with the outcome of replaying its candidate witness.
///
pub use root_isolation::AlgebraicRootCandidateReport;
/// Distinguishes missing inputs, proved satisfaction or violation, failed evaluation and undecided replay.
///
pub use root_isolation::AlgebraicRootCandidateStatus;
/// Records sign variations after restricting a polynomial to the query interval.
///
pub use root_isolation::BernsteinRootCountReport;
/// Indicates whether the Bernstein variation bound could be established.
///
pub use root_isolation::BernsteinRootCountStatus;
/// Sets the limits for recursively separating intervals by Bernstein variation.
///
pub use root_isolation::BernsteinSubdivisionConfig;
/// Retains one terminal subinterval and its classification.
///
pub use root_isolation::BernsteinSubdivisionInterval;
/// Separates endpoint witnesses and variation-one intervals from unresolved depth limits.
///
pub use root_isolation::BernsteinSubdivisionIntervalStatus;
/// Collects terminal intervals and variation evidence for a polynomial row.
///
pub use root_isolation::BernsteinSubdivisionReport;
/// Describes whether recursive subdivision finished under its configured bounds.
///
pub use root_isolation::BernsteinSubdivisionStatus;
/// Summarizes sign-variation bounds on real roots of one polynomial.
///
pub use root_isolation::DescartesRootCountReport;
/// Reports whether the coefficient signs allowed Descartes bounds.
///
pub use root_isolation::DescartesRootCountStatus;
/// Pairs exact isolating bounds with a distinct-root count and optional point witness.
///
pub use root_isolation::IsolatedRootInterval;
/// Retains the result and progress of narrowing one selected root interval.
///
pub use root_isolation::IsolatedRootRefinementReport;
/// Describes how refinement ended and whether a usable isolator remains.
///
pub use root_isolation::IsolatedRootRefinementStatus;
/// Controls optional bisection after distinct roots have been separated.
///
pub use root_isolation::RootIsolationConfig;
/// Separates successful isolation from an identity or an unresolved row.
///
pub use root_isolation::RootIsolationStatus;
/// Distinguishes a square-free polynomial from a proved common factor with its derivative.
///
pub use root_isolation::RootMultiplicityStatus;
/// Separates invalid Sturm inputs, undecided proofs and failed storage reservations.
pub use root_isolation::SturmError;
/// Associates an equality row with its polynomial and available root intervals.
///
pub use root_isolation::UnivariateRootIsolationReport;
/// Records the evidence used to count Sturm variations at one argument.
///
pub use root_isolation::UnivariateSturmPoint;
/// Retains a sign-preserving polynomial sequence for repeated root counts.
///
pub use root_isolation::UnivariateSturmSequence;
/// Replay each supplied point at the chosen certification precision against all active constraints.
pub use root_isolation::certify_isolated_root_witnesses;
/// Bounds roots of one expression by variation in its restricted Bernstein coefficients.
///
pub use root_isolation::count_bernstein_univariate_polynomial_interval_expr;
/// Computes interval-specific Bernstein variation bounds for active equality rows.
///
pub use root_isolation::count_bernstein_univariate_polynomial_interval_roots;
/// Bounds root counts from the coefficient sign changes of one expression.
///
pub use root_isolation::count_descartes_univariate_polynomial_expr;
/// Applies Descartes bounds separately to supported active equations.
///
pub use root_isolation::count_descartes_univariate_polynomial_roots;
/// Separates distinct real roots of a single polynomial expression.
///
pub use root_isolation::isolate_univariate_polynomial_expr;
/// Controls optional narrowing after isolating the roots of one expression.
///
pub use root_isolation::isolate_univariate_polynomial_expr_with_config;
/// Returns isolation results by source row for active univariate equalities.
///
pub use root_isolation::isolate_univariate_polynomial_roots;
/// Applies an explicit refinement policy and width target to isolated roots.
///
pub use root_isolation::isolate_univariate_polynomial_roots_with_config;
/// Tests for exactly one distinct real root strictly between the supplied endpoints.
///
pub use root_isolation::polynomial_has_one_distinct_root_in_open_interval;
/// Checks nonnegativity across a closed interval using certified signs and root counts.
pub use root_isolation::prove_univariate_nonnegativity;
/// Narrows a supplied isolator using the original polynomial and refinement controls.
///
pub use root_isolation::refine_isolated_univariate_polynomial_interval;
/// Preserve distinct roots of a nonzero polynomial and report proof or storage failure.
///
pub use root_isolation::square_free_part;
/// Splits a single expression's interval using Bernstein variation bounds.
///
pub use root_isolation::subdivide_bernstein_univariate_polynomial_interval_expr;
/// Collects terminal Bernstein subintervals for each supported active equation.
///
pub use root_isolation::subdivide_bernstein_univariate_polynomial_interval_roots;

/// Counts distinct roots between nonroot endpoints, keeping a failed count separate from zero.
///
pub use root_sign::ordered_field_count_roots;
/// Uses endpoints in the coefficient field directly to count distinct interior roots.
///
pub use root_sign::ordered_field_count_roots_between_values;
/// Evaluates ascending powers at a field element and asks the same field for the sign.
///
pub use root_sign::ordered_field_polynomial_sign_at_value;
/// Applies a signed remainder chain at a root whose uniqueness the caller certifies.
///
pub use root_sign::ordered_field_sign_at_selected_root;
/// Tests vanishing by a common factor and can decline when the evidence is inconclusive.
///
pub use root_sign::ordered_field_vanishes_at_selected_root;
/// Signs a polynomial on one strict singleton, separating refused work
/// and storage from an inconclusive query.
///
pub use root_sign::sign_at_selected_root;
/// Substitutes exact points before signing the remaining axis. Refused
/// work or storage stops the proof and leaves the inputs available for retry.
///
pub use root_sign::sign_at_selected_tuple;
/// Limits vertex enumeration and sign refinement for a small convex hull.
///
pub use simplex_projection::SimplexProjectionConfig;
/// Reports invalid input or resource denial before completing a simplex projection.
///
pub use simplex_projection::SimplexProjectionError;
/// Pairs a closest-point candidate with its barycentric coordinates and proof status.
///
pub use simplex_projection::SimplexProjectionReport;
/// Describes the strength of the evidence for a proposed closest point.
///
pub use simplex_projection::SimplexProjectionStatus;
/// Searches the hull of up to eight vertices for a certified minimum or a feasible upper bound.
///
pub use simplex_projection::project_origin_onto_simplex;
/// Checks vertex subsets under explicit limits and reports whether minimality was proved.
///
pub use simplex_projection::project_origin_onto_simplex_with_config;

/// Selects which end of a retained circular arc participates in a constraint.
///
pub use sketch::SketchArcEndpoint;
/// Specifies the traversal used to measure arc length between two radial vectors.
///
pub use sketch::SketchArcLengthSweep;
/// References a center, endpoint pair and radius for branch-specific arc constraints.
///
pub use sketch::SketchArcOfCircle2;
/// Chooses the circular sector used for point incidence on a retained arc.
///
pub use sketch::SketchArcPointSweep;
/// Selects equal or opposite radial directions at a proposed arc contact.
///
pub use sketch::SketchArcTangencyBranch;
/// Associates a planar center entity with a distance entity supplying its radius.
///
pub use sketch::SketchCircle2;
/// Selects between the radius sum and difference for isolated circle contact.
///
pub use sketch::SketchCircleTangencyBranch;
/// Retains a semantic relationship and its sketch references before equation generation.
///
pub use sketch::SketchConstraint;
/// Identifies a source constraint across generation of one or more residual rows.
///
pub use sketch::SketchConstraintHandle;
/// Selects the geometric relationship and data used to generate sketch residuals.
///
pub use sketch::SketchConstraintKind;
/// Retains four ordered point references for a planar cubic Bézier.
///
pub use sketch::SketchCubic2;
/// References the scalar parameter supplying a sketch distance.
///
pub use sketch::SketchDistance;
/// Groups a geometric definition with its source identity and metadata.
///
pub use sketch::SketchEntity;
/// Specifies a geometric precondition to check independently of equation replay.
///
pub use sketch::SketchEntityDomain;
/// Addresses an entity within its originating sketch.
///
pub use sketch::SketchEntityHandle;
/// Distinguishes the geometric definitions referred to by sketch constraints.
///
pub use sketch::SketchEntityKind;
/// Connects a generated equation or diagnostic to its original constraint.
///
pub use sketch::SketchGeneratedRow;
/// Identifies a generated row or the failure that prevented its creation.
///
pub use sketch::SketchGeneratedRowStatus;
/// Groups sketch objects under an identifier supplied by the caller.
///
pub use sketch::SketchGroupHandle;
/// Selects the start or end of a retained line segment.
///
pub use sketch::SketchLineEndpoint;
/// References two planar endpoints for line and segment constraints.
///
pub use sketch::SketchLineSegment2;
/// References two spatial endpoints for three-dimensional constraints.
///
pub use sketch::SketchLineSegment3;
/// Records the generic problem and the source associations of generated rows.
///
pub use sketch::SketchLoweringReport;
/// Represents a planar direction through two scalar parameter references.
///
pub use sketch::SketchNormal2;
/// Holds four quaternion component references used to construct frame directions.
///
pub use sketch::SketchNormal3;
/// Stores an authored scalar and its metadata before solver variable creation.
///
pub use sketch::SketchParameter;
/// Specifies a scalar validity condition checked before residual evaluation.
///
pub use sketch::SketchParameterDomain;
/// Addresses a parameter within the sketch that owns it.
///
pub use sketch::SketchParameterHandle;
/// References the two scalar parameters of a planar point.
///
pub use sketch::SketchPoint2;
/// Represents a free spatial point by three coordinate parameters.
///
pub use sketch::SketchPoint3;
/// Retains one expression and its purpose within a sketch constraint.
///
pub use sketch::SketchResidualForm;
/// Identifies the contribution of a term to a residual package.
///
pub use sketch::SketchResidualFormKind;
/// Distinguishes proof obligations from expressions used only for proposals.
///
pub use sketch::SketchResidualFormRole;
/// Groups the residual forms belonging to one semantic constraint.
///
pub use sketch::SketchResidualFormsReport;
/// Reports whether the referenced sketch data allowed residual extraction.
///
pub use sketch::SketchResidualFormsStatus;
/// Identifies the construction used to turn a constraint into equations.
///
pub use sketch::SketchResidualStrategy;
/// Carries editor data and declared inputs through lowering without implicit tolerances.
///
pub use sketch::SketchRoundTripMetadata;
/// Indicates the purpose of a retained sketch object during interchange.
///
pub use sketch::SketchRoundTripRole;
/// Owns the authored tables whose insertion order gives meaning to sketch handles.
///
pub use sketch::SketchSolveProblem;
/// Chooses the sign of the cross product of a radius with a regular tangent.
///
pub use sketch::SketchTangentOrientation;
/// References a spatial origin and a frame requiring a unit quaternion.
///
pub use sketch::SketchWorkplane;

/// Returns the new constraint handle with its family, payload and expected lowering strategy.
///
pub use sketch_builders::SketchConstraintBuildReport;
/// Groups authored relationships for diagnostic and proof selection.
///
pub use sketch_builders::SketchConstraintFamily;
/// Builds planar and projected angle equalities with explicit orientation choices.
///
pub use sketch_builders::angle as sketch_angle_builders;
/// Records lengths, radii and distance relations, including projected ranges.
///
pub use sketch_builders::distance as sketch_distance_builders;
/// Records point coincidence and membership on lines, arcs, circles and cubics.
///
pub use sketch_builders::incidence as sketch_incidence_builders;
/// Adds a soft target that pulls a parameter toward a specified value.
///
pub use sketch_builders::objective as sketch_objective_builders;
/// Records axis alignment, parallelism, perpendicularity and direction constraints.
///
pub use sketch_builders::orientation as sketch_orientation_builders;
/// Adds bounds, relative order or a margin between parameters.
///
pub use sketch_builders::ranges as sketch_range_builders;
/// Builds midpoint and reflection relationships in planar or spatial coordinates.
///
pub use sketch_builders::symmetry as sketch_symmetry_builders;
/// Records tangent and higher-order contact requirements with selected branches.
///
pub use sketch_builders::tangency as sketch_tangency_builders;

/// Assembles preflight, lowering and replay evidence for the current sketch.
///
pub use sketch_certificates::SketchConstructionCertificate;
/// Separates a certified construction from incomplete lowering or failed checks.
///
pub use sketch_certificates::SketchConstructionCertificateStatus;
/// Links a retained source object to its identity and interchange metadata.
///
pub use sketch_certificates::SketchConstructionProvenance;
/// Counts lossy adapter declarations and proposal-only rows, reserving fields for future proofs.
///
pub use sketch_certificates::SketchConstructionTraceCounts;
/// Checks the current parameter values through preflight, lowering and candidate replay.
///
pub use sketch_certificates::certify_sketch_construction;

/// Associates a specific degeneracy test with its source entity and outcome.
///
pub use sketch_degeneracy::SketchDegeneracyCheck;
/// Selects a collapse, normal or workplane condition for preflight.
///
pub use sketch_degeneracy::SketchDegeneracyKind;
/// Collects evidence of degeneracy and nondegeneracy across retained entities.
///
pub use sketch_degeneracy::SketchDegeneracyReport;
/// Records whether a geometric degeneracy was decided or remains unresolved.
///
pub use sketch_degeneracy::SketchDegeneracyStatus;
/// Checks simple collapses and frame conditions using the default predicate settings.
///
pub use sketch_degeneracy::preflight_sketch_degeneracies;
/// Runs entity degeneracy checks with the supplied decision policy.
///
pub use sketch_degeneracy::preflight_sketch_degeneracies_with_policy;

/// Associates a retained scalar with the outcome of a declared domain check.
///
pub use sketch_domains::SketchParameterDomainCheck;
/// Identifies the scalar restriction being tested, including angular and periodic domains.
///
pub use sketch_domains::SketchParameterDomainKind;
/// Collects preflight results for declared constraints on scalar parameters.
///
pub use sketch_domains::SketchParameterDomainReport;
/// Separates certified validity or invalidity from an unknown domain result.
///
pub use sketch_domains::SketchParameterDomainStatus;
/// Checks declared parameter restrictions using the default policy's certified decisions.
///
pub use sketch_domains::preflight_sketch_parameter_domains;
/// Tests exact retained parameter values against explicit domains under the selected policy.
///
pub use sketch_domains::preflight_sketch_parameter_domains_with_policy;

/// Relates a geometric precondition to the entity that declared it.
///
pub use sketch_entity_domains::SketchEntityDomainCheck;
/// Identifies the required unit, positive, nonzero or nondegenerate entity property.
///
pub use sketch_entity_domains::SketchEntityDomainKind;
/// Collects geometric domain results separately from residual satisfaction.
///
pub use sketch_entity_domains::SketchEntityDomainReport;
/// Describes the evidence obtained for one declared geometric precondition.
///
pub use sketch_entity_domains::SketchEntityDomainStatus;
/// Checks declared geometric requirements using the default predicate policy.
///
pub use sketch_entity_domains::preflight_sketch_entity_domains;
/// Visits entity obligations in the retained sketch under a supplied policy.
///
pub use sketch_entity_domains::preflight_sketch_entity_domains_with_policy;

/// Traces failed equation diagnostics back to authored sketch constraints.
///
pub use sketch_failed_constraints::SketchFailedConstraintReport;
/// Links a generated row diagnostic to its originating sketch relationship.
///
pub use sketch_failed_constraints::SketchFailedConstraintRow;
/// Classifies a source-level problem found during lowering or equation replay.
///
pub use sketch_failed_constraints::SketchFailedConstraintStatus;
/// Relates default candidate diagnostics to the constraints of a retained sketch.
///
pub use sketch_failed_constraints::diagnose_sketch_failed_constraints;
/// Lowers once and traces configured replay and rank findings to their source.
///
pub use sketch_failed_constraints::diagnose_sketch_failed_constraints_with_config;

/// Pairs an editable example sketch with its expected lowering size.
///
pub use sketch_fixtures::SketchCompatibilityFixture;
/// Identifies which catalog construction supplied a replay's equations.
///
pub use sketch_fixtures::SketchCompatibilityFixtureKind;
/// Retains the generated rows and candidate checks at the initial bindings.
///
pub use sketch_fixtures::SketchCompatibilityReplayReport;
/// Lowers an authored fixture and checks its starting values against the generated rows.
///
pub use sketch_fixtures::replay_sketch_compatibility_fixture;
/// Creates independent copies of the six built-in sketches for replay.
///
pub use sketch_fixtures::sketch_compatibility_fixtures;

/// Identifies whether a unit declaration belongs to a parameter, entity or constraint.
///
pub use sketch_units::SketchUnitToleranceObjectKind;
/// Collects checks on unit and tolerance metadata without changing solver precision.
///
pub use sketch_units::SketchUnitToleranceReport;
/// Associates one source object's declarations with their validation outcome.
///
pub use sketch_units::SketchUnitToleranceRow;
/// Separates missing units and negative tolerances from unresolved tolerance signs.
///
pub use sketch_units::SketchUnitToleranceStatus;
/// Checks declarations using only certified stages of the default audit policy.
///
pub use sketch_units::audit_sketch_unit_tolerances;
/// Tests declared tolerances without accepting an approximate sign as proof.
///
pub use sketch_units::audit_sketch_unit_tolerances_with_policy;

/// Keeps the resolved frame columns separate from the quaternion norm decision.
///
pub use sketch_workplanes::SketchWorkplaneFrameReport;
/// Distinguishes an admitted frame from reference errors and failed norm checks.
///
pub use sketch_workplanes::SketchWorkplaneFrameStatus;
/// Records the result of mapping a planar point through a retained spatial frame.
///
pub use sketch_workplanes::SketchWorkplanePointLiftReport;
/// Reports the workplane coordinates obtained from a spatial point and frame.
///
pub use sketch_workplanes::SketchWorkplanePointProjectionReport;
/// Maps a planar point into space after default frame certification.
///
pub use sketch_workplanes::lift_sketch_point2_to_workplane3;
/// Requires frame certification under the supplied policy before lifting a point.
///
pub use sketch_workplanes::lift_sketch_point2_to_workplane3_with_policy;
/// Computes planar coordinates in a workplane checked under the default policy.
///
pub use sketch_workplanes::project_sketch_point3_to_workplane2;
/// Projects a spatial point after checking its workplane with the selected policy.
///
pub use sketch_workplanes::project_sketch_point3_to_workplane2_with_policy;
/// Resolves a workplane and checks its orientation carrier using the default policy.
///
pub use sketch_workplanes::sketch_workplane_frame;
/// Reconstructs frame columns and reports the unit-norm check under an explicit policy.
///
pub use sketch_workplanes::sketch_workplane_frame_with_policy;

/// Pulls a variable toward a drag target during seeded numerical proposals.
///
pub use solver::DraggedParameterWeight;
/// Sets iteration bounds, stopping thresholds and the numerical proposal engine.
///
pub use solver::SolverConfig;
/// Pairs a starting problem with its proposal configuration.
///
pub use solver::SolverState;
/// Consumes the starting problem and reports proposal diagnostics, without certifying a solution.
///
pub use solver::run_proposal;

/// Organizes analyzed rows by the solver work they require.
///
pub use solver_block::SolverBlock;
/// Summarizes scheduling categories over the analyzed problem.
///
pub use solver_block::SolverBlockFacts;
/// Retains scheduling facts tied to a source constraint.
///
pub use solver_block::SolverBlockRow;
/// Separates inactive and constant rows from affine, polynomial and other work.
///
pub use solver_block::SolverBlockRowKind;

/// Associates an accumulated sparse matrix entry with its structural classification.
///
pub use sparse_pattern::SparsePatternEntry;
/// Distinguishes proved zero and nonzero entries from unresolved signs.
///
pub use sparse_pattern::SparsePatternEntryStatus;
/// Reports sparse shape or index errors, refused storage and denied scheduling work.
///
pub use sparse_pattern::SparsePatternError;
/// Records a symbolic elimination choice and its effect on the sparsity pattern.
///
pub use sparse_pattern::SymbolicSparseEliminationStep;
/// Retains the symbolic schedule used to assess sparse factorization.
///
pub use sparse_pattern::SymbolicSparseFactorizationReport;
/// Accumulates sparse entries before analyzing the structure of elimination.
///
pub use sparse_pattern::analyze_sparse_bareiss_elimination_pattern;

/// Builds symbolic arithmetic nodes over exact scalar constants and variable references.
///
pub use symbolic::Expr;
/// Classifies polynomial degree conservatively on the expression's domain.
///
pub use symbolic::ExprDegree;
/// Reports a failed evaluation at the supplied symbol bindings.
///
pub use symbolic::ExprEvalError;
/// Summarizes expression structure and dependencies before numeric evaluation.
///
pub use symbolic::ExprFacts;
/// Identifies a solver variable in expressions and evaluation contexts.
///
pub use symbolic::SymbolId;
/// Attaches descriptive metadata to a symbol occurrence.
///
pub use symbolic::SymbolRef;

/// Stores ascending powers along each axis in a dense row-major coefficient array.
///
pub use tensor_resultant::DenseTensorPolynomial;
/// Records elimination of a specified tensor axis and its resulting projection.
///
pub use tensor_resultant::TensorConstraintResultantReport;
/// Distinguishes a completed constrained projection from failed or limited construction.
///
pub use tensor_resultant::TensorConstraintResultantStatus;
/// Eliminates one axis against a univariate constraint normalized to monic form.
///
pub use tensor_resultant::resultant_tensor_polynomial_univariate_constraint;

#[cfg(test)]
mod solver_contract_tests;

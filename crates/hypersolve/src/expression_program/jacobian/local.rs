//! Single-operator partials with formal inputs 0 and 1. The formulas are
//! the simplified trees for independent symbols. Keep the original source
//! guards and the precise operation order, even for division by a square.

use super::{
    BinaryOperation, ExpressionBudget, ExpressionError, ExpressionNode, ExpressionProgram,
    SymbolId, UnaryOperation,
};
use hyperreal::{Rational, Real};

/// Borrow the children of a fixed local rule. No node owns a boxed subtree.
#[derive(Clone)]
enum Formula<'a> {
    /// Exact integer or the constant natural logarithm of ten.
    Constant(
        /// Scalar leaf imported with its original representation.
        Real,
    ),
    /// Formal argument to be rebound to a previously imported graph node.
    Input(
        /// Zero for the first input and one for the second.
        u32,
    ),
    /// Apply one unary operation after its operand.
    Unary(
        /// Operation including any signed integer exponent.
        UnaryOperation,
        /// Local subtree for the argument.
        &'a Self,
    ),
    /// Preserve operand order within the derivative rule.
    Binary(
        /// Operation joining the two subtrees.
        BinaryOperation,
        /// Subtree visited first.
        &'a Self,
        /// Subtree visited second.
        &'a Self,
    ),
}
impl crate::symbolic::Operand for Formula<'_> {
    /// Only a literal can trigger a scalar identity.
    fn literal(&self) -> Option<&Real> {
        if let Self::Constant(value) = self {
            Some(value)
        } else {
            None
        }
    }
    /// Only formal input leaves and constants are discarded in local rules.
    fn can_discard(&self) -> bool {
        matches!(self, Self::Constant(_) | Self::Input(_))
    }
    /// Keep the exact scalar produced by symbolic simplification.
    fn scalar(value: Real) -> Self {
        Self::Constant(value)
    }
}

/// Fold a local binary node without allocating an owned expression tree.
/// All divisors in these rules depend on a formal input.
fn binary<'a>(op: BinaryOperation, a: &'a Formula<'a>, b: &'a Formula<'a>) -> Formula<'a> {
    use crate::symbolic::{simplify_add, simplify_mul, simplify_sub};
    let keep = |_, _| Formula::Binary(op, a, b);
    match op {
        BinaryOperation::Add => simplify_add(a.clone(), b.clone(), keep),
        BinaryOperation::Sub => simplify_sub(a.clone(), b.clone(), keep),
        BinaryOperation::Mul => simplify_mul(a.clone(), b.clone(), keep),
        BinaryOperation::Div => Formula::Binary(op, a, b),
    }
}
impl Formula<'_> {
    /// Use the ordinary tree importer so traversal, slot and work limits
    /// agree with importing the corresponding symbolic derivative.
    fn compile(
        &self,
        bindings: &[SymbolId],
        budget: &mut ExpressionBudget,
    ) -> Result<ExpressionProgram, ExpressionError> {
        ExpressionProgram::compile_trees(
            std::slice::from_ref(self),
            bindings,
            budget,
            |tree| match tree {
                Self::Input(_) | Self::Constant(_) => (None, None),
                Self::Unary(_, input) => (Some(*input), None),
                Self::Binary(_, left, right) => (Some(*left), Some(*right)),
            },
            |tree, stack| {
                Ok(match tree {
                    Self::Input(i) => {
                        ExpressionNode::Variable(crate::SymbolRef::new(SymbolId(*i), None))
                    }
                    Self::Constant(n) => ExpressionNode::Constant(n.clone()),
                    Self::Unary(op, _) => ExpressionNode::Unary {
                        operation: *op,
                        input: stack.pop().expect("unary input"),
                    },
                    Self::Binary(op, _, _) => {
                        let right = stack.pop().expect("right input");
                        let left = stack.pop().expect("left input");
                        ExpressionNode::Binary {
                            operation: *op,
                            left,
                            right,
                        }
                    }
                })
            },
        )
    }
}

/// Compile one formal partial of a nonleaf. No operand expression or
/// derivative is substituted until the local graph has been validated.
pub(super) fn partial(
    node: &ExpressionNode,
    column: usize,
    budget: &mut ExpressionBudget,
) -> Result<ExpressionProgram, ExpressionError> {
    use BinaryOperation::{Add, Div, Mul, Sub};
    use Formula::{Constant, Input, Unary as U};
    use UnaryOperation::*;
    let (x, y) = (Input(0), Input(1));
    let int = |n: i64| Constant(Real::new(Rational::new(n)));
    let bindings = [SymbolId(0), SymbolId(1)];
    match node {
        ExpressionNode::Unary { operation, .. } => {
            let mut emit = |rule: Formula<'_>| rule.compile(&bindings[..1], budget);
            match *operation {
                Neg => emit(Constant(-Real::new(Rational::new(1)))),
                PowI(0) => emit(int(0)),
                PowI(1) => emit(binary(Add, &binary(Mul, &int(0), &x), &int(1))),
                PowI(n) => {
                    // n-1 does not fit for the most negative exponent.
                    // Division preserves the source's nonzero-base guard.
                    let coefficient = int(n);
                    let base = U(PowI(n), &x);
                    let power = match n {
                        i64::MIN => binary(Div, &base, &x),
                        2 => x.clone(),
                        _ => U(PowI(n - 1), &x),
                    };
                    let derivative = int(1);
                    emit(binary(Mul, &binary(Mul, &coefficient, &power), &derivative))
                }
                Sqrt => emit(binary(Div, &int(1), &binary(Mul, &int(2), &U(Sqrt, &x)))),
                Sin => emit(binary(Mul, &int(1), &U(Cos, &x))),
                Cos => emit(U(Neg, &binary(Mul, &int(1), &U(Sin, &x)))),
                Ln => emit(binary(Div, &int(1), &x)),
                Log10 => {
                    let log = Real::new(Rational::new(10))
                        .ln()
                        .expect("positive argument");
                    emit(binary(Div, &int(1), &binary(Mul, &x, &Constant(log))))
                }
                Asin | Acos | Atanh => {
                    let numerator = int(1);
                    let one = int(1);
                    let square = U(PowI(2), &x);
                    let difference = binary(Sub, &one, &square);
                    if *operation == Atanh {
                        return emit(binary(Div, &numerator, &difference));
                    }
                    let root = U(Sqrt, &difference);
                    let derivative = binary(Div, &numerator, &root);
                    if *operation == Acos {
                        emit(U(Neg, &derivative))
                    } else {
                        emit(derivative)
                    }
                }
                Acosh => {
                    let numerator = int(1);
                    let one = int(1);
                    let other = int(1);
                    let left = U(Sqrt, &binary(Sub, &x, &one));
                    let right = U(Sqrt, &binary(Add, &x, &other));
                    emit(binary(Div, &numerator, &binary(Mul, &left, &right)))
                }
            }
        }
        ExpressionNode::Binary { operation, .. } => {
            let mut emit = |rule: Formula<'_>| rule.compile(&bindings, budget);
            let dx = || int(i64::from(column == 0));
            let dy = || int(i64::from(column == 1));
            match *operation {
                Add | Sub => emit(binary(*operation, &dx(), &dy())),
                Mul => {
                    let dy = dy();
                    let dx = dx();
                    emit(binary(Add, &binary(Mul, &x, &dy), &binary(Mul, &dx, &y)))
                }
                Div => {
                    let dx = dx();
                    let dy = dy();
                    let left = binary(Mul, &dx, &y);
                    let right = binary(Mul, &x, &dy);
                    emit(binary(Div, &binary(Sub, &left, &right), &U(PowI(2), &y)))
                }
            }
        }
        _ => unreachable!("a leaf has no operand partial"),
    }
}

/// Compare the local graph and import charge to differentiating an independent
/// symbolic input for every operand, including both signed power boundaries.
#[test]
fn local_rules_match_symbolic_derivatives() {
    use crate::Expr;
    let ids = [SymbolId(0), SymbolId(1)];
    let [x, y] = ids.map(Expr::anonymous_symbol);
    let fresh = || ExpressionBudget::new(1000, 10000);
    let check = |expr: Expr, arity: usize| {
        let ids = &ids[..arity];
        let source =
            ExpressionProgram::compile(std::slice::from_ref(&expr), ids, &mut fresh()).unwrap();
        let node = source.definition().nodes.last().unwrap();
        for (column, &id) in ids.iter().enumerate() {
            let (mut reference, mut candidate) = (fresh(), fresh());
            let expected =
                ExpressionProgram::compile(&[expr.derivative(id)], ids, &mut reference).unwrap();
            let actual = partial(node, column, &mut candidate).unwrap();
            assert_eq!(
                actual.definition(),
                expected.definition(),
                "{expr:?} column {column}"
            );
            assert_eq!(candidate.remaining_work(), reference.remaining_work());
        }
    };
    for expr in [
        -x.clone(),
        x.clone().sqrt(),
        x.clone().sin(),
        x.clone().cos(),
        x.clone().ln(),
        x.clone().log10(),
        x.clone().asin(),
        x.clone().acos(),
        x.clone().acosh(),
        x.clone().atanh(),
    ] {
        check(expr, 1);
    }
    for exponent in [i64::MIN, -2, -1, 0, 1, 2, 3, i64::MAX] {
        check(x.clone().powi(exponent), 1);
    }
    for expr in [
        x.clone() + y.clone(),
        x.clone() - y.clone(),
        x.clone() * y.clone(),
        x / y,
    ] {
        check(expr, 2);
    }
}

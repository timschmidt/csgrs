//! Borrowed expression walks. A short path stays inline. Reserve
//! additional pending work before publishing it to the stack.

use super::{Expr, ExprEvalError, Real, SymbolId};
use std::collections::{HashMap, TryReserveError};

/// A LIFO for suspended tree operations. Once the inline prefix fills,
/// only the suffix grows and moves when its allocation changes.
pub(crate) struct ExpressionStack<T> {
    /// Pending operations nearest the root of the tree.
    prefix: [Option<T>; 8],
    /// Number of occupied slots in the prefix.
    used: usize,
    /// Additional operations in traversal order.
    suffix: Vec<T>,
}

impl<T> ExpressionStack<T> {
    /// Start without allocating a traversal table.
    pub(crate) fn new() -> Self {
        Self {
            prefix: [const { None }; 8],
            used: 0,
            suffix: Vec::new(),
        }
    }

    /// Save one more operation, propagating capacity and allocation failures.
    pub(crate) fn push(&mut self, entry: T) -> Result<(), TryReserveError> {
        if self.used == self.prefix.len() {
            self.suffix.try_reserve(1)?;
        }
        self.push_allocating(entry);
        Ok(())
    }

    /// Use ordinary vector growth for allocating APIs, or the space
    /// already checked by [`Self::push`] for fallible operations.
    pub(crate) fn push_allocating(&mut self, entry: T) {
        if self.used < self.prefix.len() {
            self.prefix[self.used] = Some(entry);
            self.used += 1;
        } else {
            self.suffix.push(entry);
        }
    }

    /// Read the live entries from root to leaf, including any spilled
    /// suffix. This lets diagnostics materialize only the paths they emit.
    pub(crate) fn iter(&self) -> impl Iterator<Item = &T> {
        self.prefix[..self.used]
            .iter()
            .map(|slot| slot.as_ref().expect("occupied stack prefix"))
            .chain(&self.suffix)
    }

    /// Recover the newest operation, draining the suffix before the prefix.
    pub(crate) fn pop(&mut self) -> Option<T> {
        if let Some(value) = self.suffix.pop() {
            return Some(value);
        }
        self.used = self.used.checked_sub(1)?;
        self.prefix[self.used].take()
    }
}

impl Expr {
    /// Evaluate a symbol-free operand with empty bindings. Even a
    /// symbol used only in a cancelled term or a guard prevents folding.
    /// Keep a scalar evaluation failure distinct from a variable operand.
    pub(crate) fn constant_value(&self) -> Result<Option<Real>, ExprEvalError> {
        if !self.checked_facts()?.is_constant() {
            return Ok(None);
        }
        self.eval_real(&HashMap::new()).map(Some)
    }

    /// Evaluate in source order with constant call depth for the borrowed
    /// expression tree. Every operation runs after its operands. A failed
    /// left operand prevents evaluation of the right one. A missing binding
    /// retains its occurrence and a scalar failure retains its Hyperreal cause.
    ///
    /// A refused traversal buffer or diagnostic label gives
    /// [`ExprEvalError::StorageUnavailable`]. Scalar internals and destruction
    /// of the caller's owned tree have separate resource requirements.
    pub fn eval_real(&self, bindings: &HashMap<SymbolId, Real>) -> Result<Real, ExprEvalError> {
        self.fold_tree(
            |stack, item| Ok(stack.push(item)?),
            |leaf| match leaf {
                Self::Constant(value) => Ok(value.clone()),
                Self::Symbol(symbol) => match bindings.get(&symbol.id) {
                    Some(value) => Ok(value.clone()),
                    None => Err(ExprEvalError::UnboundSymbol(symbol.try_copy()?)),
                },
                _ => unreachable!("expected a leaf"),
            },
            |parent, value| {
                match parent {
                    Self::Neg(_) => Ok(-value),
                    Self::PowI(_, exponent) => value.powi((*exponent).into()),
                    Self::Sqrt(_) => value.sqrt(),
                    Self::Sin(_) => Ok(value.sin()),
                    Self::Cos(_) => Ok(value.cos()),
                    Self::Ln(_) => value.ln(),
                    Self::Log10(_) => value.log10(),
                    Self::Asin(_) => value.asin(),
                    Self::Acos(_) => value.acos(),
                    Self::Acosh(_) => value.acosh(),
                    Self::Atanh(_) => value.atanh(),
                    _ => unreachable!("expected a unary operation"),
                }
                .map_err(ExprEvalError::Hyperreal)
            },
            |parent, left, right| match parent {
                Self::Add(..) => Ok(left + right),
                Self::Sub(..) => Ok(left - right),
                Self::Mul(..) => Ok(left * right),
                Self::Div(..) => (left / right).map_err(ExprEvalError::Hyperreal),
                _ => unreachable!("expected a binary operation"),
            },
        )
    }

    /// Fold a borrowed tree in left-to-right postorder. Each suspended
    /// parent carries a completed left value only during its right subtree.
    /// Scalar replay and degree analysis have different failure contracts,
    /// so the caller supplies the growth policy and node reductions.
    #[inline]
    pub(super) fn fold_tree<'a, T, E>(
        &'a self,
        mut push: impl FnMut(
            &mut ExpressionStack<(&'a Expr, Option<T>)>,
            (&'a Expr, Option<T>),
        ) -> Result<(), E>,
        mut leaf: impl FnMut(&Expr) -> Result<T, E>,
        unary: impl Fn(&Expr, T) -> Result<T, E>,
        binary: impl Fn(&Expr, T, T) -> Result<T, E>,
    ) -> Result<T, E> {
        let mut pending = ExpressionStack::new();
        let mut node = self;
        loop {
            while let Some(left) = node.inputs().0 {
                push(&mut pending, (node, None))?;
                node = left;
            }
            let mut value = leaf(node)?;
            loop {
                let Some((parent, left)) = pending.pop() else {
                    return Ok(value);
                };
                if let Some(left) = left {
                    value = binary(parent, left, value)?;
                } else if let Some(right) = parent.inputs().1 {
                    push(&mut pending, (parent, Some(value)))?;
                    node = right;
                    break;
                } else {
                    value = unary(parent, value)?;
                }
            }
        }
    }
}

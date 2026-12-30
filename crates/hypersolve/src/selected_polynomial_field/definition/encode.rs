//! Export shared field and coordinate definitions in dependency order.

use super::super::{Coordinates, FieldData, SelectedPolynomialField};
use super::*;
use crate::integer_interpolation::reserved_row;
use crate::radical_expression::ExactPolynomialRing;
use crate::recursive_quadratic_field::{
    RecursiveQuadraticField, RecursiveQuadraticValue, RecursiveQuadraticValueData,
};
use crate::root_isolation::copy_row;
use SelectedPolynomialExportError as Error;
use std::{collections::HashMap, sync::Arc};

/// One owned handle kept alive while assigning graph record indices.
#[derive(Clone)]
enum Input {
    /// A selected polynomial field or a common-field construction.
    Field(
        /// Owned handle to its defining field.
        SelectedPolynomialField,
    ),
    /// A selected scalar with native or polynomial quotient coordinates.
    Value(
        /// Owned handle to the scalar and its field.
        SelectedPolynomialValue,
    ),
    /// A base or extension in the recursive quadratic tower.
    NativeField(
        /// Native field supplying the radical basis.
        RecursiveQuadraticField,
    ),
    /// A value represented in a recursive quadratic field.
    NativeValue(
        /// Native coefficient expression and its field.
        RecursiveQuadraticValue,
    ),
}

/// Variant tag and live allocation address for deduplication within this export.
type Key = (u8, usize);

impl Input {
    /// Identify the allocation, with separate tags for selected and native storage.
    fn key(&self) -> Key {
        match self {
            Self::Field(v) => (0, Arc::as_ptr(&v.0) as usize),
            Self::Value(v) => (1, Arc::as_ptr(&v.0) as usize),
            Self::NativeField(RecursiveQuadraticField::Base(v)) => {
                (2, triomphe::Arc::as_ptr(v) as usize)
            }
            Self::NativeField(RecursiveQuadraticField::Extension(v)) => {
                (3, triomphe::Arc::as_ptr(v) as usize)
            }
            Self::NativeValue(v) => (4, triomphe::Arc::as_ptr(&v.data) as usize),
        }
    }

    /// Resolve one dependency by its position in the original recipe.
    /// Visit the field before its values, and numerators before denominators.
    /// A joined field retains its two construction operands. It never exports
    /// a second, independent selection for the transported generator.
    fn dependency(&self, index: usize) -> Option<Self> {
        match self {
            Self::Field(v) => match (v.0.as_ref(), index) {
                (FieldData::Recursive(field), 0) => Some(Self::NativeField(field.clone())),
                (FieldData::Extension { parent, .. }, 0) => Some(Self::Field(parent.clone())),
                (
                    FieldData::Extension {
                        origin: Some(origin),
                        ..
                    },
                    1,
                ) => Some(Self::Field(origin.0.clone())),
                (
                    FieldData::Extension {
                        origin: None,
                        defining,
                        ..
                    },
                    i,
                ) => defining.get(i - 1).cloned().map(Self::Value),
                _ => None,
            },
            Self::Value(v) => match (&v.0.coordinates, index) {
                (_, 0) => Some(Self::Field(v.field().clone())),
                (Coordinates::Recursive(scalar), 1) => {
                    Some(Self::NativeValue(scalar.numerator.clone()))
                }
                (Coordinates::Recursive(scalar), 2) => {
                    Some(Self::NativeValue(scalar.denominator.clone()))
                }
                (
                    Coordinates::Extension {
                        numerator,
                        denominator,
                    },
                    i,
                ) => numerator
                    .iter()
                    .chain(denominator)
                    .nth(i - 1)
                    .cloned()
                    .map(Self::Value),
                _ => None,
            },
            Self::NativeField(RecursiveQuadraticField::Base(_)) => None,
            Self::NativeField(RecursiveQuadraticField::Extension(v)) => match index {
                0 => Some(Self::NativeField(v.parent().clone())),
                1 => Some(Self::NativeValue(v.radicand().clone())),
                _ => None,
            },
            Self::NativeValue(v) => match (v.data.as_ref(), index) {
                (_, 0) => Some(Self::NativeField(v.field())),
                (RecursiveQuadraticValueData::Extension { retained, .. }, 1) => {
                    Some(Self::NativeValue(retained.clone()))
                }
                (RecursiveQuadraticValueData::Extension { radical, .. }, 2) => {
                    Some(Self::NativeValue(radical.clone()))
                }
                _ => None,
            },
        }
    }

    /// Emit the original recipe using assigned indices for every dependency.
    /// All referenced inputs have already been emitted. A failed row or
    /// native tensor copy drops this record and aborts the enclosing export.
    fn node(&self, ids: &HashMap<Key, usize>) -> Result<SelectedPolynomialDefinitionNode, Error> {
        use SelectedPolynomialDefinitionNode as Node;
        let id = |input: Self| ids[&input.key()];
        let values = |row: &[SelectedPolynomialValue]| -> Result<_, Error> {
            let mut indices = reserved_row(row.len())?;
            indices.extend(row.iter().cloned().map(|v| id(Self::Value(v))));
            Ok(indices)
        };
        Ok(match self {
            Self::Field(v) => match v.0.as_ref() {
                FieldData::Recursive(field) => Node::NativeField {
                    native: id(Self::NativeField(field.clone())),
                },
                FieldData::Extension {
                    parent,
                    origin: Some(origin),
                    ..
                } => Node::JoinedField {
                    first: id(Self::Field(parent.clone())),
                    second: id(Self::Field(origin.0.clone())),
                },
                FieldData::Extension {
                    parent,
                    defining,
                    interval,
                    ..
                } => Node::PolynomialField {
                    parent: id(Self::Field(parent.clone())),
                    coefficients: values(defining)?,
                    lower: interval.lower.clone(),
                    upper: interval.upper.clone(),
                },
            },
            Self::Value(v) => {
                let field = id(Self::Field(v.field().clone()));
                match &v.0.coordinates {
                    Coordinates::Recursive(scalar) => Node::NativeValue {
                        field,
                        numerator: id(Self::NativeValue(scalar.numerator.clone())),
                        denominator: id(Self::NativeValue(scalar.denominator.clone())),
                    },
                    Coordinates::Extension {
                        numerator,
                        denominator,
                    } => Node::PolynomialValue {
                        field,
                        numerator: values(numerator)?,
                        denominator: values(denominator)?,
                    },
                }
            }
            Self::NativeField(RecursiveQuadraticField::Base(v)) => {
                let mut sources = reserved_row(v.sources().len())?;
                for root in v.sources() {
                    sources.push(SelectedPolynomialRootDefinition {
                        constraint_index: root.constraint_index,
                        symbol: root.symbol,
                        interval_index: root.interval_index,
                        polynomial: copy_row(&root.polynomial_coefficients)?,
                        lower: root.interval.lower.clone(),
                        upper: root.interval.upper.clone(),
                        exact_root: root.interval.exact_root.clone(),
                    });
                }
                Node::NativeBase {
                    sources,
                    first_speed_squared: v
                        .first_speed_squared()
                        .checked_copy()
                        .ok_or(Error::StorageUnavailable)?,
                    second_speed_squared: v
                        .second_speed_squared()
                        .checked_copy()
                        .ok_or(Error::StorageUnavailable)?,
                }
            }
            Self::NativeField(RecursiveQuadraticField::Extension(v)) => Node::NativeExtension {
                parent: id(Self::NativeField(v.parent().clone())),
                radicand: id(Self::NativeValue(v.radicand().clone())),
            },
            Self::NativeValue(v) => {
                let field = id(Self::NativeField(v.field()));
                match v.data.as_ref() {
                    RecursiveQuadraticValueData::Base { expression, .. } => Node::NativeBaseValue {
                        field,
                        expression: expression.checked_copy().ok_or(Error::StorageUnavailable)?,
                    },
                    RecursiveQuadraticValueData::Extension {
                        retained, radical, ..
                    } => Node::NativeExtensionValue {
                        field,
                        retained: id(Self::NativeValue(retained.clone())),
                        radical: id(Self::NativeValue(radical.clone())),
                    },
                }
            }
        })
    }
}

/// Traverse the immutable DAG in postorder. Only the current ancestor path
/// needs a stack entry. Repeated outputs and wide coefficient rows use no
/// pending sibling list. Discard the entire graph on either kind of refusal.
pub(super) fn encode(
    values: &[SelectedPolynomialValue],
    limit: usize,
) -> Result<SelectedPolynomialDefinition, Error> {
    let mut ids = HashMap::new();
    let mut nodes = Vec::new();
    let mut stack = Vec::new();
    let too_many = Error::NodeLimit(SelectedPolynomialNodeLimit { limit });
    for value in values {
        let root = Input::Value(value.clone());
        if ids.contains_key(&root.key()) {
            continue;
        }
        if nodes.len() == limit {
            return Err(too_many);
        }
        stack.try_reserve(1)?;
        stack.push((root, 0));
        while let Some((input, next)) = stack.last_mut() {
            if let Some(child) = input.dependency(*next) {
                *next += 1;
                if !ids.contains_key(&child.key()) {
                    // Every active ancestor is distinct and has yet to
                    // consume a record. Check the child before growing.
                    if stack.len() == limit - nodes.len() {
                        return Err(too_many);
                    }
                    stack.try_reserve(1)?;
                    stack.push((child, 0));
                }
                continue;
            }
            ids.try_reserve(1)?;
            nodes.try_reserve(1)?;
            let node = input.node(&ids)?;
            ids.insert(input.key(), nodes.len());
            nodes.push(node);
            stack.pop();
        }
    }
    let mut roots = reserved_row(values.len())?;
    roots.extend(values.iter().cloned().map(|v| ids[&Input::Value(v).key()]));
    Ok(SelectedPolynomialDefinition { nodes, roots })
}

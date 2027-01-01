//! Rebuild a shared coefficient graph without expanding its paths into a tree.
//! One operation fixes the source tower and the image of each level.

use super::{
    RecursiveQuadraticBaseField as Base, RecursiveQuadraticExtension as Extension,
    RecursiveQuadraticExtensionEmbedding as Pair, RecursiveQuadraticField as Field,
    RecursiveQuadraticForeignBaseEmbedding as Foreign, RecursiveQuadraticRebase as Rebase,
    RecursiveQuadraticValue as Value, RecursiveQuadraticValueData as Data, *,
};
use crate::symbolic::ExpressionStack;
use std::collections::HashMap;

/// The rule for the current level. Only a foreign substitution or join
/// can insert additional target generators between two source levels.
#[derive(Clone, Copy)]
pub(super) enum Transport<'a> {
    /// Multiply the four base terms without changing any field.
    Scale(
        /// Nonzero, nonunit factor after the public shortcuts.
        &'a Real,
    ),
    /// Copy the base coordinates and follow the supplied generator pairs.
    Equivalent {
        /// Independently owned base with the same selection and speeds.
        base: &'a Arc<Base>,
        /// Proved correspondences for occupied extension levels.
        pairs: &'a [Pair],
    },
    /// Substitute the checked axes while retaining the speed basis.
    Axes(
        /// Checked source and target correspondence.
        &'a Rebase,
    ),
    /// Substitute the speed roots as well as the axes.
    Foreign {
        /// Selected root and generator images.
        map: &'a Foreign,
        /// Level to which the resulting expression must be lifted.
        destination: &'a Field,
    },
    /// Lift a shared ancestor or follow a joined generator.
    Join {
        /// Correspondences above the common prefix, searched newest first.
        pairs: &'a [Pair],
        /// Required field after transporting this level.
        destination: &'a Field,
    },
}

/// A suspended extension. Finish the retained term first. Its result
/// fills both slots when the two input edges share one coefficient.
struct Frame<'a> {
    /// The extension being rebuilt, kept alive by the caller's root.
    source: &'a Value,
    /// Rule for finishing the extension, including any lift.
    rule: Transport<'a>,
    /// Positive target generator whose parent receives both terms.
    generator: &'a Arc<Extension>,
    /// Which term the next completed image supplies.
    next: Next<'a>,
}

/// Pending work after descending one level.
enum Next<'a> {
    /// Both edges name the same input.
    Shared,
    /// The retained term is being mapped. Visit the other edge next.
    Radical(
        /// Distinct coefficient of the generator.
        &'a Value,
    ),
    /// The radical term is being mapped. Combine it with the saved image.
    Finish(
        /// Retained coefficient in the target parent.
        Value,
    ),
}

impl<'a> Transport<'a> {
    /// Look up the positive generator with the same source handle.
    /// Scaling leaves it in place. Preserve the lookup direction of each
    /// map and reject a missing pair before touching either coefficient.
    fn generator(
        self,
        source: &'a Arc<Extension>,
    ) -> Result<&'a Arc<Extension>, UncertaintyReason> {
        let matches = |pair: &&Pair| Arc::ptr_eq(&pair.source, source);
        match self {
            Self::Scale(_) => return Ok(source),
            Self::Equivalent { pairs, .. } => pairs.iter().find(matches),
            Self::Axes(map) => map.extensions.iter().find(matches),
            Self::Foreign { map, .. } => map.extensions.iter().find(matches),
            Self::Join { pairs, .. } => pairs.iter().rev().find(matches),
        }
        .map(|pair| &pair.target)
        .ok_or(UncertaintyReason::Unsupported)
    }

    /// Both coefficients are in the immediate parent. Only maps that
    /// lift through additional generators need a new destination here.
    fn child(self, destination: &'a Field) -> Self {
        match self {
            Self::Foreign { map, .. } => Self::Foreign { map, destination },
            Self::Join { pairs, .. } => Self::Join { pairs, destination },
            other => other,
        }
    }

    /// Rebuild the four terms in their original order. A shared-base
    /// join must already have reached a common ancestor at this point.
    fn base(
        self,
        field: &Arc<Base>,
        expression: &TwoSquareRootExpression<DenseTensorPolynomial>,
    ) -> Result<Value, UncertaintyReason> {
        match self {
            Self::Scale(scale) => Value::from_base(field.clone(), expression.scale(scale)?),
            Self::Equivalent { base, .. } if recursive_quadratic_bases_equivalent(field, base) => {
                Value::from_base(
                    base.clone(),
                    expression
                        .checked_copy()
                        .ok_or(UncertaintyReason::StorageUnavailable)?,
                )
            }
            Self::Axes(map) if Arc::ptr_eq(field, &map.source_base) => {
                let embed = |p| mapped_coefficient(p, &map.target_base.sources, &map.axes);
                Value::from_base(
                    map.target_base.clone(),
                    TwoSquareRootExpression {
                        rational: embed(&expression.rational)?,
                        first: embed(&expression.first)?,
                        second: embed(&expression.second)?,
                        product: embed(&expression.product)?,
                    },
                )
            }
            Self::Foreign { map, destination } if Arc::ptr_eq(field, &map.source_base) => {
                map.base_expression(expression, destination)
            }
            _ => Err(UncertaintyReason::Unsupported),
        }
    }

    /// Avoid traversal storage for a base-only input. The caller of
    /// a join has already handled values in a shared ancestor.
    pub(super) fn apply(self, root: &'a Value) -> Result<Value, UncertaintyReason> {
        if let Data::Base {
            field, expression, ..
        } = root.data.as_ref()
        {
            check_arithmetic_work()?;
            return self.base(field, expression);
        }
        self.walk(root)
    }

    /// Map each distinct source node once. Every edge descends one
    /// source level, so a shared node always has the same rule and
    /// destination in this walk. Addresses identify live immutable
    /// owners only within the call. Independent inputs are never merged
    /// by the table, even if their scalar witnesses compare equal.
    ///
    /// A shared chain needs only pending frames. Start remembering
    /// images at the first fork whose two children can share descendants.
    /// Traversal storage is linear in visited nodes plus pending depth.
    /// A refused frame, table or value discards this call's temporary images.
    /// Generator searches, scalar arithmetic, lifts and destruction of
    /// owned towers have their own costs and stack requirements.
    fn walk(self, root: &'a Value) -> Result<Value, UncertaintyReason> {
        let mut pending = ExpressionStack::new();
        let mut images: Option<HashMap<*const Data, Value>> = None;
        let mut source = root;
        let mut rule = self;
        'visit: loop {
            check_arithmetic_work()?;
            let found = images
                .as_ref()
                .and_then(|table| table.get(&Arc::as_ptr(&source.data)));
            let mut fresh = found.is_none();
            let mut image = if let Some(found) = found {
                found.clone()
            } else if let Self::Join { destination, .. } = rule
                && destination.contains_field(&source.field())
            {
                destination.lift(source)?
            } else {
                match source.data.as_ref() {
                    Data::Base {
                        field, expression, ..
                    } => rule.base(field, expression)?,
                    Data::Extension {
                        field,
                        retained,
                        radical,
                        ..
                    } => {
                        let generator = rule.generator(field)?;
                        let next = if retained.shares_storage(radical) {
                            Next::Shared
                        } else {
                            if retained.extension_coefficients().is_some() {
                                images.get_or_insert_with(HashMap::new);
                            }
                            Next::Radical(radical)
                        };
                        pending.push(Frame {
                            source,
                            rule,
                            generator,
                            next,
                        })?;
                        source = retained;
                        rule = rule.child(&generator.parent);
                        continue;
                    }
                }
            };
            loop {
                let Some(mut frame) = pending.pop() else {
                    check_arithmetic_work()?;
                    return Ok(image);
                };
                if fresh && let Some(table) = &mut images {
                    table.try_reserve(1)?;
                    table.insert(Arc::as_ptr(&source.data), image.clone());
                }
                let retained = match frame.next {
                    Next::Shared => image.clone(),
                    Next::Radical(radical) => {
                        frame.next = Next::Finish(image);
                        source = radical;
                        rule = frame.rule.child(&frame.generator.parent);
                        pending.push(frame)?;
                        continue 'visit;
                    }
                    Next::Finish(first) => first,
                };
                source = frame.source;
                rule = frame.rule;
                fresh = true;
                image = Value::from_extension(frame.generator.clone(), retained, image)?;
                if let Self::Foreign { destination, .. } | Self::Join { destination, .. } = rule {
                    image = destination.lift(&image)?;
                }
            }
        }
    }
}

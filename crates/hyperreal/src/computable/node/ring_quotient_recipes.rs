/// Exact keys for a bounded arithmetic subset of the immutable recipe graph.
/// Children name previously indexed recipes in the same borrowed graph. Equal
/// keys prove equal definitions by induction, including the same inverse
/// obligations. Hash collisions alone never identify two nodes. The keys
/// contain no signs, samples, or allocation identities from other queries.
#[derive(PartialEq, Eq, Hash)]
enum QuotientRecipe<'a> {
    /// Dedicated unit leaf, distinct from other encodings of one.
    One,
    /// Signed integer within the recognition bit limit.
    Integer(
        /// Original exact integer, borrowed for the indexing pass.
        &'a BigInt,
    ),
    /// Exact ratio with separately compared canonical components.
    Ratio {
        /// Sign of the ratio, including zero.
        sign: Sign,
        /// Unsigned magnitude of the reduced numerator.
        numerator: &'a BigUint,
        /// Positive reduced denominator.
        denominator: &'a BigUint,
    },
    /// Named constant identified by its fieldless variant.
    Constant(
        /// Exact constant tag, independent of cache contents.
        std::mem::Discriminant<SharedConstant>,
    ),
    /// One of the supported single-operand operations.
    Unary {
        /// Distinguishes inversion, negation, scaling, squaring and the two root tags.
        operation: std::mem::Discriminant<Approximation>,
        /// Signed binary shift or unsigned root degree widened exactly, zero for other tags.
        parameter: i64,
        /// Representative of the operand's entire recipe.
        operand: *const Node,
    },
    /// Addition or multiplication in stored order, without reassociation.
    Binary {
        /// Operation applied to the ordered operands.
        operation: std::mem::Discriminant<Approximation>,
        /// Representative of the first operand.
        left: *const Node,
        /// Representative of the second operand.
        right: *const Node,
    },
}

/// Index repeated arithmetic recipes without changing the graph or its facts.
impl<'a> RingRecognition<'a> {
    /// Use the first equal recipe's live address during indexed recovery
    /// and the original address otherwise. This key selects completed
    /// projections and scan visits only. It never substitutes a different
    /// occurrence's retained sign when checking an inverse operand.
    fn quotient_identity(&self, value: &Computable) -> *const Node {
        let address = Arc::as_ptr(&value.internal);
        self.recipe_representatives
            .and_then(|index| index.get(&address))
            .copied()
            .unwrap_or(address)
    }

    /// Build an optional postorder index for the duration of a single
    /// recognition attempt. The caller keeps the authoritative root alive.
    /// Each entry visit (even to a shared child) pays one work charge and
    /// polls cancellation. That charge covers scheduling and completing
    /// one key, including at most two child lookups for admitted recipes.
    /// Depth limits the active walk. No more than MAX_NODES distinct keys
    /// are admitted and the address table is bounded by the work charges.
    ///
    /// Decline on unsupported recipes, limits, cancellation or no duplicates.
    /// Only a complete index may be used. The pass proves no domains and
    /// publishes no projection. Rational access can populate reduction caches.
    fn repeated_recipes(
        &mut self,
        root: &'a Computable,
    ) -> Option<std::collections::HashMap<*const Node, *const Node>> {
        use std::collections::{HashMap, hash_map::Entry};
        use std::mem::discriminant;

        let mut representatives = HashMap::new();
        let mut recipes = HashMap::new();
        let mut pending = vec![(root, Self::MAX_DEPTH, false)];
        while let Some((value, depth, expanded)) = pending.pop() {
            let address = Arc::as_ptr(&value.internal);
            let recipe = &value.internal.approximation;
            if !expanded {
                self.charge()?;
                if depth == 0 {
                    return None;
                }
                if representatives.contains_key(&address) {
                    continue;
                }
                pending.push((value, depth, true));
                recipe.for_each_operand(|child| pending.push((child, depth - 1, false)));
                continue;
            }
            let child = |operand: &Computable| representatives[&Arc::as_ptr(&operand.internal)];
            let operation = discriminant(recipe);
            let unary = |operand, parameter| QuotientRecipe::Unary {
                operation,
                parameter,
                operand: child(operand),
            };
            let key = match recipe {
                Approximation::One => QuotientRecipe::One,
                Approximation::Int(i) if i.bits() <= Self::MAX_COEFFICIENT_BITS => {
                    QuotientRecipe::Integer(i)
                }
                Approximation::Ratio(r) if Self::coefficient_fits(r) => QuotientRecipe::Ratio {
                    sign: r.sign(),
                    numerator: r.numerator(),
                    denominator: r.denominator(),
                },
                Approximation::Constant(k) => QuotientRecipe::Constant(discriminant(k)),
                Approximation::Negate(x)
                | Approximation::Square(x)
                | Approximation::Inverse(x)
                | Approximation::Sqrt(x) => unary(x, 0),
                Approximation::NthRoot(x, degree) => unary(x, i64::from(*degree)),
                Approximation::Offset(x, shift) => unary(x, i64::from(*shift)),
                Approximation::Add(a, b) | Approximation::Multiply(a, b) => {
                    QuotientRecipe::Binary {
                        operation,
                        left: child(a),
                        right: child(b),
                    }
                }
                _ => return None,
            };
            let full = recipes.len() == Self::MAX_NODES;
            let representative = match recipes.entry(key) {
                Entry::Occupied(entry) => *entry.get(),
                Entry::Vacant(_) if full => return None,
                Entry::Vacant(entry) => *entry.insert(address),
            };
            representatives.insert(address, representative);
        }
        (recipes.len() < representatives.len()).then_some(representatives)
    }
}

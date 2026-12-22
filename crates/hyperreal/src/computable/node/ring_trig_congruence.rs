/// Reuse sine/cosine identities through exact argument quotients within one query.
/// Equality is proved algebraically, never inferred from sampled closeness. This
/// stage shares the quotient authority and preserves the original expression.
impl<'a> RingRecognition<'a> {
    /// Find a previously admitted angle by its strictly increasing atom ID.
    /// The caller charges the enclosing atom lookup. Specialized rational
    /// coordinates have no entry during expansion.
    fn trig_argument(&self, id: u8) -> Option<&RingQuotient> {
        let arguments = self.trig_arguments.as_ref()?;
        let index = arguments
            .binary_search_by_key(&id, |(atom, _)| *atom)
            .ok()?;
        Some(&arguments[index].1)
    }

    /// Represent a sine/cosine using an admitted argument quotient and local exact proofs.
    /// Require positive depth and value's matching PrescaledSin/PrescaledCos argument.
    /// First scan successful rational function projections by structural recipe equality,
    /// charging before each lookup; a hit reuses prior argument admission. Otherwise
    /// expand the argument, including encountered inverse guards, before optional
    /// rational trig projection when the additional-relation strategy is enabled.
    /// A successful projection marks additional relation use and may enter the bounded
    /// positive cache; a failed optional projection can spend work before falling through.
    ///
    /// For remaining atoms, compare only the same function kind, in atom order, by
    /// comparing normalized polynomials directly when no denominator or
    /// additional relation is involved. Otherwise subtract the stored
    /// argument quotient and try to prove zero. A match sets
    /// trig_congruence_used and reuses that ID. Different functions or merely nearby
    /// arguments are not merged. Otherwise append an atom and argument record, then
    /// optionally register a unit-circle pair. At capacity the ordinary
    /// congruence attempt may still reuse a proved signed coordinate.
    /// Positive-cache capacity does not reject an uncached rational success.
    ///
    /// The strategy requires a complete compatible trig_arguments table for existing
    /// trig atoms; a missing record declines immediately. Failure may leave atoms,
    /// arguments, proofs or flags changed locally. This method does not validate every
    /// opaque dependency or the prescaled numerical kernel's range. No numerical
    /// refinement or root fact publication occurs; None also covers depth/work/stop
    /// limits and unproved domains, and supplies no inequality certificate.
    fn trig_atom(
        &mut self,
        value: &'a Computable,
        argument: &'a Computable,
        depth: usize,
    ) -> Option<RingPolynomial> {
        if depth == 0 {
            return None;
        }
        // Only the later relation attempt populates this positive cache.
        // A structurally identical function has the already admitted argument
        // and domain; cold serialization need not preserve pointer sharing.
        for index in 0..self.rational_trig_values.len() {
            self.charge()?;
            let (known, rational) = &self.rational_trig_values[index];
            if Computable::internal_structural_eq(known, value) {
                return Self::constant(rational.clone());
            }
        }
        // Admit the argument before matching its function value. In particular,
        // an invalid or unproved inverse cannot disappear through congruence.
        let argument = self.expand_quotient(argument, depth)?;
        if self.rational_squares.is_some()
            && let Some(rational) = self.rational_trig_projection(value, &argument)
        {
            self.additional_relation_used = true;
            if self.rational_trig_values.len() < Self::MAX_ATOMS {
                self.charge()?;
                self.rational_trig_values.push((value, rational.clone()));
            }
            return Self::constant(rational);
        }
        for index in 0..self.atoms.len() {
            self.charge()?;
            if !matches!(
                (
                    &value.internal.approximation,
                    &self.atoms[index].internal.approximation
                ),
                (
                    Approximation::PrescaledSin(_),
                    Approximation::PrescaledSin(_)
                ) | (
                    Approximation::PrescaledCos(_),
                    Approximation::PrescaledCos(_)
                )
            ) {
                continue;
            }
            let previous = self.trig_argument(index as u8)?.clone();
            let matches = if self.rational_squares.is_none()
                && argument.denominator.is_none()
                && previous.denominator.is_none()
            {
                // Subtraction can exceed the coefficient cap even when
                // the two arguments are exact negatives. Keep both for
                // the later signed projection in that case.
                self.same_polynomial(&argument.numerator, &previous.numerator)?
            } else {
                let opposite = self.quotient_scale(previous, Rational::from(-1))?;
                let difference = self.quotient_add(argument.clone(), opposite)?;
                self.project_quotient(&difference)
                    .is_some_and(|r| r.is_zero())
            };
            if matches {
                self.trig_congruence_used = true;
                return Some(RingPolynomial {
                    terms: vec![(vec![index as u8], Rational::one())],
                });
            }
        }
        if self.atoms.len() == Self::MAX_ATOMS {
            return self.reuse_full_trig_atom(value, Some(&argument));
        }
        let index = self.atoms.len() as u8;
        self.atoms.push(std::borrow::Cow::Borrowed(value));
        self.trig_arguments.as_mut()?.push((index, argument));
        if self.rational_squares.is_some() {
            self.register_unit_circle_pair(index)?;
        }
        Some(RingPolynomial {
            terms: vec![(vec![index], Rational::one())],
        })
    }

    /// Read a sine or cosine of a single formal term. Rational angles
    /// use the empty monomial. An explicit denominator or a lone π term
    /// requires the general quarter-turn proof. The argument, if present,
    /// must already have passed domain and coefficient admission.
    fn trig_term<'b>(
        &self,
        value: &'b Computable,
        argument: Option<&'b RingQuotient>,
    ) -> Option<(bool, &'b [u8], &'b Rational)> {
        if let Some((sine, angle)) = Self::rational_trig_coordinate(value) {
            // A supplied constant quotient already passed admission.
            return (argument.is_some() || Self::coefficient_fits(angle)).then_some((
                sine,
                &[],
                angle,
            ));
        }
        let argument = argument?;
        let [(term, coefficient)] = argument.numerator.terms.as_slice() else {
            return None;
        };
        if argument.denominator.is_some() || self.pi_multiple(&argument.numerator).is_some() {
            return None;
        }
        let sine = matches!(value.internal.approximation, Approximation::PrescaledSin(_));
        Some((sine, term, coefficient))
    }

    /// Match a zero-turn identity by formal monomial and coefficient
    /// magnitude. No independence of the atoms is required. A mismatch
    /// leaves value equality open. The caller charges the comparison.
    fn trig_term_scale(
        (sine, x, a): (bool, &[u8], &Rational),
        (other, y, b): (bool, &[u8], &Rational),
    ) -> Option<Rational> {
        if sine != other || x != y || !a.compare_magnitude(b).is_eq() {
            return None;
        }
        Some(if sine && a.sign() != b.sign() {
            Rational::from(-1)
        } else {
            Rational::one()
        })
    }

    /// Before declining a new coordinate at the atom limit, look for a
    /// signed copy among the existing atoms. Only the ordinary congruence
    /// strategy enables this recovery. Keep its remaining work and the
    /// original IDs. Never insert an out-of-range ID or assume that a
    /// new, unrelated coordinate is equal to a stored one.
    fn reuse_full_trig_atom(
        &mut self,
        value: &Computable,
        argument: Option<&RingQuotient>,
    ) -> Option<RingPolynomial> {
        if self.rational_squares.is_some() || self.trig_arguments.is_none() {
            return None;
        }
        let term = self.trig_term(value, argument)?;
        for index in 0..self.atoms.len() {
            self.charge()?;
            let id = index as u8;
            let previous = self.trig_argument(id);
            if let Some(candidate) = self.trig_term(&self.atoms[index], previous)
                && let Some(scale) = Self::trig_term_scale(term, candidate)
            {
                self.trig_congruence_used = true;
                return Some(RingPolynomial {
                    terms: vec![(vec![id], scale)],
                });
            }
        }
        None
    }

    /// Try to prove that one admitted sine or cosine equals ± another.
    /// A difference or sum equal to kπ/2 for integer k specifies a rotation
    /// or a reflected rotation. Exact division is required for explicit
    /// denominators. A mismatch, an unsupported angle or spent work
    /// all decline without providing evidence of inequality.
    fn quarter_turn_scale(
        &mut self,
        &(id, ref angle): &(u8, RingQuotient),
        &(previous, ref base): &(u8, RingQuotient),
    ) -> Option<Rational> {
        if let (Some(a), Some(b)) = (
            self.trig_term(&self.atoms[usize::from(id)], Some(angle)),
            self.trig_term(&self.atoms[usize::from(previous)], Some(base)),
        ) {
            // With no π term, only formal cancellation can leave a pure
            // quarter turn. Compare without doubling a boundary coefficient.
            return Self::trig_term_scale(a, b);
        }
        let is_sine = |id: u8| {
            matches!(
                self.atoms[usize::from(id)].internal.approximation,
                Approximation::PrescaledSin(_)
            ) || matches!(
                Self::rational_trig_coordinate(&self.atoms[usize::from(id)]),
                Some((true, _))
            )
        };
        let sine = is_sine(id);
        let exchanged = sine != is_sine(previous);
        for reflected in [false, true] {
            self.charge()?;
            let offset = if reflected {
                base.clone()
            } else {
                self.quotient_scale(base.clone(), Rational::from(-1))?
            };
            let delta = self.quotient_add(angle.clone(), offset)?;
            let polynomial = match delta.denominator {
                None => delta.numerator,
                Some(d) => {
                    let Some(p) = self.divide_exact_polynomial(&delta.numerator, &d) else {
                        continue;
                    };
                    p
                }
            };
            self.charge()?;
            // Zero has no π monomial. In particular, opposite residuals
            // use cos(−x) = cos(x) and sin(−x) = −sin(x).
            let q = if polynomial.terms.is_empty() {
                Rational::zero()
            } else if let Some(q) = self.pi_multiple(&polynomial) {
                q
            } else {
                continue;
            };
            self.charge()?;
            let Some((swap, sin_sign, cos_sign)) = quarter_turn_signs(&q, reflected) else {
                continue;
            };
            if swap == exchanged {
                let sign = if sine { sin_sign } else { cos_sign };
                return Some(if sign == Sign::Plus {
                    Rational::one()
                } else {
                    Rational::from(-1)
                });
            }
        }
        None
    }

    /// Return the coordinate kind (true for sine) and its rational angle
    /// in radians. Complement kernels store r, so cos(π/2 − r) belongs
    /// with sin(r) and sin(π/2 − r) with cos(r). Any outer sign remains
    /// in the polynomial. The caller checks coefficient size before use.
    fn rational_trig_coordinate(value: &Computable) -> Option<(bool, &Rational)> {
        match &value.internal.approximation {
            Approximation::PrescaledSinRational(r)
            | Approximation::SinLargeRational(r)
            | Approximation::PrescaledCosHalfPiMinusRational(r) => Some((true, r)),
            Approximation::PrescaledCosRational(r)
            | Approximation::CosLargeRational(r)
            | Approximation::PrescaledSinHalfPiMinusRational(r) => Some((false, r)),
            _ => None,
        }
    }

    /// After direct projection declines, try signed quarter turns between
    /// admitted argument quotients. Only after that attempt declines, spend
    /// remaining work on pairs involving specialized rational leaves. Include
    /// mixed pairs because a reflected angle can use a different kernel.
    ///
    /// Keep IDs in ascending order. Each replacement names an earlier atom,
    /// so both quotient sides can be reduced under the original divisor
    /// guards. Neither pass changes the stored recipes. Discard local state
    /// on refusal, including any partial matches.
    fn project_quarter_turns(&mut self, mut value: RingQuotient) -> Option<Rational> {
        let mut arguments = self.trig_arguments.take()?;
        // Expansion is complete. All original denominator guards still apply.
        self.quotients = Default::default();
        for include_rationals in [false, true] {
            if include_rationals {
                let original = arguments.len();
                for index in 0..self.atoms.len() {
                    self.charge()?;
                    let id = index as u8;
                    if let Some((_, angle)) = Self::rational_trig_coordinate(&self.atoms[index])
                        && Self::coefficient_fits(angle)
                    {
                        let constant = Self::constant(angle.clone())?;
                        arguments.push((id, RingQuotient::polynomial(constant)));
                    }
                }
                if arguments.len() == original {
                    return None;
                }
                // At most MAX_ATOMS entries, one per admitted coordinate.
                arguments.sort_unstable_by_key(|(id, _)| *id);
            }
            for (i, current) in arguments.iter().enumerate().skip(1) {
                for previous in &arguments[..i] {
                    self.charge()?;
                    if include_rationals
                        && Self::rational_trig_coordinate(&self.atoms[usize::from(current.0)])
                            .is_none()
                        && Self::rational_trig_coordinate(&self.atoms[usize::from(previous.0)])
                            .is_none()
                    {
                        continue;
                    }
                    let Some(scale) = self.quarter_turn_scale(current, previous) else {
                        continue;
                    };
                    self.relations.resize(self.atoms.len(), None);
                    self.relations[usize::from(current.0)] = Some(NativeRingRelation {
                        power: 1,
                        value: RingQuotient::polynomial(RingPolynomial {
                            terms: vec![(vec![previous.0], scale)],
                        }),
                        root_sign: None,
                    });
                    self.trig_congruence_used = true;
                    break;
                }
            }
            if !self.relations.is_empty() {
                value = self.reduce_native_relations(value)?;
                if let Some(result) = self.project_quotient(&value) {
                    return Some(result);
                }
                self.relations.clear();
            }
        }
        None
    }
}

/// Run the specialized congruence attempt and publish only a completed exact proof.
impl Computable {
    /// Try a rational quotient proof using equal arguments or signed quarter turns.
    /// Start a fresh ordinary-limit attempt with shared sqrt(2)/sqrt(3) squares and
    /// trig argument admission enabled, but without additional rational-root/trig-value
    /// or unit-circle relations. Require a completed rational projection and a set
    /// trig_congruence_used flag; structural quotient reuse alone need not set it.
    /// Defined native operands and compatible inherited facts remain preconditions.
    ///
    /// After a final stop check, publish only the exact root sign and the
    /// trig-congruence-quotient dispatch event, not a numerical sample or rational tower.
    /// None combines unsupported recognition, unproved domains, exhausted limits and
    /// cancellation. Local state is discarded and a fresh query can retry. The separate
    /// node/work/degree/coefficient caps do not establish total-time or heap bounds.
    pub(crate) fn bounded_trig_congruence_rational(&self) -> Option<Rational> {
        let mut recognition = RingRecognition::new(self);
        recognition.root_squares = true;
        recognition.trig_arguments = Some(Vec::new());
        let quotient = recognition.expand_quotient(self, RingRecognition::MAX_DEPTH)?;
        let rational = recognition
            .project_quotient(&quotient)
            .or_else(|| recognition.project_quarter_turns(quotient))?;
        if should_stop(&self.signal) || !recognition.trig_congruence_used {
            return None;
        }
        self.internal
            .facts
            .replace_exact_sign(ExactSignCache::Valid(rational.sign()));
        crate::trace_dispatch!("computable", "normal_form", "trig-congruence-quotient");
        Some(rational)
    }
}

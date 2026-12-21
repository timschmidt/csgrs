/// Admit the real parameter domain before complete or unwrapped Legendre construction.
impl Real {
    /// Complete elliptic integral of the first kind, `K(m) = F(pi/2|m)`.
    ///
    /// The argument is the **parameter** (squared modulus), and must satisfy
    /// `m < 1`. Negative parameters are supported. Domain errors return
    /// [`Problem::NotANumber`]; an unresolved domain proof returns
    /// [`Problem::Exhausted`]. The result is an exact, refinable native value.
    /// The parameter's [stop flag](Self::abort) follows the result through
    /// the circular identity and the Carlson construction.
    pub fn elliptic_k(parameter: &Self) -> Result<Self, Problem> {
        Self::elliptic_complete(parameter, false)
    }

    /// Complete elliptic integral of the second kind, `E(pi/2|m)`.
    ///
    /// Uses the same parameter domain `m < 1` as [`Self::elliptic_k`]. The
    /// finite endpoint `m = 1` is outside this API's domain. A positive Carlson
    /// combination avoids cancellation near that endpoint. Refinement uses
    /// the parameter's stop flag as in [`Self::elliptic_k`].
    pub fn elliptic_e_complete(parameter: &Self) -> Result<Self, Problem> {
        Self::elliptic_complete(parameter, true)
    }

    /// Incomplete elliptic integral `F(self|m)`, with amplitude in radians.
    ///
    /// Represents the integral from zero to `self` of
    /// `1/sqrt(cos(t)^2 + (1-m)*sin(t)^2)`. Every real amplitude is admitted;
    /// it is **not wrapped**. The parameter domain and errors are those of
    /// [`Self::elliptic_k`]. Period reduction is certified during refinement,
    /// without a floor decision at seams or a floating-point intermediate.
    /// Existing scalar precision and cancellation contracts apply; this adds
    /// no total-work, heap-byte or wall-time bound. The amplitude's stop flag
    /// takes precedence over the parameter's, including at exact endpoints.
    /// Flags are local to the live handles. A rational point enclosure needs
    /// no refinement and remains readable during a stop request.
    pub fn elliptic_f(self, parameter: &Self) -> Result<Self, Problem> {
        self.elliptic_incomplete(parameter, false)
    }

    /// Incomplete elliptic integral `E(self|m)`, with amplitude in radians.
    ///
    /// Represents the integral from zero to `self` of
    /// `sqrt(cos(t)^2 + (1-m)*sin(t)^2)`. The unwrapped amplitude, parameter
    /// domain, error and resource contracts of [`Self::elliptic_f`] apply.
    pub fn elliptic_e(self, parameter: &Self) -> Result<Self, Problem> {
        self.elliptic_incomplete(parameter, true)
    }

    /// Choose the argument's stop flag first, as in the native Legendre nodes.
    /// A rational subtraction can drop the parameter's flag before log(1-m).
    /// Keep it on this handle when the argument supplies no controller, even
    /// when the operation reduces to the identity. Never mutate another clone.
    fn with_parameter_signal(self, parameter: &Self) -> Self {
        if self.abort_signal().is_some() {
            self
        } else {
            self.with_result_signal(parameter.abort_signal().cloned())
        }
    }

    /// Share complete-integral admission and the circular identity for F/E.
    /// Validate log(1-m) before recognizing m=0 and returning pi/2. Otherwise pass
    /// that logarithm to the exact native complete constructor, selecting E when
    /// second is true. Invalid or unresolved logarithm domains propagate as typed
    /// problems; negative m remains valid and m=1 is excluded for both kinds.
    fn elliptic_complete(parameter: &Self, second: bool) -> Result<Self, Problem> {
        let log_complement = (Self::one() - parameter).ln()?;
        let result = if parameter.definitely_zero() {
            (Self::pi() / Self::from(2))?
        } else {
            Self::irrational_from_computable(Computable::elliptic_legendre_complete(
                log_complement.fold(),
                second,
            ))
        };
        Ok(result.with_result_signal(parameter.abort_signal().cloned()))
    }

    /// Share unwrapped F/E construction while validating the parameter before identity shortcuts.
    /// Compute log(1-m) first; only then may an exact zero amplitude or circular
    /// parameter return this value unchanged. No amplitude sign/domain proof is
    /// required. Otherwise retain the folded amplitude and log complement and recover
    /// recognized public carriers through elliptic_result, including exact inverse
    /// relations. Child validity and existing precision/resource contracts still apply.
    fn elliptic_incomplete(self, parameter: &Self, second: bool) -> Result<Self, Problem> {
        // Domain validation precedes both identity shortcuts. The logarithm
        // encodes a positive complement when the retained child is finite and valid.
        let log_complement = (Self::one() - parameter).ln()?;
        if self.definitely_zero() || parameter.definitely_zero() {
            return Ok(self.with_parameter_signal(parameter));
        }
        Ok(Self::elliptic_result(
            self.with_parameter_signal(parameter)
                .fold()
                .elliptic_legendre(log_complement.fold(), second),
        ))
    }
}

/// Admit real Jacobi parameters and share exact amplitudes across components and epsilon.
impl Real {
    /// Jacobi's epsilon `epsilon(u|m) = E(am(u|m)|m)` for real `u` and `m < 1`.
    ///
    /// `self` is a Jacobi argument, not the amplitude accepted by
    /// [`Self::elliptic_e`]. The continuous unwrapped composition preserves
    /// real quasi-periods and its defining inverse relation. Negative
    /// parameters are supported, and `epsilon(u|0)=u`.
    ///
    /// Parameter validation, errors, refinement and cancellation follow
    /// [`Self::jacobi_amplitude`]. The exact native composition introduces
    /// no new serialized node, total-work limit or retained-heap bound.
    /// Exact quarter periods keep the same stop flag as the shared
    /// [`Self::jacobi_sncndn_epsilon`] evaluation.
    pub fn jacobi_epsilon(self, parameter: &Self) -> Result<Self, Problem> {
        self.jacobi_amplitude(parameter)?.elliptic_e(parameter)
    }

    /// Jacobi's `(sn(u|m), cn(u|m), dn(u|m))`, sharing the exact amplitude.
    ///
    /// `self` is any real `u`; `parameter` is the squared modulus `m < 1`,
    /// including negative values. The amplitude is continuous and unwrapped;
    /// `dn` takes the positive branch. Matching outputs retain their unit
    /// and elliptic square-sum relations for subsequent scalar operations.
    /// Invalid parameters return [`Problem::NotANumber`], and an unresolved
    /// domain proof returns [`Problem::Exhausted`]. Existing scalar precision
    /// and cancellation contracts apply; no work or heap-byte bound is added.
    /// Parameter validation precedes the zero shortcut. All components
    /// keep the argument's stop flag or, if absent, the parameter's. Exact
    /// rational values can still supply point intervals without refinement.
    pub fn jacobi_sncndn(self, parameter: &Self) -> Result<(Self, Self, Self), Problem> {
        let complement = Self::one() - parameter;
        let log_complement = complement.clone().ln()?.fold();
        let argument = self.with_parameter_signal(parameter);
        if argument.definitely_zero() {
            return Ok(Self::jacobi_origin(&argument));
        }
        let amplitude = if parameter.definitely_zero() {
            argument.fold()
        } else {
            argument
                .fold()
                .inverse_elliptic_legendre(log_complement.clone(), false)
        };
        Self::jacobi_components(amplitude, complement, log_complement)
    }

    /// Jacobi's `(sn(u|m), cn(u|m), dn(u|m), epsilon(u|m))`, sharing
    /// the same continuous amplitude and parameter expressions.
    ///
    /// The mathematical input and failure domains are those of
    /// [`Self::jacobi_sncndn`] and [`Self::jacobi_epsilon`]. Each component
    /// has the same exact definition as a separate call. Sharing avoids
    /// constructing and refining a second inverse for epsilon; it does not
    /// add a total-work or retained-heap bound. Parameter validation precedes
    /// zero shortcuts. Epsilon keeps the input value at u=0 or m=0.
    /// All four components follow [`Self::jacobi_sncndn`] for cancellation,
    /// including after exact quarter-period reduction.
    pub fn jacobi_sncndn_epsilon(
        self,
        parameter: &Self,
    ) -> Result<(Self, Self, Self, Self), Problem> {
        let complement = Self::one() - parameter;
        let log_complement = complement.clone().ln()?.fold();
        let argument = self.with_parameter_signal(parameter);
        if argument.definitely_zero() {
            let (sn, cn, dn) = Self::jacobi_origin(&argument);
            return Ok((sn, cn, dn, argument));
        }
        let zero_parameter = parameter.definitely_zero();
        let amplitude = if zero_parameter {
            argument.clone().fold()
        } else {
            argument
                .clone()
                .fold()
                .inverse_elliptic_legendre(log_complement.clone(), false)
        };
        let epsilon = if zero_parameter {
            argument
        } else {
            Self::elliptic_result(
                amplitude
                    .clone()
                    .elliptic_legendre(log_complement.clone(), true),
            )
        };
        let (sn, cn, dn) = Self::jacobi_components(amplitude, complement, log_complement)?;
        Ok((sn, cn, dn, epsilon))
    }

    /// Return the exact origin triplet after parameter validation and
    /// zero recognition. Each new constant keeps the selected controller.
    fn jacobi_origin(argument: &Self) -> (Self, Self, Self) {
        let signal = argument.abort_signal();
        (
            Self::zero().with_result_signal(signal.cloned()),
            Self::one().with_result_signal(signal.cloned()),
            Self::one().with_result_signal(signal.cloned()),
        )
    }

    /// Recover quarter-period carriers or construct three components sharing an admitted amplitude.
    /// Require complement=1-m>0 and log_complement=ln(complement) from the same
    /// validated parameter. A structurally recognized integer multiple of pi/2
    /// uses exact public sine/cosine; dn is one at even quarters and the positive
    /// square root of the complement at odd quarters. Square-root failures propagate.
    /// Otherwise construct sn/cn/dn tags in that order over shared child nodes and
    /// pass each through exact carrier recovery. No numerical angle fitting or
    /// new domain proof is performed. The elementary endpoint functions may
    /// construct new constants, so restore the amplitude's flag on each output.
    fn jacobi_components(
        amplitude: Computable,
        complement: Self,
        log_complement: Computable,
    ) -> Result<(Self, Self, Self), Problem> {
        if amplitude
            .pi_rational_multiple()
            .is_some_and(|scale| (scale * Rational::from(2)).is_integer())
        {
            let angle = Self::elliptic_result(amplitude);
            let signal = angle.abort_signal().cloned();
            let sn = angle.clone().sin();
            let cn = angle.cos();
            let dn = if sn.definitely_zero() {
                Self::one()
            } else {
                complement.sqrt()?
            };
            return Ok((
                sn.with_result_signal(signal.clone()),
                cn.with_result_signal(signal.clone()),
                dn.with_result_signal(signal),
            ));
        }
        let [sn, cn, dn] = std::array::from_fn(|kind| {
            Self::elliptic_result(
                amplitude
                    .clone()
                    .jacobi_component(log_complement.clone(), kind),
            )
        });
        Ok((sn, cn, dn))
    }
}

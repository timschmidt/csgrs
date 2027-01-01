/// Exact integer multiplication candidate using modular transforms and CRT.
///
/// Split nonnegative magnitudes into little-endian base-2^15 digits. Zero-padded
/// radix-two transforms compute their convolution under two primes; Chinese
/// remainder reconstruction is unique because every integer coefficient is below
/// the product of those primes. Base-2^15 carry propagation then materializes the
/// exact BigUint product. No floating-point FFT or approximate reconstruction is
/// used, and no GMP representation is introduced.
///
/// This family is invoked directly by benchmarks/tests, not by the production
/// Toom/backend selector. Transform admission uses operand bit lengths
/// before digit conversion. The common limit is 2^23 entries. This bounds
/// convolution length only. There is no total work or memory budget and
/// no cancellation.
impl Rational {
    /// Bits per convolution digit: 15, giving base 32768.
    ///
    /// This keeps coefficient growth below the two-prime CRT range at admitted
    /// transform lengths and allows packing through a u64 accumulator.
    const NTT_DIGIT_BITS: u32 = 15;
    /// Low-15-bit mask used for digit extraction and carry reduction modulo 32768.
    const NTT_DIGIT_MASK: u64 = (1_u64 << Self::NTT_DIGIT_BITS) - 1;
    /// Two (prime modulus, primitive root) pairs for exact radix-two transforms.
    ///
    /// 2013265921=15*2^27+1 has root 31; 998244353=119*2^23+1 has root 3.
    /// Their common power-of-two transform capacity is 2^23. Reduced residue products
    /// fit u64, while CRT reconstruction uses u128. The modulus product is
    /// 2009731336725594113; primality/root order are assumptions of the transform,
    /// not checked during each multiplication.
    const NTT_MODULI: [(u64, u64); 2] = [(2_013_265_921, 31), (998_244_353, 3)];

    /// Return the padded transform length or zero for a zero product.
    ///
    /// A nonzero b-bit operand uses ceil(b/15) digits. The sum of two
    /// such counts fits u64 even at the largest bit lengths. Reject more
    /// than 2^23 coefficients before rounding up or allocating. At most
    /// 2^22 terms contribute to any coefficient, so even the largest
    /// coefficient fits strictly below the product of the two primes.
    fn ntt_length(left_bits: u64, right_bits: u64) -> Result<usize, Problem> {
        const {
            let max_coefficient = (1_u128 << 22) * (Self::NTT_DIGIT_MASK as u128).pow(2);
            let modulus_product = Self::NTT_MODULI[0].0 as u128 * Self::NTT_MODULI[1].0 as u128;
            assert!(max_coefficient < modulus_product);
        }
        if left_bits == 0 || right_bits == 0 {
            return Ok(0);
        }
        let width = u64::from(Self::NTT_DIGIT_BITS);
        let count = left_bits.div_ceil(width) + right_bits.div_ceil(width) - 1;
        if count > 1 << 23 {
            return Err(Problem::Exhausted);
        }
        usize::try_from(count.next_power_of_two()).map_err(|_| Problem::Exhausted)
    }

    /// Compute a modular power by binary square-and-multiply using u64 products.
    ///
    /// Callers supply a positive prime modulus and reduced values small enough that
    /// products fit u64. The initial value is not reduced or validated. Exponent zero
    /// returns the literal 1 without applying the modulus; with a positive exponent,
    /// modulus zero panics and oversized values can overflow before reduction. The
    /// NTT constants keep all consumed products in range. No primality test is made.
    fn ntt_mod_pow(mut value: u64, mut exponent: u64, modulus: u64) -> u64 {
        let mut result = 1_u64;
        while exponent != 0 {
            if exponent & 1 == 1 {
                result = result * value % modulus;
            }
            value = value * value % modulus;
            exponent >>= 1;
        }
        result
    }

    /// Replace residues in place with a radix-two transform or its normalized inverse.
    ///
    /// For a nonempty slice, require power-of-two length dividing modulus-1, a prime
    /// modulus, a primitive root, and entries reduced below the modulus. Residue
    /// products/sums must fit u64. Bit reversal precedes iterative butterfly stages;
    /// the forward transform uses positive root powers. The inverse uses reciprocal
    /// stage roots and multiplies by length^(modulus-2) modulo the prime.
    ///
    /// These preconditions are not validated. Bad lengths/roots can yield incorrect
    /// results, and arbitrary inputs can panic or overflow; an empty slice is a no-op
    /// under the valid modulus assumptions, not a validated transform. Supplied NTT
    /// primes and caller lengths <=2^23 satisfy the intended arithmetic/width bounds.
    /// No allocation occurs here, but work is O(n log n) without cancellation.
    fn ntt_transform(values: &mut [u64], inverse: bool, modulus: u64, primitive_root: u64) {
        let mut target = 0_usize;
        for index in 1..values.len() {
            let mut bit = values.len() >> 1;
            while target & bit != 0 {
                target ^= bit;
                bit >>= 1;
            }
            target ^= bit;
            if index < target {
                values.swap(index, target);
            }
        }

        let mut width = 2_usize;
        while width <= values.len() {
            let mut root = Self::ntt_mod_pow(
                primitive_root,
                (modulus - 1) / u64::try_from(width).expect("NTT width fits u64"),
                modulus,
            );
            if inverse {
                root = Self::ntt_mod_pow(root, modulus - 2, modulus);
            }
            for chunk in values.chunks_exact_mut(width) {
                let mut factor = 1_u64;
                for index in 0..width / 2 {
                    let even = chunk[index];
                    let odd = chunk[index + width / 2] * factor % modulus;
                    chunk[index] = if even + odd >= modulus {
                        even + odd - modulus
                    } else {
                        even + odd
                    };
                    chunk[index + width / 2] = if even >= odd {
                        even - odd
                    } else {
                        even + modulus - odd
                    };
                    factor = factor * root % modulus;
                }
            }
            width <<= 1;
        }

        if inverse {
            let inverse_length = Self::ntt_mod_pow(
                u64::try_from(values.len()).expect("NTT length fits u64"),
                modulus - 2,
                modulus,
            );
            for value in values {
                *value = *value * inverse_length % modulus;
            }
        }
    }

    /// Convert a magnitude to canonical little-endian base-32768 convolution digits.
    ///
    /// Pack its little-endian u32 limbs through a u64 accumulator, emit 15-bit chunks,
    /// then discard high zero digits. Zero becomes an empty vector. The pending-bit
    /// count stays below 15 before adding each limb, so the accumulator fits.
    /// After transform admission the padded limb width fits usize. Reserve
    /// space for all bits of the final limb, including high zero padding.
    fn ntt_digits(value: &BigUint) -> Vec<u32> {
        let limbs = value.iter_u32_digits();
        let padded_bits = limbs.len() * u32::BITS as usize;
        let mut digits = Vec::with_capacity(padded_bits.div_ceil(Self::NTT_DIGIT_BITS as usize));
        let mut accumulator = 0_u64;
        let mut accumulator_bits = 0_u32;
        for limb in limbs {
            accumulator |= u64::from(limb) << accumulator_bits;
            accumulator_bits += u32::BITS;
            while accumulator_bits >= Self::NTT_DIGIT_BITS {
                digits.push((accumulator & Self::NTT_DIGIT_MASK) as u32);
                accumulator >>= Self::NTT_DIGIT_BITS;
                accumulator_bits -= Self::NTT_DIGIT_BITS;
            }
        }
        if accumulator_bits != 0 {
            digits.push(accumulator as u32);
        }
        while digits.last() == Some(&0) {
            digits.pop();
        }
        digits
    }

    /// Return a length-sized modular convolution using two forward transforms and one inverse.
    ///
    /// Copy input digits into separate zero-padded u64 vectors, multiply transformed
    /// residues pointwise, and inverse-transform the first buffer. Require the transform
    /// preconditions, digits reduced below the prime and length >= each input length.
    /// Too-short buffers panic while slicing. To obtain a linear rather than cyclic
    /// convolution, nonempty inputs additionally require length >= left.len()+right.len()-1.
    /// Padding is retained in the returned vector; the kernel consumes only real
    /// coefficient positions. Two length-sized residue buffers are allocated per call;
    /// there is no separate total-memory/work limit or validation of the field inputs.
    fn ntt_convolution_mod(
        left: &[u32],
        right: &[u32],
        length: usize,
        modulus: u64,
        primitive_root: u64,
    ) -> Vec<u64> {
        let mut left_values = vec![0_u64; length];
        let mut right_values = vec![0_u64; length];
        left_values[..left.len()]
            .iter_mut()
            .zip(left)
            .for_each(|(target, source)| *target = u64::from(*source));
        right_values[..right.len()]
            .iter_mut()
            .zip(right)
            .for_each(|(target, source)| *target = u64::from(*source));
        Self::ntt_transform(&mut left_values, false, modulus, primitive_root);
        Self::ntt_transform(&mut right_values, false, modulus, primitive_root);
        for (left, right) in left_values.iter_mut().zip(right_values) {
            *left = *left * right % modulus;
        }
        Self::ntt_transform(&mut left_values, true, modulus, primitive_root);
        left_values
    }

    /// Pack little-endian base-32768 digits into u32 limbs and construct a BigUint.
    ///
    /// Each digit must be below 32768; no range check is performed. The accumulator
    /// uses bitwise OR, so oversized digits may overlap rather than propagate carries
    /// and are not a supported alternative representation. Empty/all-zero input gives
    /// zero, and high zero limbs are normalized by BigUint. Reserve the limb
    /// buffer once. The admitted product has at most 2^23 + 1 digits.
    fn ntt_digits_to_biguint(digits: Vec<u32>) -> BigUint {
        let bits = digits.len() * Self::NTT_DIGIT_BITS as usize;
        let mut limbs = Vec::with_capacity(bits.div_ceil(u32::BITS as usize));
        let mut accumulator = 0_u64;
        let mut accumulator_bits = 0_u32;
        for digit in digits {
            accumulator |= u64::from(digit) << accumulator_bits;
            accumulator_bits += Self::NTT_DIGIT_BITS;
            while accumulator_bits >= u32::BITS {
                limbs.push(accumulator as u32);
                accumulator >>= u32::BITS;
                accumulator_bits -= u32::BITS;
            }
        }
        if accumulator_bits != 0 {
            limbs.push(accumulator as u32);
        }
        BigUint::new(limbs)
    }

    /// Compute an exact magnitude product with the two-prime NTT candidate.
    ///
    /// Zero times any operand returns zero. For nonzero operands with a
    /// and b base-32768 digits, return [`Problem::Exhausted`] if a+b−1
    /// exceeds 2^23. This check precedes digit and transform allocation.
    /// The limit reflects the common radix-two capacity of the two primes.
    /// Admitted products can still require substantial unbounded work
    /// and allocation. There is no cancellation or allocation error recovery.
    ///
    /// With dispatch tracing active, every request records one
    /// rational_algorithm/multiplication-candidate/rust-native-ntt-crt
    /// event, including zero products and refusals. The benchmark entry
    /// point bypasses the production multiplication selector.
    pub fn multiply_magnitudes_ntt_candidate(
        left: &BigUint,
        right: &BigUint,
    ) -> Result<BigUint, Problem> {
        #[cfg(feature = "dispatch-trace")]
        crate::trace_dispatch!(
            "rational_algorithm",
            "multiplication-candidate",
            "rust-native-ntt-crt"
        );
        let length = Self::ntt_length(left.bits(), right.bits())?;
        if length == 0 {
            return Ok(BigUint::ZERO);
        }
        let left = Self::ntt_digits(left);
        let right = Self::ntt_digits(right);
        let coefficient_count = left.len() + right.len() - 1;

        // Both padded residue vectors stay live through reconstruction.
        // For residues r1 and r2, lift to r1 + p1*t where
        // t = (r2-r1)/p1 modulo p2. The coefficient bound in ntt_length
        // makes the lift unique before base-32768 carry propagation.
        let first = Self::ntt_convolution_mod(
            &left,
            &right,
            length,
            Self::NTT_MODULI[0].0,
            Self::NTT_MODULI[0].1,
        );
        let second = Self::ntt_convolution_mod(
            &left,
            &right,
            length,
            Self::NTT_MODULI[1].0,
            Self::NTT_MODULI[1].1,
        );
        let first_modulus = Self::NTT_MODULI[0].0;
        let second_modulus = Self::NTT_MODULI[1].0;
        let inverse_first = Self::ntt_mod_pow(
            first_modulus % second_modulus,
            second_modulus - 2,
            second_modulus,
        );
        let mut carry = 0_u128;
        let mut digits = Vec::with_capacity(coefficient_count + 1);
        for (&first, &second) in first.iter().zip(&second).take(coefficient_count) {
            let difference = if second >= first % second_modulus {
                second - first % second_modulus
            } else {
                second + second_modulus - first % second_modulus
            };
            let multiplier = u64::try_from(
                u128::from(difference) * u128::from(inverse_first) % u128::from(second_modulus),
            )
            .expect("CRT multiplier fits u64");
            let coefficient =
                u128::from(first) + u128::from(first_modulus) * u128::from(multiplier);
            let total = coefficient + carry;
            digits.push((total & u128::from(Self::NTT_DIGIT_MASK)) as u32);
            carry = total >> Self::NTT_DIGIT_BITS;
        }
        while carry != 0 {
            digits.push((carry & u128::from(Self::NTT_DIGIT_MASK)) as u32);
            carry >>= Self::NTT_DIGIT_BITS;
        }
        Ok(Self::ntt_digits_to_biguint(digits))
    }
}

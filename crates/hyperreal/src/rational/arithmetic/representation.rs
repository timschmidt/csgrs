/// Exact signed ratio of arbitrary-width integers with shared arithmetic evidence.
///
/// Canonical zero and both units use static storage. Constructing them with
/// `zero`, `one` and unit negation does not allocate their payloads. Other
/// rationals can require heap storage even for small magnitudes. Once
/// published, the small-number pools own their entries permanently.
/// Consumers borrow these payloads without reference counting.
///
/// The value is a sign times a nonnegative numerator divided by a positive
/// denominator. Canonical zero has `NoSign`, numerator zero and denominator one.
/// Most construction paths reduce the fraction; some internal paths retain
/// unreduced parts with an explicit marker and canonicalize on demand. Equality
/// compares values, independently of storage identity or retained common factors.
///
/// Cloning shares storage, learned facts and cached exact results. Shared values
/// preserve their mathematical value; a consuming operation may reuse uniquely
/// owned storage after invalidating affected evidence. These caches accelerate
/// arithmetic but do not provide a total work, memory or cancellation budget.
/// Refusal of storage for an optional linear, unary or square cache leaves
/// the computed value intact. Integer limbs and shared owners can still
/// require infallible allocation. Fixed slot counts do not bound graph size.
///
/// Finite float imports preserve the exact binary value: `0.3_f64` is not `3/10`.
/// Use a fraction or decimal string for that rational value; NaN and infinities
/// are rejected by the fallible float conversions. With `serde`, serialization
/// emits canonical signed parts, while deserialization rejects a zero denominator
/// and normalizes the sign/zero representation and common factors. It does not
/// restore allocation identity, caches or learned facts.
///
/// # Examples
///
/// Parsing a rational from a simple fraction
/// ```
/// use hyperreal::Rational;
/// let half: Rational = "9/18".parse().unwrap();
/// ```
///
/// Parsing a decimal fraction
/// ```
/// use hyperreal::Rational;
/// let point_two_five: Rational = "0.25".parse().unwrap();
/// ```
///
/// Converting a 64-bit floating point number
/// ```
/// use hyperreal::Rational;
/// let r: Rational = 0.3_f64.try_into().unwrap();
/// assert!(r != Rational::fraction(3, 10).unwrap());
/// ```
///
/// Simple arithmetic
/// ```
/// use hyperreal::Rational;
/// let quarter = Rational::fraction(1, 4).unwrap();
/// let eighteen = Rational::new(18);
/// let two = Rational::one() + Rational::one();
/// let sixteen = eighteen - two;
/// let four = quarter * sixteen;
/// assert_eq!(four, Rational::new(4));
/// ```
pub struct Rational(
    /// Shared exact payload and its object-local caches; cloning this handle does
    /// not copy the integer limbs. Pointer identity is only a reuse shortcut.
    Payload
);

/// Owning, write-once heap slot with a null pointer as its uninitialized state.
///
/// Release publication and acquire reads permit shared access after construction.
/// A failed publisher drops its candidate. Exclusive `clear` or destruction
/// drops the installed value, and `clear` permits later reuse. No reader may
/// outlive the slot. This compact state avoids a separate initialization word;
/// it is not a byte budget or an eviction policy for the pointed-to object.
struct CompactOnceBox<T>(
    /// Null when empty; otherwise the owned `Box<T>` pointer installed by `set`.
    std::sync::atomic::AtomicPtr<T>,
    /// Model ownership/drop and auto-trait constraints of the optional boxed value.
    /// The marker has no runtime payload.
    std::marker::PhantomData<Option<Box<T>>>,
);

/// Publish or exclusively clear one owned allocation while borrowing reads.
impl<T> CompactOnceBox<T> {
    /// Create an empty slot without allocating or initializing a `T`.
    const fn new() -> Self {
        Self(
            std::sync::atomic::AtomicPtr::new(std::ptr::null_mut()),
            std::marker::PhantomData,
        )
    }

    /// Acquire the installed pointer and borrow its value, or return `None`.
    ///
    /// The shared borrow prevents an exclusive clear while the returned reference
    /// is live. Acquire ordering observes initialization preceding publication.
    #[inline(always)]
    fn get(&self) -> Option<&T> {
        let pointer = self.0.load(std::sync::atomic::Ordering::Acquire);
        if pointer.is_null() {
            None
        } else {
            // SAFETY: a successful `set` owns this allocation until `self` is
            // exclusively cleared or dropped, so a shared borrow keeps it live.
            Some(unsafe { &*pointer })
        }
    }

    /// Try to retain a completed result without requiring cache storage.
    ///
    /// A null allocation or a lost publication race drops the candidate and
    /// returns false. A refusal leaves the slot available for retry. Release
    /// publication makes the initialized value visible to acquiring readers.
    /// This cannot recover from an allocator that aborts internally or from
    /// failures while computing the value itself.
    fn set(&self, value: T) -> bool {
        let layout = std::alloc::Layout::new::<T>();
        let pointer = if layout.size() == 0 {
            Box::into_raw(Box::new(value))
        } else {
            // SAFETY: the layout is nonempty and exactly matches Box<T>.
            // The global allocator supplies aligned, uniquely owned storage.
            let pointer = unsafe { std::alloc::alloc(layout) }.cast::<T>();
            if pointer.is_null() {
                return false;
            }
            // SAFETY: initialize the fresh allocation before sharing it.
            unsafe { pointer.write(value) };
            pointer
        };
        if self
            .0
            .compare_exchange(
                std::ptr::null_mut(),
                pointer,
                std::sync::atomic::Ordering::Release,
                std::sync::atomic::Ordering::Acquire,
            )
            .is_ok()
        {
            true
        } else {
            // SAFETY: the failed exchange never transferred ownership.
            drop(unsafe { Box::from_raw(pointer) });
            false
        }
    }

    /// Reset the exclusively borrowed slot and drop any installed allocation.
    ///
    /// The pointer is made null before dropping the value; empty slots are a no-op.
    /// An arbitrary `T` destructor may panic. Exclusive access rules out live readers
    /// or concurrent publishers during this operation.
    fn clear(&mut self) {
        let pointer = std::mem::replace(self.0.get_mut(), std::ptr::null_mut());
        if !pointer.is_null() {
            // SAFETY: exclusive access prevents readers and the cell owns the
            // allocation installed by the successful exchange.
            drop(unsafe { Box::from_raw(pointer) });
        }
    }
}

/// Release the installed box when the slot itself is destroyed.
impl<T> Drop for CompactOnceBox<T> {
    /// Use the exclusive clear path, dropping an installed value exactly once.
    fn drop(&mut self) {
        self.clear();
    }
}

// SAFETY: publication uses release/acquire ordering; shared references require
// `T: Sync`, and the owning allocation may be dropped on another thread only
// when `T: Send`.
/// Allow concurrent shared slot access only for thread-safe owned values.
///
/// `T: Sync` permits acquired shared references and `T: Send` permits eventual
/// destruction on another thread. Publication uses release/acquire ordering and
/// removal requires exclusive access; these are the safety obligations of the
/// raw-pointer implementation. `Send` is governed by the fields' auto traits.
unsafe impl<T: Send + Sync> Sync for CompactOnceBox<T> {}

/// One retained exact product, or the canonical form of an unreduced owner.
///
/// The owner's immutable unreduced marker determines which meaning is allowed.
/// Binary lookup compares weak allocation identities while borrowing the live
/// other operand; the weak handle keeps the allocation identity from being reused
/// without retaining that operand's value. Results are held strongly until the
/// owner cache is cleared/dropped. No replacement or byte-size cap is provided.
struct CachedRationalProduct {
    /// Weak other-operand identity for a product; `None` reserves this slot
    /// for the owning unreduced fraction's canonical value.
    other: Option<WeakPayload>,
    /// Exact product or canonical fraction, interpreted according to `other`.
    result: Rational,
}

/// Operation and operand order for a retained binary result.
///
/// The tag compares operations only. A hit also requires a matching operand
/// identity and the exact relation established by the publishing operation.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum CachedRationalLinearKind {
    /// Owner times the weakly identified other operand.
    Product,
    /// Owner plus the weakly identified other operand.
    Sum,
    /// Owner minus the weakly identified other operand.
    OwnerMinusOther,
    /// Weakly identified other operand minus the owner.
    OtherMinusOwner,
}

/// Exact relation stored relative to the owner of an arithmetic cache.
///
/// A weak backlink never owns a numeric result. Keeping the target inside
/// its variant lets the first cache write proceed without constructing zero.
enum CachedRationalLinearEntry {
    /// A product, sum or directed difference keyed by the other operand.
    Binary {
        /// Operation and operand order certified by the caller.
        kind: CachedRationalLinearKind,
        /// Allocation identity kept distinct until the weak key is dropped.
        other: WeakPayload,
        /// Exact result shared by callers that match both kind and key.
        result: Rational,
    },
    /// Reciprocal relation for a nonzero owner.
    Inverse(
        /// Forward result or reverse link to the original operand.
        CachedRationalUnary
    ),
    /// Additive inverse relation for this owner.
    Negation(
        /// Forward result or reverse link to the original operand.
        CachedRationalUnary
    ),
    /// Square extraction created the cache. The two factors live in the
    /// independent square-reduction slot, leaving this entry without a value.
    SquareReductionPlaceholder,
}

/// Inspect binary entries without touching a unary target's reference count.
impl CachedRationalLinearEntry {
    /// Return a borrowed result only for the requested direction and exact
    /// operand allocation. A nonbinary entry or different key is a cache miss.
    #[inline]
    fn binary_result(
        &self,
        kind: CachedRationalLinearKind,
        other: *const RationalData,
    ) -> Option<&Rational> {
        match self {
            Self::Binary { kind: op, other: key, result }
                if *op == kind && std::ptr::eq(key.as_ptr(), other) => Some(result),
            _ => None,
        }
    }
}

/// Ownership of a retained reciprocal or negation.
///
/// The forward link can own its result while the reverse link is weak,
/// avoiding a two-way strong-reference cycle.
enum CachedRationalUnary {
    /// Keep the exact unary result alive with the owner.
    Strong(
        /// Reciprocal or additive inverse selected by the installation routine.
        Rational
    ),
    /// Refer back to the source without keeping its value alive.
    Weak(
        /// Upgradeable source identity; expiration means no retained result.
        WeakPayload
    ),
}

/// Recover an exact unary result while its payload remains live.
impl CachedRationalUnary {
    /// Clone a strong handle or try to upgrade a weak backlink. An expired
    /// source leaves the caller to apply the operation's lookup rules.
    #[inline]
    fn get(&self) -> Option<Rational> {
        match self {
            Self::Strong(result) => Some(result.clone()),
            Self::Weak(source) => source.upgrade().map(Rational),
        }
    }
}

/// Retained factors satisfying `owner = square^2 * rest`.
///
/// The scale is nonnegative and the residual is signed with an integer
/// denominator-one representation after rationalization. The extraction routine
/// owns the factorization domain and any limits; storing this pair adds no proof
/// that every possible square factor has been found.
struct CachedRationalSquareReduction {
    /// Nonnegative scale pulled outside the symbolic square root.
    square: Rational,
    /// Signed residual radicand; with the scale, reconstructs the original value.
    rest: Rational,
}

/// Lazy fixed-slot storage for binary, unary and square-reduction reuse.
///
/// A binary-first layout uses primary/secondary for two binary entries and later
/// slots for unary links. A placeholder-first layout shifts the binary pair to
/// secondary/tertiary and uses quaternary/quinary for later unary links. Consumers
/// choose and search these schedules; fields alone do not enforce them. Each slot
/// is write-once, with no live eviction or byte budget. Clearing the owner's box
/// or dropping it releases retained results; their reachable graphs can be large.
struct CachedRationalArithmetic {
    /// First installed binary entry or the placeholder that selects the layout.
    primary: CachedRationalLinearEntry,
    /// Second binary slot in a binary-first layout, first in a placeholder layout.
    secondary: OnceLock<CachedRationalLinearEntry>,
    /// Second binary slot after a primary placeholder, otherwise eligible for
    /// a later unary link. Readers inspect its tag before using it.
    tertiary: OnceLock<CachedRationalLinearEntry>,
    /// First later-unary slot for placeholder layouts; a fallback unary slot otherwise.
    quaternary: OnceLock<CachedRationalLinearEntry>,
    /// Final fallback slot for later reciprocal/negation publication.
    quinary: OnceLock<CachedRationalLinearEntry>,
    /// Independent retained scale/radicand pair, initialized at most once.
    square_reduction: OnceLock<CachedRationalSquareReduction>,
}

/// Construct the first slot and select write-once slots for later relations.
impl CachedRationalArithmetic {
    /// Set the primary layout before publication. The caller fills the
    /// separate factor slot before publishing a square-first cache.
    fn new(primary: CachedRationalLinearEntry) -> Self {
        Self {
            primary,
            secondary: OnceLock::new(),
            tertiary: OnceLock::new(),
            quaternary: OnceLock::new(),
            quinary: OnceLock::new(),
            square_reduction: OnceLock::new(),
        }
    }

    /// Install an eligible unary relation after the two binary positions.
    ///
    /// A binary primary leaves the tertiary slot available. Every layout
    /// then tries quaternary and quinary. Return false if all are occupied.
    /// Callers check primary conflicts, ownership and the exact relation.
    fn set_late_unary(&self, entry: CachedRationalLinearEntry) -> bool {
        let entry = if matches!(self.primary, CachedRationalLinearEntry::Binary { .. }) {
            match self.tertiary.set(entry) {
                Ok(()) => return true,
                Err(entry) => entry,
            }
        } else {
            entry
        };
        self.quaternary
            .set(entry)
            .or_else(|entry| self.quinary.set(entry))
            .is_ok()
    }
}

/// Arithmetic-use observation permitting later binary-result retention; not a value proof.
const RETAINED_LINEAR_REUSE_SEEN: u32 = 1 << 0;
/// Observation used to admit reuse for repeated small powers.
const RETAINED_POWER_REUSE_SEEN: u32 = 1 << 1;
/// Observation used to retain square extraction after its first attempt.
const RETAINED_SQUARE_REUSE_SEEN: u32 = 1 << 2;
/// Exact finite binary64 representability learned by import or exact conversion.
/// The bit is evidence only; it does not store a float or replace the exact parts.
const RETAINED_EXACT_F64_VIEW: u32 = 1 << 3;
/// Denominator power-of-two classification is known; read with its value bit.
const RETAINED_DYADIC_KNOWN: u32 = 1 << 4;
/// Known denominator is a power of two, meaningful with the known bit.
const RETAINED_DYADIC_VALUE: u32 = 1 << 5;
/// One conflicted self-dot retention attempt has been admitted.
const RETAINED_SELF_DOT_CONFLICT_ATTEMPTED: u32 = 1 << 6;
/// Stored common factors may remain; canonical queries must use the reserved cache.
/// This representation marker is established at construction, not a learned
/// mathematical property of an arbitrary new value.
const RETAINED_UNREDUCED_INTERNAL: u32 = 1 << 7;
/// Observation bits cleared when uniquely owned negation changes the cache key.
/// Magnitude/representation facts outside this mask survive that sign change.
const RETAINED_REUSE_MASK: u32 = RETAINED_LINEAR_REUSE_SEEN
    | RETAINED_POWER_REUSE_SEEN
    | RETAINED_SQUARE_REUSE_SEEN
    | RETAINED_SELF_DOT_CONFLICT_ATTEMPTED;
/// First bit of the denominator-exponent field; low eight bits hold flags.
const RETAINED_DYADIC_SHIFT_OFFSET: u32 = 8;
/// A relative-error binary64 filter view has been learned by its consumer.
/// This scheduling evidence does not assert exact binary64 representability.
const RETAINED_RELATIVE_F64_FILTER_VIEW: u32 = 1 << 31;
/// Protect strong cache links from an interned pool or a promoted small result.
/// The flag can be set before insertion succeeds; it does not prove actual lifetime.
const RETAINED_CACHE_PROTECTED: u32 = 1 << 30;
/// Bits 8 through 29 encode denominator exponent plus one; zero means absent.
/// The two top flags and the low flag bits are excluded.
const RETAINED_DYADIC_SHIFT_MASK: u32 =
    (RETAINED_CACHE_PROTECTED - 1) & !((1 << RETAINED_DYADIC_SHIFT_OFFSET) - 1);
/// Largest directly retained exponent: 2^22 - 2. Larger dyadic denominators
/// remain admissible but require exponent recovery instead of this packed field.
const RETAINED_DYADIC_SHIFT_MAX: u64 =
    ((RETAINED_DYADIC_SHIFT_MASK >> RETAINED_DYADIC_SHIFT_OFFSET) - 1) as u64;

/// Shared rational payload exposed as the target of `Rational`'s `Deref`.
///
/// Fields remain private: external callers cannot construct or mutate this
/// storage through the dereference. Sign and magnitudes describe the exact
/// value; cache/fact fields are implementation evidence, not serialization data.
/// Shared arithmetic may publish evidence concurrently. An exclusively owned
/// consuming operation can change the sign after clearing affected caches.
/// Its public visibility permits the associated trait target; the crate root
/// does not directly re-export this name. Callers can name the target through
/// `<Rational as Deref>::Target`. This is not a separate modeling API or a
/// stable memory layout.
pub struct RationalData {
    /// Sign of the value; valid zero uses `NoSign`, nonzero uses `Plus` or `Minus`.
    sign: Sign,
    /// Unsigned numerator magnitude; common factors may remain only under
    /// the explicit internal-unreduced representation contract.
    numerator: BigUint,
    /// Positive denominator magnitude; zero is invalid stored rational state.
    denominator: BigUint,
    /// One product or canonicalized unreduced fraction; write-once until
    /// exclusive invalidation, with weak operand keys and strong exact results.
    product_cache: OnceLock<CachedRationalProduct>,
    /// Optional lazily allocated multi-operation cache, published atomically.
    /// A fixed slot layout bounds entry count, not retained value/graph size.
    linear_cache: CompactOnceBox<CachedRationalArithmetic>,
    /// Packed representation, conversion and reuse facts, updated by relaxed OR.
    /// Facts grow monotonically while the represented value is shared; exclusive
    /// sign changes clear reuse observations. This atomic does not publish other
    /// memory and is not a precision, work, memory or cancellation budget.
    retained_facts: std::sync::atomic::AtomicU32,
}

/// Construct the protected payload common to static identities and pooled values.
impl RationalData {
    /// Start with empty caches and the process-lifetime retention restriction.
    /// The caller establishes reduced parts, sign and positive denominator.
    const fn protected(sign: Sign, numerator: BigUint, denominator: BigUint) -> Self {
        Self {
            sign,
            numerator,
            denominator,
            product_cache: OnceLock::new(),
            linear_cache: CompactOnceBox::new(),
            retained_facts: std::sync::atomic::AtomicU32::new(RETAINED_CACHE_PROTECTED),
        }
    }
}

/// Format canonical mathematical parts, omitting caches and allocation identity.
///
/// Formatting can initialize an unreduced value's canonicalization cache. Output
/// is diagnostic Rust formatting, not a stable replay format or bounded operation.
impl std::fmt::Debug for Rational {
    /// Write a `Rational` debug struct containing sign, numerator and denominator.
    /// Propagates formatter errors after obtaining canonical parts.
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let value = self.canonicalized_ref();
        formatter
            .debug_struct("Rational")
            .field("sign", &value.sign)
            .field("numerator", &value.numerator)
            .field("denominator", &value.denominator)
            .finish()
    }
}

/// Share the same exact payload, learned facts and cached results through a shared owner.
///
/// No integer limbs are copied. The default `clone_from` replaces the destination
/// with a shared clone and releases its prior handle.
impl Clone for Rational {
    /// Copy an identity handle or acquire a dynamic strong reference.
    #[inline]
    fn clone(&self) -> Self {
        Self(self.0.clone())
    }
}

/// Borrow the payload without reduction, copying or cache population.
///
/// Only immutable dereferencing is provided; payload fields remain private.
impl Deref for Rational {
    /// Private-field payload, nameable externally through this associated type.
    type Target = RationalData;

    /// Borrow the exact shared payload for this handle's lifetime.
    #[inline]
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

/// Serialize canonical signed integer parts through the selected Serde format.
///
/// The three named fields are sign, numerator and denominator. Backend integer
/// encodings are supplied by num-bigint's Serde implementations. Allocation
/// identity, caches and retained bits are omitted. Canonicalization may populate
/// a cache and perform unbounded integer work; serialization is not a resource cap.
#[cfg(feature = "serde")]
impl Serialize for Rational {
    /// Obtain canonical parts and emit a three-field `Rational` struct.
    /// Propagate serializer failures from struct creation, each field and completion.
    fn serialize<S>(&self, serializer: S) -> Result<S::Ok, S::Error>
    where
        S: serde::Serializer,
    {
        use serde::ser::SerializeStruct;

        let value = self.canonicalized_ref();
        let mut state = serializer.serialize_struct("Rational", 3)?;
        state.serialize_field("sign", &value.sign)?;
        state.serialize_field("numerator", &value.numerator)?;
        state.serialize_field("denominator", &value.denominator)?;
        state.end()
    }
}

/// Read signed parts, reject a zero denominator and normalize the fraction.
///
/// Zero numerator or `NoSign` becomes canonical zero, including a nonzero
/// numerator paired with `NoSign`; inconsistent sign/zero inputs are normalized,
/// not all rejected. Nonzero parts are reduced exactly. Serde errors remain
/// deserializer errors rather than `Problem`. Decoding and reduction have no
/// local work/byte limit; caches and source allocation identity are not replayed.
#[cfg(feature = "serde")]
impl<'de> Deserialize<'de> for Rational {
    /// Decode the temporary wire record, validate the denominator, then reduce.
    /// The denominator check precedes sign/zero normalization, so even a zero-valued
    /// record with a zero denominator is rejected.
    fn deserialize<D>(deserializer: D) -> Result<Self, D::Error>
    where
        D: Deserializer<'de>,
    {
        /// Temporary owned Serde record before rational validation.
        ///
        /// Derived deserialization reads the three required fields using their own
        /// Serde implementations, accepts sequence/map forms supported by the format,
        /// and by default ignores unknown map fields. It rejects missing/duplicate
        /// known fields and invalid component encodings, but does not check denominator
        /// nonzeroness or normalize sign/common factors; the enclosing method does that.
        #[derive(Deserialize)]
        struct RationalWire {
            /// Decoded sign tag, which may still disagree with the numerator.
            sign: Sign,
            /// Decoded unsigned magnitude, not yet normalized or reduced.
            numerator: BigUint,
            /// Decoded unsigned denominator, still permitted to be zero here.
            denominator: BigUint,
        }

        let wire = RationalWire::deserialize(deserializer)?;
        if wire.denominator.is_zero() {
            return Err(serde::de::Error::custom(
                "Rational denominator must be nonzero",
            ));
        }
        Ok(Self::from_fraction_parts(wire.sign, wire.numerator, wire.denominator).reduce())
    }
}

/// Base for decimal input powers. Initialized on first use and retained
/// for the process lifetime. The backend clones a single limb for each
/// power. Product-tree callers borrow the resulting powers within one parse.
static TEN: LazyLock<BigUint> = LazyLock::new(|| BigUint::from(10_u8));
/// Lazy process-lifetime intern slots for positive integers 2 through 64.
/// Index is magnitude minus two; cached results must pass may_retain.
static SMALL_POSITIVE_RATIONALS: [OnceLock<RationalData>; 63] =
    [const { OnceLock::new() }; 63];
/// Lazy process-lifetime intern slots for negative integers -2 through -64.
/// Index is absolute magnitude minus two; there is no eviction or reset.
static SMALL_NEGATIVE_RATIONALS: [OnceLock<RationalData>; 63] =
    [const { OnceLock::new() }; 63];
/// Inclusive component limit for inline reduced fractions. Reserving the
/// rectangle through 20 fits the static table budget on native and WASM
/// targets. Denominator one has its own pool.
const INLINE_FRACTION_LIMIT: usize = 20;
/// Row d − 2 holds numerators 1 through the component bound. Slots for
/// noncoprime pairs and reciprocals of powers of two stay unused.
const INLINE_FRACTION_COUNT: usize = INLINE_FRACTION_LIMIT * (INLINE_FRACTION_LIMIT - 1);
/// Positive inline fractions, published at most once per reduced pair.
static POSITIVE_FRACTIONS: [OnceLock<RationalData>; INLINE_FRACTION_COUNT] =
    [const { OnceLock::new() }; INLINE_FRACTION_COUNT];
/// Negative fractions have separate evidence from their positive counterparts.
static NEGATIVE_FRACTIONS: [OnceLock<RationalData>; INLINE_FRACTION_COUNT] =
    [const { OnceLock::new() }; INLINE_FRACTION_COUNT];

/// Largest denominator exponent in the small dyadic pool, inclusive.
const SMALL_DYADIC_MAX_SHIFT: usize = 63;
/// Positive 1/2^s for s in 1..=63. The payload lives in slot s − 1.
static POSITIVE_UNIT_DYADICS: [OnceLock<RationalData>; SMALL_DYADIC_MAX_SHIFT] =
    [const { OnceLock::new() }; SMALL_DYADIC_MAX_SHIFT];
/// Negative counterparts with independent signs, caches and publication.
static NEGATIVE_UNIT_DYADICS: [OnceLock<RationalData>; SMALL_DYADIC_MAX_SHIFT] =
    [const { OnceLock::new() }; SMALL_DYADIC_MAX_SHIFT];
/// Odd magnitudes 3, 5, ..., 63 in each row after separating unit numerators.
const SMALL_DYADIC_ODD_MAGNITUDES: usize = 31;
/// Each exponent has one row of lazily boxed nonunit numerators.
/// Entries covered by the inline fraction table remain empty.
const SMALL_DYADIC_CACHE_LEN: usize =
    SMALL_DYADIC_ODD_MAGNITUDES * SMALL_DYADIC_MAX_SHIFT;
/// Positive m/2^s for odd m in 3..=63 and s in 1..=63.
/// Each published slot owns its rational and caches for the process lifetime.
static SMALL_POSITIVE_DYADICS: [CompactOnceBox<RationalData>; SMALL_DYADIC_CACHE_LEN] =
    [const { CompactOnceBox::new() }; SMALL_DYADIC_CACHE_LEN];
/// Negative counterparts of the positive dyadic pool, with the same indexing
/// and process-lifetime retention; signs occupy separate pools.
static SMALL_NEGATIVE_DYADICS: [CompactOnceBox<RationalData>; SMALL_DYADIC_CACHE_LEN] =
    [const { CompactOnceBox::new() }; SMALL_DYADIC_CACHE_LEN];
// Geometry repeatedly produces reduced word-sized fractions with small
// non-dyadic parts. Keep the same inclusive 63 boundary as the scalar and
// dyadic caches; lazy slots retain only values that a process actually uses.
/// Inclusive numerator bound shared by the dyadic and general fraction pools.
const SMALL_GENERAL_MAX_MAGNITUDE: usize = 63;
/// Inclusive denominator bound for the reduced non-dyadic fraction pool.
const SMALL_GENERAL_MAX_DENOMINATOR: usize = 63;
/// Width of an even-denominator row. Reduction excludes every even numerator.
const ODD_NUMERATOR_COUNT: usize = SMALL_GENERAL_MAX_MAGNITUDE.div_ceil(2);
/// Width of two adjacent denominator rows, odd then even.
const GENERAL_PAIR_WIDTH: usize = SMALL_GENERAL_MAX_MAGNITUDE + ODD_NUMERATOR_COUNT;
/// Reserve pairs starting at denominator 3, leaving the last even row unused.
const SMALL_GENERAL_CACHE_LEN: usize =
    (SMALL_GENERAL_MAX_DENOMINATOR - 1) / 2 * GENERAL_PAIR_WIDTH;
/// Positive reduced non-dyadic fractions with each component at most 63.
/// Ineligible and inline pairs leave empty slots. Published values never evict.
static SMALL_POSITIVE_GENERAL_RATIONALS: [CompactOnceBox<RationalData>; SMALL_GENERAL_CACHE_LEN] =
    [const { CompactOnceBox::new() }; SMALL_GENERAL_CACHE_LEN];
/// Negative counterparts of the general fraction pool, using the same index.
/// The fixed slot count does not cap reachable arithmetic-cache memory.
static SMALL_NEGATIVE_GENERAL_RATIONALS: [CompactOnceBox<RationalData>; SMALL_GENERAL_CACHE_LEN] =
    [const { CompactOnceBox::new() }; SMALL_GENERAL_CACHE_LEN];

/// Process-lifetime storage for one reduced signed value. Both variants
/// support concurrent readers and never clear a published entry.
#[derive(Clone, Copy)]
enum SmallSlot {
    /// A signed integer in the fixed table for magnitudes 2 through 64.
    Integer(
        /// Published once, with one inline limb per magnitude on every target.
        &'static OnceLock<RationalData>,
    ),
    /// Fraction payload space is reserved even before the first publication.
    Inline(
        /// A unit dyadic or small rectangular fraction slot.
        &'static OnceLock<RationalData>,
    ),
    /// Larger pooled fractions reserve only a pointer before publication.
    Boxed(
        /// A write-once heap owner. A refused installation can be retried.
        &'static CompactOnceBox<RationalData>,
    ),
}

impl SmallSlot {
    /// Read existing evidence without allocating or changing the slot.
    #[inline]
    fn get(self) -> Option<&'static RationalData> {
        match self {
            Self::Integer(slot) | Self::Inline(slot) => slot.get(),
            Self::Boxed(slot) => slot.get(),
        }
    }

    /// Initialize after a miss unless transient arithmetic bars publication.
    /// A racing boxed writer drops its own candidate and reads the winner.
    /// If no owner was installed, the caller must construct the value privately.
    #[inline]
    fn publish(self, make: impl FnOnce() -> RationalData) -> Option<&'static RationalData> {
        match TRANSIENT_ARITHMETIC.get() {
            Some(TransientArithmetic::ReuseOnly) => return None,
            Some(TransientArithmetic::InternIntegers) if !matches!(self, Self::Integer(_)) => {
                return None;
            }
            _ => {}
        }
        match self {
            Self::Integer(slot) | Self::Inline(slot) => Some(slot.get_or_init(make)),
            Self::Boxed(slot) => {
                slot.set(make());
                slot.get()
            }
        }
    }
}

/// Choose which shared rational slots a temporary calculation may initialize.
///
/// Both modes can reuse existing entries. Neither adds arithmetic links to
/// protected owners. Ordinary operands can still retain local results and
/// scalar fact bits may be learned. This choice changes storage and reuse
/// only. It provides no work, allocation or cancellation bound.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum TransientArithmetic {
    /// Leave every cold slot empty. Use this for cancellable work.
    /// A missing value can require a private allocation.
    ReuseOnly,
    /// Also permit publication of signed integers of magnitude 2 through 64.
    /// These 126 slots have fixed storage and persist for the process lifetime.
    /// Zero and both units are already static. Cold fractions stay private.
    InternIntegers,
}

std::thread_local! {
    /// The innermost effective restriction on this thread. None permits
    /// ordinary pool publication and protected arithmetic links.
    static TRANSIENT_ARITHMETIC: std::cell::Cell<Option<TransientArithmetic>> =
        const { std::cell::Cell::new(None) };
}

impl TransientArithmetic {
    /// Run a synchronous calculation on this thread with restricted retention.
    ///
    /// [`Self::ReuseOnly`] wins in either nesting order. Return and unwind
    /// restore the previous mode. A spawned thread chooses its own mode.
    /// Existing publications survive an unwind and the callback's other
    /// effects are not rolled back.
    ///
    /// ```
    /// use hyperreal::{Rational, TransientArithmetic};
    /// let three = Rational::new(3);
    /// let delta = TransientArithmetic::InternIntegers.run(|| Rational::one() - three);
    /// assert_eq!(delta, Rational::new(-2));
    /// ```
    pub fn run<T>(self, operation: impl FnOnce() -> T) -> T {
        /// Enclosing thread-local mode, restored even during unwinding.
        struct Restore(
            /// Previous restriction on this thread.
            Option<TransientArithmetic>,
        );

        impl Drop for Restore {
            /// Resume the mode active at entry to this scope.
            fn drop(&mut self) {
                TRANSIENT_ARITHMETIC.set(self.0);
            }
        }

        let previous = TRANSIENT_ARITHMETIC.get();
        if previous == Some(Self::ReuseOnly) || previous == Some(self) {
            return operation();
        }
        let _restore = Restore(previous);
        TRANSIENT_ARITHMETIC.set(Some(self));
        operation()
    }
}

/// Read and monotonically accumulate object-local bit evidence.
///
/// Relaxed atomics are sufficient for these self-contained bits; they do not
/// publish cache payloads. Callers must set only justified compatible flags and
/// encoded exponents. Exclusive value changes handle invalidation separately.
impl Rational {
    /// Return whether any requested bit is present in one relaxed snapshot.
    ///
    /// A multi-bit mask means any, not all; a zero mask returns false. No fact is
    /// derived from the value and no missing bit is interpreted as proof of falsity.
    #[inline]
    fn retained_fact(&self, fact: u32) -> bool {
        self.retained_facts
            .load(std::sync::atomic::Ordering::Relaxed)
            & fact
            != 0
    }

    /// Gate strong-result retention using the process-lifetime protection flag.
    ///
    /// Ordinary owners pass immediately. In transient arithmetic a protected
    /// owner must decline even a protected result, since a new slot may also
    /// keep a weak operand allocation alive. Outside that scope an already
    /// protected result is eligible without a size check. A protected
    /// owner can also retain a result whose stored numerator and denominator each
    /// use at most 64 bits; this check marks the result protected before returning
    /// true. Larger unprotected results are declined without changing their value.
    ///
    /// Marking can occur even if subsequent slot installation fails. The flag is
    /// therefore a retention policy, not proof that a live pool owns this value.
    /// Existing cached descendants are neither inspected nor cleared; the check
    /// limits future individual links, not total retained graph bytes or depth.
    ///
    /// Promotion requires an unpublished result: its existing strong cache links
    /// must lead only to protected values, and no other thread may yet add links.
    /// Arithmetic producers satisfy this with fresh payloads (possibly containing
    /// weak unary backlinks) or already-protected pool values. They stop after
    /// the first successful strong publication. The cache's release/acquire
    /// publication then carries this flag to readers before they extend the graph.
    /// This gate alone cannot safely promote an arbitrary previously used value;
    /// a future caller accepting one would need a different ownership protocol.
    #[inline]
    pub(super) fn may_retain(owner: &Self, result: &Self) -> bool {
        if !owner.retained_fact(RETAINED_CACHE_PROTECTED) {
            return true;
        }
        if TRANSIENT_ARITHMETIC.get().is_some() {
            return false;
        }
        if result.retained_fact(RETAINED_CACHE_PROTECTED) {
            return true;
        }
        if result.numerator.bits() <= 64 && result.denominator.bits() <= 64 {
            result.retain_fact(RETAINED_CACHE_PROTECTED);
            return true;
        }
        false
    }

    /// OR justified bits into the shared word without changing the exact value.
    ///
    /// This does not validate the mask or merge different exponent encodings;
    /// callers must preserve the packed-field invariant. It publishes no other data.
    #[inline]
    fn retain_fact(&self, fact: u32) {
        self.retained_facts
            .fetch_or(fact, std::sync::atomic::Ordering::Relaxed);
    }

    /// Atomically OR a mask and report whether any of its bits were already set.
    ///
    /// For a single initially clear bit, exactly one racing fetch-or observes
    /// false before any exclusive reset; subsequent observers see true. A mask
    /// with several bits tests prior overlap, not whether all were present.
    /// A zero mask always returns false. Relaxed ordering publishes no unrelated
    /// state; callers must justify the evidence independently.
    #[inline]
    fn observe_retained_fact(&self, fact: u32) -> bool {
        self.retained_facts
            .fetch_or(fact, std::sync::atomic::Ordering::Relaxed)
            & fact
            != 0
    }

}

/// Record a rational-construction event when dispatch tracing is compiled.
///
/// The thread-local recorder counts only within an active recording scope.
/// Interned constant clones can count as temporaries, so this is not an
/// allocation counter or a measurement of retained bytes.
macro_rules! trace_rational_temporary {
    () => {{
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::record_rational_temporary();
    }};
}

/// Record a reduction attempt and operand widths under dispatch tracing.
///
/// This does not perform reduction or prove a factor was removed. Arguments
/// are not evaluated when the feature is absent; with it enabled they evaluate
/// before the recorder checks whether the current thread is recording.
macro_rules! trace_rational_reduction {
    ($numerator:expr, $denominator:expr) => {{
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::record_rational_reduction($numerator, $denominator);
    }};
}

/// Record a completed GCD observation, operand widths and divisor category.
///
/// The macro trusts the supplied operands/divisor and does not compute or verify
/// the GCD. Arguments disappear without dispatch tracing; otherwise evaluation
/// precedes the recorder's active-scope check.
macro_rules! trace_rational_gcd {
    ($left:expr, $right:expr, $divisor:expr) => {{
        #[cfg(feature = "dispatch-trace")]
        {
            crate::dispatch_trace::record_rational_gcd($left, $right, $divisor);
        }
    }};
}

/// Submit the inferred backend division label for an operation and operands.
///
/// With dispatch tracing disabled none of the arguments evaluate. Enabled
/// classification precedes the recording-scope check and observes operand shape,
/// not actual backend execution or successful division; zero is not validated.
macro_rules! trace_rational_division_algorithm {
    ($operation:expr, $dividend:expr, $divisor:expr) => {{
        #[cfg(feature = "dispatch-trace")]
        Rational::trace_backend_division($operation, $dividend, $divisor);
    }};
}

/// Submit the operand-width radix-output diagnostic under dispatch tracing.
///
/// The label does not observe conversion or identify its radix-specific backend
/// branch. The argument disappears when tracing is not compiled; otherwise it
/// evaluates even outside an active recording scope.
macro_rules! trace_rational_radix_output_algorithm {
    ($value:expr) => {{
        #[cfg(feature = "dispatch-trace")]
        Rational::trace_backend_radix_output($value);
    }};
}

/// Record whether an observed common binary shift is zero or positive.
///
/// No reduction or factor validation occurs here. Without dispatch tracing the
/// shift expression is not evaluated; with it enabled the thread-local recorder
/// accepts the event only while recording.
macro_rules! trace_rational_power_of_two_common_factor {
    ($shift:expr) => {{
        #[cfg(feature = "dispatch-trace")]
        crate::dispatch_trace::record_rational_power_of_two_common_factor($shift);
    }};
}

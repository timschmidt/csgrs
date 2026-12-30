//! Single-word ownership of rational payloads and weak cache keys.
//!
//! Canonical identities and small values in static, write-once pools can
//! be borrowed for the process lifetime. These handles set the low address
//! bit. Untagged pointers come only from the matching Arc or Weak raw
//! conversion, with one count owned per handle. The standard library owns
//! the counters, synchronization and final destruction of dynamic values.

use super::{BigUint, Minus, NoSign, Plus, Rational, RationalData};
use std::mem::ManuallyDrop;
use std::ops::Deref;
use std::ptr::NonNull;
use std::sync::{Arc, Weak};

/// The integer backend stores zero and one inline. Each sign has its own
/// protected evidence, just like other process-lifetime rational constants.
static IDENTITIES: [RationalData; 3] = [
    RationalData::protected(NoSign, BigUint::ZERO, BigUint::ONE),
    RationalData::protected(Plus, BigUint::ONE, BigUint::ONE),
    RationalData::protected(Minus, BigUint::ONE, BigUint::ONE),
];

/// Canonical zero, available before any allocation.
pub(super) static RATIONAL_ZERO: Rational = Rational(Payload::borrow(&IDENTITIES[0]));
/// Canonical positive unit, including the stable borrow for `one_ref`.
pub(super) static RATIONAL_ONE: Rational = Rational(Payload::borrow(&IDENTITIES[1]));
/// Canonical negative unit for either direction of signed-unit negation.
pub(super) static RATIONAL_MINUS_ONE: Rational = Rational(Payload::borrow(&IDENTITIES[2]));

/// Every real payload address leaves one bit free, including on WASM.
const _: () = assert!(align_of::<RationalData>() >= 2);

/// Inspect the lifetime tag without reading a potentially expired weak target.
#[inline]
fn permanent(ptr: NonNull<RationalData>) -> bool {
    ptr.addr().get() & 1 != 0
}

/// Strip the tag while retaining the original allocation's provenance.
/// The address alone never authorizes dereferencing a weak target.
#[inline]
fn address(ptr: NonNull<RationalData>) -> *const RationalData {
    ptr.as_ptr().map_addr(|addr| addr & !1)
}

/// A permanent shared reference or one strong Arc count.
pub(super) struct Payload(
    /// An untagged Arc payload address or a tagged static borrow.
    NonNull<RationalData>,
);

/// A cache key that can outlive its rational, without retaining its limbs.
pub(super) struct WeakPayload(
    /// Permanent borrow or one Weak count. Never dereference before upgrade.
    NonNull<RationalData>,
);

/// Keep the thread safety of the underlying data a checked requirement of
/// the handle implementations, including when new fields are introduced.
const _: () = {
    /// Require shared access and final destruction on any thread.
    const fn check<T: Send + Sync>() {}
    check::<RationalData>();
};

/// Transfer a strong owner between threads.
// SAFETY: Ownership transfers one Arc count or a shared static reference.
unsafe impl Send for Payload {}
/// Permit concurrent reads through borrowed owners.
// SAFETY: Only shared reads are exposed without Arc's exclusivity check.
unsafe impl Sync for Payload {}
/// Transfer cache keys independently of their targets.
// SAFETY: A weak count or permanent key can be dropped on any thread.
unsafe impl Send for WeakPayload {}
/// Share keys across simultaneous lookups.
// SAFETY: Concurrent upgrades use Weak's atomic protocol or static storage.
unsafe impl Sync for WeakPayload {}

/// Strong ownership and the consuming operations used by rational arithmetic.
impl Payload {
    /// Tag a process-lifetime borrow one byte into the aligned payload.
    /// Its type rules out ordinary local, evictable or mutable slots.
    #[inline]
    pub(super) const fn borrow(data: &'static RationalData) -> Self {
        let ptr = std::ptr::from_ref(data).wrapping_byte_add(1);
        Self(NonNull::new(ptr.cast_mut()).expect("interior address is non-null"))
    }

    /// Allocate a dynamic payload. Arc allocation failure can abort the process.
    #[inline]
    pub(super) fn new(data: RationalData) -> Self {
        Self::from_arc(Arc::new(data))
    }

    /// Does this handle borrow a permanent slot? A dynamic result may
    /// have protected cache links without itself being a permanent value.
    #[inline]
    pub(super) fn is_permanent(&self) -> bool {
        permanent(self.0)
    }

    /// Transfer one strong count from the standard owner to this handle.
    #[inline]
    fn from_arc(owner: Arc<RationalData>) -> Self {
        Self(NonNull::new(Arc::into_raw(owner).cast_mut()).expect("Arc payload is non-null"))
    }

    /// Recover the standard owner for consuming operations. A permanent
    /// borrow is always shared and cannot be extracted or modified.
    #[inline]
    fn into_arc(self) -> Result<Arc<RationalData>, Self> {
        if permanent(self.0) {
            return Err(self);
        }
        let this = ManuallyDrop::new(self);
        // SAFETY: Transfer our live raw strong count exactly once.
        Ok(unsafe { Arc::from_raw(this.0.as_ptr()) })
    }

    /// Compare payload addresses for a storage shortcut, without value comparison.
    #[inline]
    pub(super) fn ptr_eq(&self, other: &Self) -> bool {
        self.0 == other.0
    }

    /// Borrow the storage address for comparisons while a handle is held.
    #[inline]
    pub(super) fn as_ptr(&self) -> *const RationalData {
        address(self.0)
    }

    /// Take the limbs when no other strong handle needs them. Outstanding
    /// weak keys then expire and cannot address a replacement value.
    pub(super) fn try_unwrap(self) -> Result<RationalData, Self> {
        Arc::try_unwrap(self.into_arc()?).map_err(Self::from_arc)
    }

    /// Apply an edit only when neither strong aliases nor weak keys exist.
    /// The standard owner handles cleanup even if the edit unwinds.
    #[inline]
    pub(super) fn update_unique(self, edit: impl FnOnce(&mut RationalData)) -> Result<Self, Self> {
        let mut owner = self.into_arc()?;
        let Some(data) = Arc::get_mut(&mut owner) else {
            return Err(Self::from_arc(owner));
        };
        edit(data);
        Ok(Self::from_arc(owner))
    }

    /// Keep a cache key valid without pinning a dynamic value.
    #[inline]
    pub(super) fn downgrade(&self) -> WeakPayload {
        if permanent(self.0) {
            return WeakPayload(self.0);
        }
        // SAFETY: Borrow the live Arc count without dropping it. The
        // returned weak count is independent of this borrowed strong one.
        let owner = ManuallyDrop::new(unsafe { Arc::from_raw(self.as_ptr()) });
        WeakPayload::from_weak(Arc::downgrade(&owner))
    }
}

/// Borrow the same immutable data for permanent and dynamic values.
impl Deref for Payload {
    /// Exact parts and object-local evidence.
    type Target = RationalData;

    /// Our strong count or static lifetime covers the returned borrow.
    #[inline]
    fn deref(&self) -> &RationalData {
        // SAFETY: The pointer remains initialized while self is borrowed.
        unsafe { &*self.as_ptr() }
    }
}

/// Copy a permanent borrow or acquire an independent strong count.
impl Clone for Payload {
    /// Share all payload-local evidence without copying any integer limbs.
    #[inline]
    fn clone(&self) -> Self {
        if !permanent(self.0) {
            // SAFETY: The borrowed handle keeps this raw Arc count live.
            unsafe { Arc::increment_strong_count(self.as_ptr()) };
        }
        Self(self.0)
    }
}

/// Only dynamic values have a reference count to release.
impl Drop for Payload {
    /// Release the one strong count associated with this dynamic handle.
    #[inline]
    fn drop(&mut self) {
        if !permanent(self.0) {
            // SAFETY: This handle owns one count and is being dropped once.
            unsafe { Arc::decrement_strong_count(self.as_ptr()) };
        }
    }
}

/// Weak references for binary operands and unary backlinks.
impl WeakPayload {
    /// Transfer a count created by downgrading an actual Arc.
    fn from_weak(key: Weak<RationalData>) -> Self {
        Self(NonNull::new(Weak::into_raw(key).cast_mut()).expect("downgraded Arc is non-null"))
    }

    /// Read only the address, even after expiration.
    #[inline]
    pub(super) fn as_ptr(&self) -> *const RationalData {
        address(self.0)
    }

    /// Try to obtain an independent owner. Permanent keys never expire.
    #[inline]
    pub(super) fn upgrade(&self) -> Option<Payload> {
        if permanent(self.0) {
            return Some(Payload(self.0));
        }
        // SAFETY: Borrow our raw weak count without releasing it. Only
        // Weak::upgrade can authorize access to the dynamic payload.
        let key = ManuallyDrop::new(unsafe { Weak::from_raw(self.as_ptr()) });
        key.upgrade().map(Payload::from_arc)
    }
}

/// Release the dynamic cache key even when the source has already expired.
impl Drop for WeakPayload {
    /// The final weak count can release the allocation after strong destruction.
    fn drop(&mut self) {
        if !permanent(self.0) {
            // SAFETY: Transfer our one weak count back for normal destruction.
            drop(unsafe { Weak::from_raw(self.as_ptr()) });
        }
    }
}

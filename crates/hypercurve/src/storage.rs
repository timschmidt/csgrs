//! Fallible collection growth for curve kernels. Reservation covers collection
//! slots. The elements may have separate allocation and work requirements.

use crate::{
    Classification, CurveError, CurveResult, UncertaintyReason,
    UncertaintyReason::StorageUnavailable,
};

/// Convert a refused collection reservation into the native storage error.
/// Preserve other reasons if the storage layer also reports interrupted work.
pub(crate) fn require_slots<T>(value: Classification<T>) -> CurveResult<T> {
    proof_slots(value).map_err(proof_error)
}

/// Return owned storage to a field computation that propagates raw
/// uncertainty reasons. Keep a work interruption distinct from refusal.
pub(crate) fn proof_slots<T>(value: Classification<T>) -> Result<T, UncertaintyReason> {
    match value {
        Classification::Decided(value) => Ok(value),
        Classification::Uncertain(reason) => Err(reason),
    }
}

/// Keep a refused proof allocation distinct from an interrupted or
/// inconclusive projection, including when a solver returns a raw reason.
pub(crate) fn proof_error(reason: UncertaintyReason) -> CurveError {
    match reason {
        StorageUnavailable => CurveError::StorageUnavailable,
        _ => CurveError::UncertainFiniteCurveProjection { reason },
    }
}

/// Allocate a single immutable owner, with no weak references. A refused
/// allocation drops the supplied value before it can enter any proof cache.
pub(crate) fn share<T>(value: T) -> crate::CurveResult<triomphe::Arc<T>> {
    #[cfg(test)]
    if refuse(Allocation::Owner(std::any::type_name::<T>())) {
        return Err(CurveError::StorageUnavailable);
    }
    triomphe::Arc::try_new(value).map_err(|_| crate::CurveError::StorageUnavailable)
}

/// Share a completed proof component only while work is permitted.
/// Preserve cancellation and allocation refusal on the proof's reason
/// channel. Dropping an unpublished owner releases its contents.
pub(crate) fn proof_owner<T>(value: T) -> Result<triomphe::Arc<T>, UncertaintyReason> {
    crate::policy::curve_result_with_work(|| share(value)).map_err(crate::policy::projection_reason)
}

/// Allocate one standard box without invoking the allocation error handler.
/// Stable Rust lacks `Box::try_new`. The owner uses the global allocator,
/// including when the caller later drops the box through the public API.
/// Zero-sized values require no allocation.
pub(crate) fn boxed<T>(value: T) -> Classification<Box<T>> {
    let layout = std::alloc::Layout::new::<T>();
    if layout.size() == 0 {
        return Classification::Decided(Box::new(value));
    }
    #[cfg(test)]
    if refuse(Allocation::Boxed(std::any::type_name::<T>())) {
        return Classification::Uncertain(StorageUnavailable);
    }
    allocate_slots(1, |_| {
        // SAFETY: the layout is nonzero and exactly matches a Box<T>.
        // A null allocation leaves value owned by this closure. Otherwise
        // initialize the fresh aligned storage once and transfer its sole
        // ownership to Box, which deallocates with the same global layout.
        unsafe {
            let ptr = std::alloc::alloc(layout).cast::<T>();
            if ptr.is_null() {
                return Err(());
            }
            ptr.write(value);
            Ok(Box::from_raw(ptr))
        }
    })
}

/// Reserve all slots before forming any values. An unaddressable element
/// layout and a refused allocation both prevent publication of the result.
pub(crate) fn workspace<T>(len: usize) -> Classification<Vec<T>> {
    #[cfg(test)]
    if refuse(Allocation::Workspace(std::any::type_name::<T>(), len)) {
        return Classification::Uncertain(StorageUnavailable);
    }
    let mut values = Vec::new();
    decided!(reserve(len, |count| values.try_reserve_exact(count)));
    Classification::Decided(values)
}

/// Reserve the known number of slots before evaluating a fallible sequence.
/// Stop at the first error and discard the prefix. Keep growth fallible even
/// if an iterator underestimates its length.
pub(crate) fn collect_exact<T, E>(
    items: impl ExactSizeIterator<Item = Result<T, E>>,
) -> Result<Classification<Vec<T>>, E> {
    let mut values = decided!(workspace(items.len()), Ok);
    for item in items {
        decided!(push(&mut values, item?), Ok);
    }
    Ok(Classification::Decided(values))
}

/// Assemble a complete row of proof values. The first failed element or
/// refused row stops construction and drops any initialized prefix.
/// Check work before reservation and publication, even for an empty row.
pub(crate) fn collect_proof<T>(
    items: impl ExactSizeIterator<Item = Result<T, UncertaintyReason>>,
) -> Result<Vec<T>, UncertaintyReason> {
    match crate::policy::classify_with_work(|| match collect_exact(items) {
        Ok(row) => row,
        Err(reason) => Classification::Uncertain(reason),
    }) {
        Classification::Decided(row) => Ok(row),
        Classification::Uncertain(reason) => Err(reason),
    }
}

/// Move one completed value into a fallibly allocated result list.
/// A refused slot drops the value without publishing an empty list.
pub(crate) fn singleton<T>(value: T) -> Classification<Vec<T>> {
    let mut values = decided!(workspace(1));
    values.push(value);
    Classification::Decided(values)
}

/// Move two results into a row in their original order. Refusing either
/// slot discards both values, including any shared coordinate owners.
pub(crate) fn pair<T>(first: T, second: T) -> Classification<Vec<T>> {
    let mut values = decided!(workspace(2));
    values.push(first);
    values.push(second);
    Classification::Decided(values)
}

/// Admit an entire run before appending its elements. Use spare capacity
/// first. Refused growth leaves the previous entries untouched.
pub(crate) fn reserve_for_append<T>(values: &mut Vec<T>, count: usize) -> Classification<()> {
    if count <= values.capacity() - values.len() {
        return Classification::Decided(());
    }
    #[cfg(test)]
    if refuse(Allocation::Growth(std::any::type_name::<T>())) {
        return Classification::Uncertain(StorageUnavailable);
    }
    reserve(count, |additional| values.try_reserve(additional))
}

/// Transfer a completed batch in order. An empty destination can take
/// the entire buffer. Otherwise reserve before moving any items so a
/// refused allocation leaves the destination intact.
pub(crate) fn append<T>(values: &mut Vec<T>, incoming: Vec<T>) -> Classification<()> {
    if values.is_empty() && incoming.len() > values.capacity() {
        *values = incoming;
    } else {
        decided!(reserve_for_append(values, incoming.len()));
        values.extend(incoming);
    }
    Classification::Decided(())
}

/// Append a value, requesting amortized growth only when the vector is full.
pub(crate) fn push<T>(values: &mut Vec<T>, value: T) -> Classification<()> {
    decided!(reserve_for_append(values, 1));
    values.push(value);
    Classification::Decided(())
}

/// Insert at a certified position (at most the current length). A refused
/// reservation leaves the existing order and all entries untouched.
pub(crate) fn insert<T>(values: &mut Vec<T>, index: usize, value: T) -> Classification<()> {
    decided!(reserve_for_append(values, 1));
    values.insert(index, value);
    Classification::Decided(())
}

/// Initialize one independent default per slot after admitting the entire
/// table. The default itself must require no additional allocation.
pub(crate) fn defaults<T: Default>(len: usize) -> Classification<Vec<T>> {
    let mut values = decided!(workspace(len));
    values.resize_with(len, T::default);
    Classification::Decided(values)
}

/// Run a fallible reservation for the requested additional slots. A failed
/// layout or allocation is a storage refusal. Tests can refuse one request
/// or request cancellation before allocation on the current thread.
pub(crate) fn reserve(
    len: usize,
    allocate: impl FnOnce(usize) -> Result<(), std::collections::TryReserveError>,
) -> Classification<()> {
    allocate_slots(len, allocate)
}

/// Move a nonempty list into its final shared owner. An interrupted
/// operation cannot publish an empty answer or a partially filled slice.
pub(crate) fn shared_events<T>(
    values: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
) -> Classification<Option<triomphe::Arc<[T]>>> {
    decided!(crate::policy::decided_after_work(()));
    let values = values.into_iter();
    if values.len() == 0 {
        return Classification::Decided(None);
    }
    share_slice(values).map(Some)
}

/// Allocate and fill one immutable slice, including its reference count.
/// Only pass trusted, nonpanicking exact iterators over completed values.
/// A refused allocation drops those values before any owner can escape.
pub(crate) fn share_slice<T>(
    values: impl IntoIterator<Item = T, IntoIter: ExactSizeIterator>,
) -> Classification<triomphe::Arc<[T]>> {
    #[cfg(test)]
    if refuse(Allocation::Owner(std::any::type_name::<[T]>())) {
        return Classification::Uncertain(StorageUnavailable);
    }
    let items = values.into_iter();
    let result = allocate_slots(items.len(), |_| {
        triomphe::Arc::try_from_header_and_iter((), items).map(Into::into)
    });
    crate::policy::classification_after_work(result)
}

/// Intercept the requested element count in tests before asking either
/// the vector or the shared owner for storage. Both report failed layouts
/// and allocation refusals on the same classification channel.
fn allocate_slots<T, E>(
    len: usize,
    allocate: impl FnOnce(usize) -> Result<T, E>,
) -> Classification<T> {
    #[cfg(test)]
    if refuse(Allocation::Slots(len)) {
        return Classification::Uncertain(StorageUnavailable);
    }
    match allocate(len) {
        Ok(value) => Classification::Decided(value),
        Err(_) => Classification::Uncertain(StorageUnavailable),
    }
}

pub(crate) use hypersolve::classification::coefficient_storage;

/// Reserve the full slice before cloning the elements.
pub(crate) fn copy<T: Clone>(values: &[T]) -> Classification<Vec<T>> {
    let mut result = decided!(workspace(values.len()));
    result.extend_from_slice(values);
    Classification::Decided(result)
}

/// Copy the outer grid and each coefficient row without normalizing it.
/// Empty rows, explicit zero coefficients and the original pole factors
/// survive. A refusal drops all rows copied so far. Scalar internals have
/// their own allocation requirements.
pub(crate) fn copy_bivariate(
    polynomial: &hypersolve::BivariatePolynomial,
) -> Classification<hypersolve::BivariatePolynomial> {
    bivariate_rows(polynomial.coefficients.iter().map(Vec::as_slice))
}

/// Copy a power basis in ascending row order. Reserve each ragged row
/// separately so even a refused one-coefficient weight stops the query.
pub(crate) fn bivariate_rows<'a>(
    coefficients: impl ExactSizeIterator<Item = &'a [hyperreal::Real]>,
) -> Classification<hypersolve::BivariatePolynomial> {
    let mut rows = decided!(workspace(coefficients.len()));
    for row in coefficients {
        decided!(push(&mut rows, decided!(copy(row))));
    }
    Classification::Decided(hypersolve::BivariatePolynomial::new(rows))
}

/// Embed a single-variable power basis as the first variable of
/// a bivariate grid, preserving every stored coefficient.
pub(crate) fn first_variable(
    coefficients: &[hyperreal::Real],
) -> Classification<hypersolve::BivariatePolynomial> {
    bivariate_rows(coefficients.iter().map(std::slice::from_ref))
}

/// Exact x or y coordinate in the original bivariate chart, including
/// its zero constant term. A refused row leaves no partial coordinate.
pub(crate) fn coordinate_grid(
    axis: crate::Axis2,
) -> Classification<hypersolve::BivariatePolynomial> {
    let powers = [hyperreal::Real::zero(), hyperreal::Real::one()];
    match axis {
        crate::Axis2::X => first_variable(&powers),
        crate::Axis2::Y => bivariate_rows(std::iter::once(powers.as_slice())),
    }
}

/// The polynomial ax + by + c in ascending x rows and y columns.
/// Keep zero coefficients so the original chart shape survives replay.
pub(crate) fn affine_grid(
    a: &hyperreal::Real,
    b: &hyperreal::Real,
    c: &hyperreal::Real,
) -> Classification<hypersolve::BivariatePolynomial> {
    bivariate_rows([&[c.clone(), b.clone()][..], std::slice::from_ref(a)].into_iter())
}

/// Substitute three first-variable grids at a common degree and recover
/// the resulting column. Reject a residual second variable unless all
/// its positive powers are known zeros. Poll work before publication.
pub(crate) fn compose_column(
    polynomial: &hypersolve::BivariatePolynomial,
    [x, y, w]: [&hypersolve::BivariatePolynomial; 3],
    degree: usize,
) -> Classification<Vec<hyperreal::Real>> {
    let image = decided!(polynomial.compose_homogeneous(x, y, w, degree));
    let mut coefficients = decided!(workspace(image.coefficients.len()));
    for row in image.coefficients {
        if row.iter().skip(1).any(|c| !c.definitely_zero()) {
            return Classification::Uncertain(crate::UncertaintyReason::Unsupported);
        }
        coefficients.push(row.into_iter().next().unwrap_or_else(hyperreal::Real::zero));
    }
    crate::policy::decided_after_work(coefficients)
}

/// Keep a shared owner distinct from a one-element collection so a
/// targeted fault cannot intercept an unrelated reservation first.
#[cfg(test)]
#[derive(PartialEq)]
enum Allocation {
    /// Reserve or grow a collection.
    Slots(
        /// Requested element count, independent of element size.
        usize,
    ),
    /// Reserve a fresh vector of a particular element type and length.
    Workspace(
        /// Local element type name, used only for matching in this process.
        &'static str,
        /// Number of slots requested before insertion.
        usize,
    ),
    /// Grow an existing vector when spare capacity is insufficient.
    Growth(
        /// Element type name in the current test binary.
        &'static str,
    ),
    /// Give a nonzero value its own heap allocation.
    Boxed(
        /// Pointee type name in this test binary.
        &'static str,
    ),
    /// Publish one immutable shared value or slice.
    Owner(
        /// Diagnostic type name used only within this test binary.
        &'static str,
    ),
}

/// Apply the pending test fault only to the selected allocation.
/// Cancellation signals the token and allows allocation to complete.
#[cfg(test)]
fn refuse(target: Allocation) -> bool {
    if let Some(mut request) = INTERRUPT.take() {
        if request.target != target {
            INTERRUPT.set(Some(request));
        } else if request.skip != 0 {
            request.skip -= 1;
            INTERRUPT.set(Some(request));
        } else if let Some(token) = request.cancel {
            token.cancel();
        } else {
            return true;
        }
    }
    false
}

/// A single pending interruption for a test of fallible storage.
#[cfg(test)]
struct WorkspaceInterrupt {
    /// Allocation class selected by the test.
    target: Allocation,
    /// Let this many matching requests proceed before intervening.
    skip: usize,
    /// Signal this token or refuse storage when absent.
    cancel: Option<crate::CancellationToken>,
}

#[cfg(test)]
thread_local! {
    /// Only the calling test thread observes the pending request.
    static INTERRUPT: std::cell::Cell<Option<WorkspaceInterrupt>> =
        const { std::cell::Cell::new(None) };
}

/// Skip the given number of reservations of this length. Deny the next one and require the query to
/// reach it. Subsequent reservations, including retries, remain available.
#[cfg(test)]
pub(crate) fn with_refused_workspace<T>(len: usize, skip: usize, query: impl FnOnce() -> T) -> T {
    interrupt_workspace(len, skip, None, query)
}

/// Reject the next nonzero box of this type without disturbing vector
/// reservations or shared owners of the same type.
#[cfg(test)]
pub(crate) fn refuse_box_for<T, R>(query: impl FnOnce() -> R) -> R {
    interrupt(
        Allocation::Boxed(std::any::type_name::<T>()),
        0,
        None,
        query,
    )
}

/// Refuse the first workspace with this element type and slot count.
/// A workspace of the same length for another element type cannot
/// consume the fault. The selector does not distinguish callers that
/// request identical workspaces.
#[cfg(test)]
pub(crate) fn refuse_workspace_for<T, R>(len: usize, query: impl FnOnce() -> R) -> R {
    interrupt_workspace_for::<T, _>(len, 0, None, query)
}

/// Skip a specified number of matching typed rows, then refuse the next
/// reservation or signal cancellation while allowing that allocation.
/// Unrelated element types with the same row length do not count.
#[cfg(test)]
pub(crate) fn interrupt_workspace_for<T, R>(
    len: usize,
    skip: usize,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> R,
) -> R {
    interrupt(
        Allocation::Workspace(std::any::type_name::<T>(), len),
        skip,
        cancel,
        query,
    )
}

/// At one matching reservation, either signal cancellation and let the
/// allocation proceed, or refuse the allocation when no token is supplied.
#[cfg(test)]
pub(crate) fn interrupt_workspace<T>(
    len: usize,
    skip: usize,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> T,
) -> T {
    interrupt(Allocation::Slots(len), skip, cancel, query)
}

/// Interrupt one amortized growth request for this element type.
/// Insertion into spare capacity leaves the pending fault untouched.
#[cfg(test)]
pub(crate) fn interrupt_growth<T, R>(
    skip: usize,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> R,
) -> R {
    interrupt(
        Allocation::Growth(std::any::type_name::<T>()),
        skip,
        cancel,
        query,
    )
}

/// Deny or cancel a shared value or slice of the selected type. The type name
/// distinguishes the owners in this test binary and is never persisted.
#[cfg(test)]
pub(crate) fn interrupt_owner<T: ?Sized, R>(
    skip: usize,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> R,
) -> R {
    interrupt(
        Allocation::Owner(std::any::type_name::<T>()),
        skip,
        cancel,
        query,
    )
}

/// Remove a pending fault if a query unwinds before reaching its target.
#[cfg(test)]
struct InterruptScope<'a, T> {
    /// The active test thread's pending workspace, corner or allocator probe.
    slot: &'a std::cell::Cell<Option<T>>,
}

#[cfg(test)]
impl<T> Drop for InterruptScope<'_, T> {
    /// Leave the next query on this thread free of the previous fault.
    fn drop(&mut self) {
        self.slot.take();
    }
}

/// Arm one test probe for the duration of a callback. Return the result
/// and any unconsumed request so the caller can check a refusal or read
/// a count. Reject nesting on the same occupied slot without changing
/// the outer target. Independent slots can cooperate in one query.
#[cfg(test)]
pub(crate) fn with_allocation_probe<T: 'static, R>(
    key: &'static std::thread::LocalKey<std::cell::Cell<Option<T>>>,
    request: T,
    query: impl FnOnce() -> R,
) -> (R, Option<T>) {
    key.with(|slot| {
        if let Some(outer) = slot.replace(Some(request)) {
            slot.set(Some(outer));
            panic!("an allocation probe is already pending");
        }
        let _scope = InterruptScope { slot };
        (query(), slot.take())
    })
}

/// Require the query to reach the specified allocation on this thread.
/// Reject a second pending fault without disarming the first one.
#[cfg(test)]
fn interrupt<T>(
    target: Allocation,
    skip: usize,
    cancel: Option<crate::CancellationToken>,
    query: impl FnOnce() -> T,
) -> T {
    let request = WorkspaceInterrupt {
        target,
        skip,
        cancel,
    };
    let (value, pending) = with_allocation_probe(&INTERRUPT, request, query);
    assert!(pending.is_none(), "query missed the intended reservation");
    value
}

/// A caught panic before allocation must not leak a fault into a later
/// query. Rejecting a nested request must leave the outer one armed.
#[cfg(all(test, panic = "unwind"))]
#[test]
fn workspace_fault_scope_survives_unwinding() {
    use std::panic::catch_unwind;
    let aborted = catch_unwind(|| {
        refuse_workspace_for::<u8, _>(1, || panic!("before reservation"));
    });
    assert!(aborted.is_err());
    assert!(matches!(workspace::<u8>(1), Classification::Decided(_)));
    let refused = refuse_workspace_for::<u8, _>(1, || {
        let nested = catch_unwind(|| with_refused_workspace(2, 0, || workspace::<u16>(2)));
        assert!(nested.is_err());
        assert!(matches!(workspace::<u16>(2), Classification::Decided(_)));
        workspace::<u8>(1)
    });
    assert_eq!(refused, Classification::Uncertain(StorageUnavailable));
    assert!(matches!(workspace::<u8>(1), Classification::Decided(_)));
}

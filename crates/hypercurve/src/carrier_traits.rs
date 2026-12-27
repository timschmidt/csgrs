/// Check each field of a concrete carrier here so a caller can prove the
/// bounds without traversing every nested source, cache and replay record.
/// The recursive graph otherwise exceeds the default compiler recursion
/// limit even for a worker that only returns an intersection report.
///
/// A recursive source can refer back to the carrier. The check still
/// visits its other fields, including the data behind shared pointers.
///
/// ```
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Chain(Option<std::sync::Arc<Chain>>);
/// carrier_traits!(Chain { 0: source });
/// fn main() {}
/// ```
///
/// Adding a field requires updating the proof, even for a harmless field.
///
/// ```compile_fail
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Point { data: i32, index: usize }
/// carrier_traits!(Point { data });
/// fn main() {}
/// ```
///
/// A thread-local owner anywhere in the recursive data prevents transfer.
///
/// ```compile_fail,E0277
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Chain { source: Option<std::sync::Arc<Chain>>, cache: std::rc::Rc<()> }
/// carrier_traits!(Chain { source, cache });
/// fn main() {}
/// ```
///
/// Transfer and sharing must each hold. A lock guard must stay on the
/// locking thread, even when the value it dereferences is transferable.
///
/// ```compile_fail,E0277
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Locked(std::sync::MutexGuard<'static, ()>);
/// carrier_traits!(Locked { 0: guard });
/// fn main() {}
/// ```
///
/// A single-consumer receiver can move to a worker but cannot be shared.
///
/// ```compile_fail,E0277
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Mailbox { input: std::sync::mpsc::Receiver<()> }
/// carrier_traits!(Mailbox { input });
/// fn main() {}
/// ```
///
/// An exclusive borrow can cross threads but cannot cross an unwind boundary.
///
/// ```compile_fail,E0277
/// # include!(concat!(env!("CARGO_MANIFEST_DIR"), "/src/carrier_traits.rs"));
/// struct Slot(&'static mut usize);
/// carrier_traits!(Slot { 0: value });
/// fn main() {}
/// ```
macro_rules! carrier_traits {
    ($carrier:ident { $($field:ident),+ $(,)? }) => {
        carrier_traits!($carrier { $($field: $field),+ });
    };
    ($carrier:ident { $($key:tt : $field:ident),+ $(,)? }) => {
        // An exhaustive pattern binds every field by reference. Inference
        // checks its actual type, including any interior mutability.
        const _: fn(&$carrier) = |&$carrier { $($key: ref $field),+ }| {
            /// Require the same four bounds Rust derives structurally.
            fn check<T>(_: &T)
            where
                T: ::core::marker::Send
                    + ::core::marker::Sync
                    + ::core::panic::UnwindSafe
                    + ::core::panic::RefUnwindSafe,
            {
            }
            $(check($field);)+
        };

        // SAFETY: every field is Send, as checked above. Moving the complete
        // carrier transfers exactly those fields together.
        unsafe impl ::core::marker::Send for $carrier {}
        // SAFETY: the same check requires Sync for each field, including
        // every shared owner and its interior caches.
        unsafe impl ::core::marker::Sync for $carrier {}
        impl ::core::panic::UnwindSafe for $carrier {}
        impl ::core::panic::RefUnwindSafe for $carrier {}
    };
}

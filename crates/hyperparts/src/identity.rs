//! Stable identifiers for the part graph.

use crate::{PartsError, PartsResult};

/// Generate a distinct ordered string key with exact, case-sensitive identity.
macro_rules! id_type {
    ($name:ident, $role:literal) => {
        #[doc = $role]
        #[derive(Clone, Debug, Eq, Hash, Ord, PartialEq, PartialOrd)]
        pub struct $name(
            /// Original identifier spelling, including whitespace and case.
            String,
        );

        /// Construct the typed key or borrow its original text.
        impl $name {
            /// Reject empty text with [`PartsError::EmptyIdentifier`]. Preserve every other spelling.
            pub fn new(value: impl Into<String>) -> PartsResult<Self> {
                let value = value.into();
                if value.is_empty() {
                    return Err(PartsError::EmptyIdentifier);
                }
                Ok(Self(value))
            }

            /// Returns the id text.
            pub fn as_str(&self) -> &str {
                &self.0
            }
        }
    };
}

id_type!(PartId, "Stable key for a part family in the graph.");
id_type!(VariantId, "Key selecting a variant within one family.");
id_type!(
    RevisionId,
    "Source revision identifier attached to a variant."
);
id_type!(TerminalId, "Key selecting a terminal within one variant.");
id_type!(
    ManufacturerPartNumber,
    "Manufacturer-assigned part number on a procurement record."
);
id_type!(
    InternalPartNumber,
    "Part number in the consuming organization’s catalog."
);
id_type!(
    SupplierSku,
    "Supplier-specific stock identifier for a procurement offer."
);

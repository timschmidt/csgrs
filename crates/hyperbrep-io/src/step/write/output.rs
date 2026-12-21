//! Shared output buffer and physical record limits for faceted and advanced STEP writers.

use super::{WriteError, WriteErrorKind, WriteLimits, WriteResource, error::Site, number};
use hyperbrep::Real;
use std::borrow::Cow;

/// Partial exchange owned by one export attempt. Public writers release the text only after
/// every body succeeds.
pub(super) struct Output {
    /// ASCII exchange prefix accumulated by admitted writes.
    pub text: String,
    /// Current body occurrence and native entity for diagnostics.
    pub site: Site,
    /// Caller-selected ceilings shared across the output operation.
    pub limits: WriteLimits,
    /// Count of charged DATA definitions, also the last assigned ID.
    entities: usize,
    /// Total directed segment occurrences charged across the selection.
    edge_uses: usize,
}
impl Output {
    /// Start with empty text and zero entity and segment counts at the global site.
    pub fn new(limits: WriteLimits) -> Self {
        Self {
            text: String::new(),
            site: Site::default(),
            limits,
            entities: 0,
            edge_uses: 0,
        }
    }
    /// Check the cumulative byte count and reserve capacity before appending one complete
    /// fragment.
    pub fn put(&mut self, text: &str) -> Result<(), WriteError> {
        let size = self.text.len().checked_add(text.len()).ok_or_else(|| {
            self.site.error(WriteErrorKind::Limit {
                resource: WriteResource::OutputBytes,
                limit: self.limits.output_bytes,
                observed: usize::MAX,
            })
        })?;
        self.site
            .check(WriteResource::OutputBytes, size, self.limits.output_bytes)?;
        self.text
            .try_reserve(text.len())
            .map_err(|_| self.site.error(WriteErrorKind::Allocation))?;
        self.text.push_str(text);
        Ok(())
    }
    /// Charge and assign the next ID, then write the name and parenthesized attributes.
    /// Attribute errors propagate with the partial text still private.
    pub fn entity(
        &mut self,
        name: &str,
        attributes: impl FnOnce(&mut Self) -> Result<(), WriteError>,
    ) -> Result<u64, WriteError> {
        let count = self.entities.checked_add(1).ok_or_else(|| {
            self.site.error(WriteErrorKind::Limit {
                resource: WriteResource::Entities,
                limit: self.limits.entities,
                observed: usize::MAX,
            })
        })?;
        self.site
            .check(WriteResource::Entities, count, self.limits.entities)?;
        let id = u64::try_from(count).map_err(|_| {
            self.site
                .error(WriteErrorKind::Invalid("STEP entity ID exceeds u64"))
        })?;
        self.entities = count;
        self.reference(id)?;
        self.put("=")?;
        self.put(name)?;
        self.put("(")?;
        attributes(self)?;
        self.put(");\n")?;
        Ok(id)
    }
    /// Emit the supplied identifier as an octothorpe and unsigned decimal digits.
    pub fn reference(&mut self, id: u64) -> Result<(), WriteError> {
        self.put("#")?;
        self.put(&id.to_string())
    }
    /// One complex entity instance; all components share one charged ID.
    pub fn complex_entity(
        &mut self,
        components: impl FnOnce(&mut Self) -> Result<(), WriteError>,
    ) -> Result<u64, WriteError> {
        self.entity("", components)
    }
    /// Emit a parenthesized list of instance references in the order supplied.
    pub fn references(&mut self, ids: &[u64]) -> Result<(), WriteError> {
        self.put("(")?;
        for (index, id) in ids.iter().enumerate() {
            if index > 0 {
                self.put(",")?;
            }
            self.reference(*id)?;
        }
        self.put(")")
    }
    /// Borrow a stored ratio or recover one from a defined native geometric value.
    /// Check the stored width before any reduction, or the recovered width after
    /// recognition. The bit allowance does not bound the recognition work.
    /// A declined proof supplies no evidence of irrationality.
    pub fn rational<'a>(&self, value: &'a Real) -> Result<Cow<'a, Real>, WriteError> {
        let value = if value.exact_rational_ref().is_some() {
            Cow::Borrowed(value)
        } else {
            let ratio = value
                .exact_rational_normal_form()
                .ok_or_else(|| self.site.error(WriteErrorKind::NonRational))?;
            Cow::Owned(Real::new(ratio))
        };
        number::exact(&value, &self.limits, self.site)?;
        Ok(value)
    }
    /// Obtain an admitted exact decimal encoding before appending the token.
    pub fn number(&mut self, value: &Real) -> Result<(), WriteError> {
        let text = number::decimal(value, &self.limits, self.site)?;
        self.put(&text)
    }
    /// Enclose the text in apostrophes and encode quotes, backslashes, controls and Unicode.
    /// Check the 32,769-byte physical string limit including delimiters and the total output
    /// allowance.
    pub fn string(&mut self, text: &str) -> Result<(), WriteError> {
        self.site.check(
            WriteResource::StringBytes,
            text.len().saturating_add(2),
            32_769,
        )?;
        if text
            .bytes()
            .all(|byte| (b' '..=b'~').contains(&byte) && byte != b'\'' && byte != b'\\')
        {
            self.put("'")?;
            self.put(text)?;
            return self.put("'");
        }
        let start = self.text.len();
        self.put("'")?;
        for character in text.chars() {
            let encoded = match character {
                '\'' => String::from("''"),
                '\\' => String::from("\\\\"),
                ' '..='~' => character.to_string(),
                '\0'..='\u{1f}' | '\u{7f}' => format!("\\X\\{:02X}", character as u32),
                '\u{80}'..='\u{ffff}' => format!("\\X2\\{:04X}\\X0\\", character as u32),
                _ => format!("\\X4\\{:08X}\\X0\\", character as u32),
            };
            let observed = (self.text.len() - start)
                .saturating_add(encoded.len())
                .saturating_add(1);
            self.site
                .check(WriteResource::StringBytes, observed, 32_769)?;
            self.put(&encoded)?;
        }
        self.put("'")
    }
    /// Charge one directed boundary occurrence before adding its geometry to the output.
    pub fn segment(&mut self) -> Result<(), WriteError> {
        let count = self.edge_uses.checked_add(1).ok_or_else(|| {
            self.site.error(WriteErrorKind::Limit {
                resource: WriteResource::EdgeUses,
                limit: self.limits.edge_uses,
                observed: usize::MAX,
            })
        })?;
        self.site
            .check(WriteResource::EdgeUses, count, self.limits.edge_uses)?;
        self.edge_uses = count;
        Ok(())
    }
}

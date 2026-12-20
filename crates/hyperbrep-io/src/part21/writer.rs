//! Serialize flat Part 21 syntax in source order while bounding the returned text.

use super::*;
use error::{check, push};

/// Buffer and reusable traversal state for one deterministic serialization.
struct Output {
    /// UTF-8 prefix built so far, discarded on failure.
    text: String,
    /// Inclusive maximum number of bytes in the returned string.
    limit: usize,
    /// For each open container, store its exclusive subtree end and whether a preceding child
    /// needs a comma before the next.
    frames: Vec<(usize, bool)>,
}
impl Output {
    /// Check the new byte count before reserving and appending a fragment.
    fn add(&mut self, text: &str) -> Result<(), Error> {
        let observed = self.text.len().saturating_add(text.len());
        check(Resource::OutputBytes, observed, self.limit, 0)?;
        self.text
            .try_reserve(text.len())
            .map_err(|_| Error::new(0, ErrorKind::Allocation))?;
        self.text.push_str(text);
        Ok(())
    }
}

/// Emit one preorder subtree with an explicit stack. Copy primitive tokens from the source span
/// and regenerate container punctuation.
fn value(exchange: &Exchange<'_>, index: usize, out: &mut Output) -> Result<(), Error> {
    let mut index = index;
    debug_assert!(out.frames.is_empty());
    loop {
        if let Some(&(end, _)) = out.frames.last() {
            if index == end {
                out.add(")")?;
                out.frames.pop();
                if out.frames.is_empty() {
                    break;
                }
                continue;
            }
            let parent = out.frames.last_mut().expect("nonempty frame stack");
            let comma = std::mem::replace(&mut parent.1, true);
            if comma {
                out.add(",")?;
            }
        }
        let node = &exchange.nodes[index];
        match node.kind {
            ValueKind::Aggregate | ValueKind::Typed(_) => {
                if let ValueKind::Typed(name) = node.kind {
                    out.add(name)?;
                }
                out.add("(")?;
                push(&mut out.frames, (node.end, false), node.span.start)?;
            }
            _ => {
                out.add(&exchange.source[node.span.clone()])?;
            }
        }
        index += 1;
        if out.frames.is_empty() {
            break;
        }
    }
    Ok(())
}
/// Emit the original record keyword and its argument list. The enclosing construct emits any
/// terminator.
fn record(exchange: &Exchange<'_>, record: &RecordData<'_>, out: &mut Output) -> Result<(), Error> {
    out.add(record.name)?;
    value(exchange, record.arguments, out)
}
/// Emit all headers, section parameters and instance definitions, including the original ID
/// spellings. Return the string only after writing the closing envelope.
pub(super) fn write(exchange: &Exchange<'_>, limit: usize) -> Result<String, Error> {
    let mut out = Output {
        text: String::new(),
        limit,
        frames: Vec::new(),
    };
    out.add("ISO-10303-21;\nHEADER;\n")?;
    for item in &exchange.records[..exchange.header_count] {
        record(exchange, item, &mut out)?;
        out.add(";\n")?;
    }
    out.add("ENDSEC;\n")?;
    for section in &exchange.sections {
        out.add("DATA")?;
        if let SectionDeclaration::Parameters { root } = section.declaration {
            value(exchange, root, &mut out)?;
        }
        out.add(";\n")?;
        for entity in &exchange.entities[section.entities.clone()] {
            // Reuse the original ID token, avoiding an intermediate format allocation.
            let token = &exchange.source[entity.span.clone()];
            let length = 1 + token[1..].bytes().take_while(u8::is_ascii_digit).count();
            out.add(&token[..length])?;
            out.add("=")?;
            if entity.complex {
                out.add("(")?;
            }
            for component in &exchange.records[entity.components.clone()] {
                record(exchange, component, &mut out)?;
            }
            if entity.complex {
                out.add(")")?;
            }
            out.add(";\n")?;
        }
        out.add("ENDSEC;\n")?;
    }
    out.add("END-ISO-10303-21;\n")?;
    Ok(out.text)
}

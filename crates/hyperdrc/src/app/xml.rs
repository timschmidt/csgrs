//! Common XML event checks for SVG, IPC-2581 and workbook sidecars. Consumers
//! choose the element vocabulary. No external resources are loaded.
//! The scanner retains namespace and nesting state and checks duplicate
//! attributes. It does not validate a DTD, schema or every XML grammar rule.

use anyhow::{Context, Result, bail, ensure};
use quick_xml::{XmlVersion, events::Event, name::Namespace, reader::NsReader};
use std::borrow::Cow;

/// A provisional count or markup inventory, discarded on any scan failure.
pub(super) trait Inventory: Default {
    /// Visit a start or empty tag. Return whether its attributes should
    /// contribute to this inventory. Unselected tags are still checked.
    fn element(&mut self, root: bool, namespace: Option<&str>, name: &str) -> Result<bool>;

    /// Visit a selected tag's normalized attribute, excluding namespace
    /// declarations. Unprefixed attributes have no namespace.
    fn attribute(
        &mut self,
        _root: bool,
        _namespace: Option<&str>,
        _key: &str,
        _value: Cow<'_, str>,
    ) {
    }

    /// Finish a paired or empty element, including tags whose attributes
    /// were not selected. Flat inventories need no nesting state.
    fn end(&mut self) {}
}

/// Check XML character ranges after decoding a reference. XML 1.1
/// allows additional controls by reference only.
fn character(ch: char, version: XmlVersion) -> bool {
    match ch {
        '\0' | '\u{fffe}' | '\u{ffff}' => false,
        '\t' | '\n' | '\r' => true,
        '\u{1}'..='\u{1f}' => matches!(version, XmlVersion::Explicit1_1),
        _ => true,
    }
}

/// Inspect every declaration field. The version accessor itself checks
/// only the first pseudo-attribute. The input has already passed UTF-8
/// decoding, so no declared encoding can trigger transcoding here.
fn declaration_version(decl: &quick_xml::events::BytesDecl<'_>) -> Result<XmlVersion> {
    let version = decl.xml_version()?;
    let mut standalone = false;
    for field in quick_xml::events::attributes::Attributes::new(decl.as_ref(), 3) {
        let field = field?;
        match field.key.as_ref() {
            "version" => {}
            "encoding" if !standalone => {
                let encoding = field.value.as_ref();
                ensure!(
                    encoding.starts_with(|c: char| c.is_ascii_alphabetic())
                        && encoding
                            .bytes()
                            .all(|c| c.is_ascii_alphanumeric() || matches!(c, b'.' | b'_' | b'-')),
                    "invalid XML encoding name"
                );
            }
            "standalone" if matches!(field.value.as_ref(), "yes" | "no") => standalone = true,
            _ => bail!("invalid XML declaration field {}", field.key.as_ref()),
        }
    }
    Ok(version)
}

/// Read a complete UTF-8 document. On failure point to the first line
/// of the rejected event, or the EOF line for an unclosed root. A BOM
/// is separate from the declaration. Line numbers count LF boundaries.
pub(super) fn scan<T: Inventory>(text: &str) -> Result<T, (usize, anyhow::Error)> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut start = 0;
    read(text, &mut start).map_err(|error| {
        let line = text.as_bytes()[..start.min(text.len())]
            .iter()
            .filter(|&&b| b == b'\n')
            .count()
            + 1;
        (line, error)
    })
}

/// Enforce one complete document element and reject malformed or
/// duplicate attributes, unknown namespace prefixes and unresolved
/// references, including in elements ignored by the inventory.
fn read<T: Inventory>(text: &str, start: &mut usize) -> Result<T> {
    let mut summary = T::default();
    let mut reader = NsReader::from_str(text);
    reader.config_mut().check_comments = true;
    let mut version = XmlVersion::default();
    let mut root_seen = false;
    let mut doctype = false;
    let mut depth = 0usize;
    loop {
        *start = reader.buffer_position() as usize;
        let event = reader.read_event()?;
        let raw = text
            .get(*start..reader.buffer_position() as usize)
            .context("invalid XML event boundary")?;
        ensure!(
            raw.chars().all(|c| character(c, XmlVersion::Implicit1_0)
                && !(matches!(version, XmlVersion::Explicit1_1)
                    && matches!(c,'\u{7f}'..='\u{84}'|'\u{86}'..='\u{9f}'))),
            "invalid literal XML character"
        );
        let opens = matches!(event, Event::Start(_));
        match event {
            Event::Start(element) | Event::Empty(element) => {
                let root = depth == 0;
                let (namespace, name) = reader.resolver().resolve_element(element.name());
                let namespace = Option::<Namespace>::try_from(namespace)?;
                if root {
                    ensure!(!root_seen, "multiple document elements");
                    root_seen = true;
                }
                let selected = summary.element(root, namespace.map(|n| n.0), name.as_ref())?;
                depth += usize::from(opens);
                let mut qualified = std::collections::BTreeSet::new();
                for attr in element.attributes() {
                    let attr = attr?;
                    ensure!(!attr.value.contains('<'), "literal < in attribute value");
                    let value = attr.normalized_value(version)?;
                    ensure!(
                        value.chars().all(|ch| character(ch, version)),
                        "invalid XML attribute character"
                    );
                    if attr.key.as_namespace_binding().is_some() {
                        continue;
                    }
                    let (ns, key) = reader.resolver().resolve_attribute(attr.key);
                    let ns = Option::<Namespace>::try_from(ns)?;
                    if let Some(ns) = ns {
                        ensure!(
                            qualified.insert((ns, key)),
                            "duplicate namespaced attribute {}",
                            attr.key.as_ref()
                        );
                    }
                    if selected {
                        summary.attribute(root, ns.map(|n| n.0), key.as_ref(), value);
                    }
                }
                if !opens {
                    summary.end();
                }
            }
            Event::End(_) => {
                depth = depth.checked_sub(1).context("unexpected closing tag")?;
                summary.end();
            }
            Event::Text(value) => {
                ensure!(!value.contains("]]>"), "unexpected CDATA terminator");
                ensure!(
                    depth != 0
                        || value
                            .bytes()
                            .all(|b| matches!(b, b' ' | b'\t' | b'\n' | b'\r')),
                    "text outside root"
                );
            }
            Event::CData(_) if depth == 0 => bail!("CDATA outside root"),
            Event::GeneralRef(reference) => {
                ensure!(depth != 0, "reference outside root");
                if let Some(ch) = reference.resolve_char_ref()? {
                    ensure!(character(ch, version), "invalid XML character reference");
                } else {
                    ensure!(
                        quick_xml::escape::resolve_xml_entity(&reference).is_some(),
                        "unsupported XML entity"
                    );
                }
            }
            Event::Decl(declaration) => {
                ensure!(*start == 0, "misplaced XML declaration");
                version = declaration_version(&declaration)?;
            }
            Event::DocType(_) => {
                ensure!(!root_seen && !doctype, "misplaced document type");
                doctype = true;
            }
            Event::Eof => {
                ensure!(
                    root_seen && depth == 0,
                    "missing or unclosed document element"
                );
                return Ok(summary);
            }
            _ => {}
        }
    }
}

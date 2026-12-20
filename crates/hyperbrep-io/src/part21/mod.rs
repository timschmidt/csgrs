//! Bounded ISO 10303-21 syntax with borrowed lexemes and flat parameter storage.
//!
//! HEADER records, one or more DATA sections, simple/complex instances,
//! aggregates and typed parameters are supported. ANCHOR, REFERENCE,
//! SIGNATURE, scopes and value-instance references return typed blockers.
//! No EXPRESS schema or geometry validity is inferred from syntax success.

use std::ops::Range;

mod error;
mod lexer;
mod number;
mod parser;
mod writer;

/// Locates a syntax, conversion or storage failure at its reported byte offset.
///
pub use error::Error;
/// Distinguishes malformed input from unsupported syntax and resource refusals.
///
pub use error::ErrorKind;
/// Identifies the counted quantity for a Part 21 limit, including numeric expansion.
///
pub use error::Resource;
/// Borrows the original token until the caller requests exact rational conversion.
///
pub use number::Number;
/// Limits significand digits and absolute exponent even when the value is zero.
///
pub use number::NumberLimits;

/// Explicit syntax admission limits. All allowances are inclusive.
#[derive(Clone, Copy, Debug)]
pub struct ReadLimits {
    /// Complete input bytes, checked before UTF-8 decoding.
    pub input_bytes: usize,
    /// Tokens, including punctuation but excluding comments and whitespace.
    pub tokens: usize,
    /// Maximum bytes in any token, including quotes and other delimiters.
    pub token_bytes: usize,
    /// Simultaneously open lists/typed parameters, including record arguments.
    pub nesting_depth: usize,
    /// Total parameter nodes, including list and typed wrappers.
    pub values: usize,
    /// Header records and simple components of entity instances.
    pub records: usize,
    /// Total entity instances across all sections.
    pub entities: usize,
    /// DATA sections.
    pub sections: usize,
}
impl Default for ReadLimits {
    /// Set independent caps on input, tokens, flat storage and nesting for a single parse.
    fn default() -> Self {
        Self {
            input_bytes: 64 * 1024 * 1024,
            tokens: 4_000_000,
            token_bytes: 1024 * 1024,
            nesting_depth: 256,
            values: 1_000_000,
            records: 250_000,
            entities: 100_000,
            sections: 256,
        }
    }
}

/// Parameter syntax, preserving numeric and encoded-string spellings.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum ValueKind<'a> {
    /// Arbitrarily long signed integer lexeme.
    Integer(
        /// Validated integer spelling borrowed from the input.
        Number<'a>,
    ),
    /// Decimal/exponent lexeme, with no binary floating-point conversion.
    Real(
        /// Validated decimal spelling with an optional signed exponent.
        Number<'a>,
    ),
    /// Entire quoted string token, including apostrophe/control escapes.
    String(
        /// Raw quoted token, before STEP text decoding.
        &'a str,
    ),
    /// Entire quoted binary token, including its checked leading-zero padding.
    Binary(
        /// Raw quoted padding count and hexadecimal payload.
        &'a str,
    ),
    /// Enumeration name, without dots; `.T.`, `.F.` and `.U.` are preserved.
    Enumeration(
        /// Name between the delimiting dots.
        &'a str,
    ),
    /// Nonzero numeric entity identifier. Forward references remain valid syntax.
    Reference(
        /// Target instance number, which may be undefined in this exchange.
        u64,
    ),
    /// `$`: unspecified value.
    Omitted,
    /// `*`: derived attribute placeholder.
    Derived,
    /// A possibly empty aggregate.
    Aggregate,
    /// A named typed parameter containing exactly one child value.
    Typed(
        /// Type keyword introducing the single enclosed parameter.
        &'a str,
    ),
}

/// One preorder value with an exclusive subtree end for constant-time sibling traversal.
#[derive(Clone, Debug)]
struct Node<'a> {
    /// Borrowed token contents or the category of a container.
    kind: ValueKind<'a>,
    /// Half-open input byte range, including the closing delimiter of a complete container.
    span: Range<usize>,
    /// Index of the next sibling or the first value after the enclosing subtree.
    end: usize,
}

/// A named component or header record whose argument list lives in the value arena.
#[derive(Clone, Debug)]
struct RecordData<'a> {
    /// Keyword spelling borrowed from the source token.
    name: &'a str,
    /// Index of the aggregate holding this record’s immediate arguments.
    arguments: usize,
}
/// One instance definition in input order, potentially comprising several component records.
#[derive(Clone, Debug)]
struct EntityData {
    /// Nonzero numeric instance identifier shared by its reference tokens.
    id: u64,
    /// Half-open range of component records in input order.
    components: Range<usize>,
    /// Whether the component records appeared inside complex-instance parentheses.
    complex: bool,
    /// Byte range from the ID token through the terminating semicolon.
    span: Range<usize>,
}
/// Retain a location for bare DATA without allocating a synthetic argument node.
#[derive(Clone, Copy, Debug)]
enum SectionDeclaration {
    /// No parameter list follows DATA.
    Bare {
        /// First byte of the DATA keyword.
        offset: usize,
    },
    /// An explicit list follows DATA, even if empty.
    Parameters {
        /// Root aggregate in the parameter arena.
        root: usize,
    },
}
/// A DATA section with optional arguments and a contiguous range of instances.
#[derive(Clone, Debug)]
struct SectionData {
    /// Bare keyword position or the section's argument list.
    declaration: SectionDeclaration,
    /// Half-open range of entity occurrences in this section.
    entities: Range<usize>,
}

/// A simple record scoped to the exchange that owns its parameters.
#[derive(Clone, Copy)]
pub struct Record<'e, 'a> {
    /// Borrowed owner that gives the stored index its meaning.
    exchange: &'e Exchange<'a>,
    /// Position in the owning exchange’s record table.
    index: usize,
}
impl<'e, 'a> Record<'e, 'a> {
    /// Original keyword, including a leading `!` when present.
    pub fn name(self) -> &'a str {
        self.exchange.records[self.index].name
    }
    /// First byte of the keyword. The lexer borrows every nonempty name directly
    /// from this exchange, so the address difference is its UTF-8 byte offset.
    pub(crate) fn offset(self) -> usize {
        self.name().as_ptr().addr() - self.exchange.source.as_ptr().addr()
    }
    /// Immediate arguments in source order.
    pub fn arguments(self) -> Values<'e, 'a> {
        self.exchange
            .children(self.exchange.records[self.index].arguments)
    }
}

/// An entity instance scoped to its exchange; it cannot index another document.
#[derive(Clone, Copy)]
pub struct Entity<'e, 'a> {
    /// Borrowed owner that gives the stored index its meaning.
    exchange: &'e Exchange<'a>,
    /// Position in the owning exchange’s entity table.
    index: usize,
}
impl<'e, 'a> Entity<'e, 'a> {
    /// Numeric ID (leading zeros do not change identity).
    pub fn id(self) -> u64 {
        self.exchange.entities[self.index].id
    }
    /// Original complete instance byte span.
    pub fn span(self) -> Range<usize> {
        self.exchange.entities[self.index].span.clone()
    }
    /// Whether the instance used complex-instance parentheses.
    pub fn is_complex(self) -> bool {
        self.exchange.entities[self.index].complex
    }
    /// Simple component records in their original order.
    pub fn components(self) -> impl ExactSizeIterator<Item = Record<'e, 'a>> {
        self.exchange.entities[self.index]
            .components
            .clone()
            .map(move |index| Record {
                exchange: self.exchange,
                index,
            })
    }
}

/// DATA section scoped to the exchange that owns its instances.
#[derive(Clone, Copy)]
pub struct DataSection<'e, 'a> {
    /// Borrowed owner that gives the stored index its meaning.
    exchange: &'e Exchange<'a>,
    /// Position in the owning exchange’s DATA section table.
    index: usize,
}
impl<'e, 'a> DataSection<'e, 'a> {
    /// Instances in source order.
    pub fn entities(self) -> impl ExactSizeIterator<Item = Entity<'e, 'a>> {
        self.exchange.sections[self.index]
            .entities
            .clone()
            .map(move |index| Entity {
                exchange: self.exchange,
                index,
            })
    }
    /// Optional DATA section arguments.
    pub fn arguments(self) -> Option<Values<'e, 'a>> {
        match self.exchange.sections[self.index].declaration {
            SectionDeclaration::Bare { .. } => None,
            SectionDeclaration::Parameters { root } => Some(self.exchange.children(root)),
        }
    }
    /// Locate a missing section parameter at the opening parenthesis, or at DATA
    /// itself if the entire list was omitted.
    pub(crate) fn declaration_offset(self) -> usize {
        match self.exchange.sections[self.index].declaration {
            SectionDeclaration::Bare { offset } => offset,
            SectionDeclaration::Parameters { root } => self.exchange.nodes[root].span.start,
        }
    }
}

/// Parsed syntax with immutable, flat storage; dropping deep input is iterative.
#[derive(Clone, Debug)]
pub struct Exchange<'a> {
    /// Complete UTF-8 input backing the borrowed tokens and byte spans.
    source: &'a str,
    /// Preorder parameter arena shared by headers, DATA parameters and entity records.
    nodes: Vec<Node<'a>>,
    /// Header and entity component records in input order.
    records: Vec<RecordData<'a>>,
    /// Number of leading records in HEADER.
    header_count: usize,
    /// First byte of the ENDSEC closing HEADER, including for an empty header.
    header_end: usize,
    /// Instance definitions grouped by section and ordered by source position.
    entities: Vec<EntityData>,
    /// The DATA sections in declaration order.
    sections: Vec<SectionData>,
    /// Sorted pairs of numeric ID and entity position. Published only after checking
    /// uniqueness.
    index: Vec<(u64, usize)>,
}

/// Parse the supported Part 21 envelope without constructing geometry.
///
/// Input is borrowed. Every dynamic collection uses fallible reservation;
/// caller limits bound its cardinality. There is no recursive parser/tree/drop
/// and no allocation from an advertised entity ID or numeric exponent.
pub fn parse<'a>(input: &'a [u8], limits: &ReadLimits) -> Result<Exchange<'a>, Error> {
    error::check(Resource::InputBytes, input.len(), limits.input_bytes, 0)?;
    let source = std::str::from_utf8(input)
        .map_err(|e| Error::new(e.valid_up_to(), ErrorKind::InvalidUtf8))?;
    parser::parse(source, limits)
}

impl<'a> Exchange<'a> {
    /// Unmodified source text, including trivia and encoded string escapes.
    pub fn source(&self) -> &'a str {
        self.source
    }
    /// Header records in source order.
    pub fn header(&self) -> impl ExactSizeIterator<Item = Record<'_, 'a>> {
        (0..self.header_count).map(|index| Record {
            exchange: self,
            index,
        })
    }
    /// Start of the HEADER terminator, where a missing final record was expected.
    pub(crate) fn header_end(&self) -> usize {
        self.header_end
    }
    /// DATA sections in source order.
    pub fn sections(&self) -> impl ExactSizeIterator<Item = DataSection<'_, 'a>> {
        (0..self.sections.len()).map(|index| DataSection {
            exchange: self,
            index,
        })
    }
    /// Entity instances in source order.
    pub fn entities(&self) -> impl ExactSizeIterator<Item = Entity<'_, 'a>> {
        (0..self.entities.len()).map(|index| Entity {
            exchange: self,
            index,
        })
    }
    /// Lookup by numeric ID; forward references need no special rebuilding.
    pub fn entity(&self, id: u64) -> Option<Entity<'_, 'a>> {
        self.index
            .binary_search_by_key(&id, |&(id, _)| id)
            .ok()
            .map(|i| Entity {
                exchange: self,
                index: self.index[i].1,
            })
    }
    /// All entity-reference uses, including unresolved references.
    pub fn references(&self) -> impl Iterator<Item = Reference> + '_ {
        self.nodes.iter().filter_map(|node| {
            let ValueKind::Reference(target) = node.kind else {
                return None;
            };
            Some(Reference {
                source: self.entity_id_at(node.span.start),
                target,
                span: node.span.clone(),
            })
        })
    }
    /// Find the DATA instance containing a source byte. HEADER records, DATA section
    /// arguments and bytes between definitions have no owning instance.
    pub(crate) fn entity_id_at(&self, offset: usize) -> Option<u64> {
        let index = self.entities.partition_point(|e| e.span.start <= offset);
        let entity = self.entities.get(index.checked_sub(1)?)?;
        (offset < entity.span.end).then_some(entity.id)
    }

    /// References with no definition; syntax success does not hide these issues.
    pub fn unresolved_references(&self) -> impl Iterator<Item = Reference> + '_ {
        self.references()
            .filter(|r| self.entity(r.target).is_none())
    }
    /// Serialize in deterministic source order, retaining every primitive lexeme.
    /// Whitespace/comments outside string tokens are normalized away.
    pub fn to_step(&self, output_bytes: usize) -> Result<String, Error> {
        writer::write(self, output_bytes)
    }
    /// Start at the next preorder node and stop at the parent’s exclusive subtree end. A leaf
    /// gives an empty range.
    fn children(&self, index: usize) -> Values<'_, 'a> {
        Values {
            exchange: self,
            range: index + 1..self.nodes[index].end,
        }
    }
}

/// Entity-reference use with source ownership and a precise byte span.
#[derive(Clone, Debug, Eq, PartialEq)]
pub struct Reference {
    /// Containing entity, or `None` in HEADER/DATA section arguments.
    pub source: Option<u64>,
    /// Referenced identifier, whether or not defined.
    pub target: u64,
    /// Span of the reference token.
    pub span: Range<usize>,
}

/// A borrowed reference node. Deferring its lookup keeps the target ID and original
/// byte position together in the immutable syntax arena.
#[derive(Clone, Copy)]
pub(crate) struct ReferenceToken<'e>(
    /// Immutable syntax node checked to contain a reference.
    &'e Node<'e>,
);

impl ReferenceToken<'_> {
    /// Return the instance number spelled by this token, including unresolved targets.
    pub(crate) fn id(self) -> u64 {
        let ValueKind::Reference(id) = self.0.kind else {
            unreachable!("only reference nodes can form a reference token")
        };
        id
    }

    /// Byte position of the token’s leading number sign.
    pub(crate) fn offset(self) -> usize {
        self.0.span.start
    }
}

/// Borrowed parameter value scoped to its exchange.
#[derive(Clone, Copy)]
pub struct Value<'e, 'a> {
    /// Borrowed owner that gives the stored index its meaning.
    exchange: &'e Exchange<'a>,
    /// Position in the owning exchange’s preorder parameter arena.
    index: usize,
}
impl<'e, 'a> Value<'e, 'a> {
    /// Parameter category and borrowed literal contents.
    pub fn kind(self) -> ValueKind<'a> {
        self.exchange.nodes[self.index].kind
    }
    /// Borrow a reference token for deferred typed resolution when the parameter is a reference.
    pub(crate) fn reference_token(self) -> Option<ReferenceToken<'e>> {
        let node = &self.exchange.nodes[self.index];
        matches!(node.kind, ValueKind::Reference(_)).then_some(ReferenceToken(node))
    }
    /// Complete input span, including all descendants.
    pub fn span(self) -> Range<usize> {
        self.exchange.nodes[self.index].span.clone()
    }
    /// Immediate children; empty for scalar parameters.
    pub fn children(self) -> Values<'e, 'a> {
        self.exchange.children(self.index)
    }
}

/// Immediate children in source order, skipping nested subtrees without recursion.
#[derive(Clone)]
pub struct Values<'e, 'a> {
    /// Owner of the preorder nodes visited by this iterator.
    exchange: &'e Exchange<'a>,
    /// Remaining sibling indices and intervening descendants. Each step skips the returned
    /// subtree.
    range: Range<usize>,
}
impl<'e, 'a> Iterator for Values<'e, 'a> {
    /// An exchange-scoped view of one immediate child.
    type Item = Value<'e, 'a>;
    /// Return the next sibling and advance directly past all its descendants.
    fn next(&mut self) -> Option<Self::Item> {
        if self.range.is_empty() {
            return None;
        }
        let index = self.range.start;
        self.range.start = self.exchange.nodes[index].end;
        Some(Value {
            exchange: self.exchange,
            index,
        })
    }
}

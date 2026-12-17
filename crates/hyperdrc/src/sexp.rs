//! Minimal S-expression parser used by KiCad readers.
//!
//! KiCad board files are S-expression documents. This helper intentionally
//! exposes a small immutable tree API tailored to navigation patterns used by
//! the board parser rather than a complete general-purpose language runtime.

use anyhow::{Result, anyhow};

/// Parsed S-expression node.
#[derive(Clone, Debug, PartialEq)]
pub enum Sexp {
    /// Atomic token or quoted string.
    Atom(
        /// Text after removal of quotes and backslash escapes.
        String,
    ),
    /// Parenthesized list of child expressions.
    List(
        /// Ordered children including the list head, if any.
        Vec<Sexp>,
    ),
}

impl Sexp {
    /// Return the first atom in a list, which KiCad uses as the list name.
    pub fn list_name(&self) -> Option<&str> {
        let Sexp::List(items) = self else {
            return None;
        };
        items.first()?.as_atom()
    }

    /// Return the atom text when this node is an atom.
    pub fn as_atom(&self) -> Option<&str> {
        match self {
            Sexp::Atom(value) => Some(value),
            Sexp::List(_) => None,
        }
    }

    /// Return list children, or an empty slice for atoms.
    pub fn children(&self) -> &[Sexp] {
        match self {
            Sexp::Atom(_) => &[],
            Sexp::List(items) => items,
        }
    }

    /// Find the first child list whose first atom matches `name`.
    pub fn named_child(&self, name: &str) -> Option<&Sexp> {
        self.children()
            .iter()
            .find(|child| child.list_name() == Some(name))
    }

    /// Iterate child lists whose first atom matches `name`.
    pub fn named_children<'a>(&'a self, name: &'a str) -> impl Iterator<Item = &'a Sexp> + 'a {
        self.children()
            .iter()
            .filter(move |child| child.list_name() == Some(name))
    }

    /// Return the atom text for the child at `index`.
    pub fn atom_at(&self, index: usize) -> Option<&str> {
        self.children().get(index)?.as_atom()
    }

    /// Parse with Rust binary64 syntax, including nonfinite values. Return
    /// `None` for an absent child, list or invalid number. Use [`Self::atom_at`]
    /// when exact decimal source spelling matters.
    pub fn f64_at(&self, index: usize) -> Option<f64> {
        self.atom_at(index)?.parse().ok()
    }

    /// Parse a signed decimal integer, returning `None` on absence, a list, invalid text or overflow.
    pub fn i32_at(&self, index: usize) -> Option<i32> {
        self.atom_at(index)?.parse().ok()
    }
}

/// Parse one complete S-expression document.
///
/// Unbalanced lists, trailing tokens and unterminated quoted strings are
/// errors. A quoted string is always an atom, even when its text is a
/// parenthesis. Whitespace separates unquoted atoms. There is no comment
/// grammar or semantic validation. Tokenization buffers the input and list
/// parsing recurses with the nesting depth without a configured depth bound.
pub fn parse(input: &str) -> Result<Sexp> {
    let tokens = tokenize(input)?;
    let mut index = 0;
    let root = parse_one(&tokens, &mut index)?;
    if index != tokens.len() {
        return Err(anyhow!("unexpected trailing tokens in S-expression"));
    }
    Ok(root)
}

/// A lexical token. Quoted strings stay distinct from delimiters.
#[derive(Debug, PartialEq)]
enum Token {
    /// Start a child list.
    Open,
    /// End a list and retain the byte position for source-preserving edits.
    Close(
        /// Offset of the closing parenthesis in the original UTF-8 input.
        usize,
    ),
    /// A quoted or unquoted token with escapes resolved.
    Atom(
        /// The decoded value, which may itself be a parenthesis.
        String,
    ),
}

/// Return the closing offsets of a named root and its optional direct child.
/// Parse the child for structural edits while skipping unrelated subtrees
/// with balanced delimiters. Reject duplicate targets and trailing tokens.
pub(crate) fn insertion_sites(
    input: &str,
    root: &str,
    child: &str,
) -> Result<(usize, Option<(usize, Sexp)>)> {
    let tokens = tokenize(input)?;
    if !matches!(tokens.as_slice(), [Token::Open, Token::Atom(name), ..] if name == root) {
        return Err(anyhow!("expected a {root} root"));
    }
    let mut depth = 1usize;
    let mut target = None;
    let mut i = 2;
    while i < tokens.len() {
        match &tokens[i] {
            Token::Open
                if depth == 1
                    && matches!(tokens.get(i + 1), Some(Token::Atom(name)) if name == child) =>
            {
                if target.is_some() {
                    return Err(anyhow!("duplicate {child} list"));
                }
                let item = parse_one(&tokens, &mut i)?;
                let Token::Close(end) = tokens[i - 1] else {
                    return Err(anyhow!("missing closing delimiter"));
                };
                target = Some((end, item));
                continue;
            }
            Token::Open => depth += 1,
            Token::Close(end) => {
                depth -= 1;
                if depth == 0 {
                    if i + 1 != tokens.len() {
                        return Err(anyhow!("trailing board tokens"));
                    }
                    return Ok((*end, target));
                }
            }
            Token::Atom(_) => {}
        }
        i += 1;
    }
    Err(anyhow!("unterminated {root} list"))
}

/// Consume a single atom or recursively assemble a list through its matching close.
/// Missing or unexpected delimiters return an error.
fn parse_one(tokens: &[Token], index: &mut usize) -> Result<Sexp> {
    let token = tokens
        .get(*index)
        .ok_or_else(|| anyhow!("unexpected end of S-expression"))?;
    *index += 1;

    match token {
        Token::Open => {
            let mut items = Vec::new();
            while tokens
                .get(*index)
                .is_some_and(|token| !matches!(token, Token::Close(_)))
            {
                items.push(parse_one(tokens, index)?);
            }
            if tokens.get(*index).is_none() {
                return Err(anyhow!("unterminated S-expression list"));
            }
            *index += 1;
            Ok(Sexp::List(items))
        }
        Token::Close(_) => Err(anyhow!("unexpected ')' in S-expression")),
        Token::Atom(atom) => Ok(Sexp::Atom(atom.clone())),
    }
}

/// Retain the original UTF-8 offsets of closing delimiters. Read backslash escapes
/// only inside quoted strings and reject unfinished strings.
fn tokenize(input: &str) -> Result<Vec<Token>> {
    let mut tokens = Vec::new();
    let mut chars = input.char_indices().peekable();

    while let Some((offset, ch)) = chars.next() {
        match ch {
            '(' => tokens.push(Token::Open),
            ')' => tokens.push(Token::Close(offset)),
            '"' => tokens.push(Token::Atom(read_string(&mut chars)?)),
            ch if ch.is_whitespace() => {}
            _ => {
                let mut atom = String::from(ch);
                while let Some((_, next)) = chars.peek() {
                    if next.is_whitespace() || *next == '(' || *next == ')' {
                        break;
                    }
                    atom.push(*next);
                    chars.next();
                }
                tokens.push(Token::Atom(atom));
            }
        }
    }

    Ok(tokens)
}

/// Read a quoted atom after its opening quote for S-expressions and
/// GenCAD handoffs. Backslash quotes the next character literally.
/// Reaching the end of input before the closing quote is an error, including after a trailing escape.
pub(crate) fn read_string(
    chars: &mut std::iter::Peekable<std::str::CharIndices<'_>>,
) -> Result<String> {
    let mut out = String::new();
    let mut escaped = false;

    for (_, ch) in chars.by_ref() {
        if escaped {
            out.push(ch);
            escaped = false;
            continue;
        }

        match ch {
            '\\' => escaped = true,
            '"' => return Ok(out),
            _ => out.push(ch),
        }
    }

    Err(anyhow!("unterminated quoted string in S-expression"))
}

/// Exercise complete-document boundaries and decoded string contents.
#[cfg(test)]
mod tests {
    use proptest::prelude::*;

    use super::{Sexp, parse};

    /// Decode the quoted net name alongside the unquoted number.
    #[test]
    fn parses_quoted_atoms() {
        let parsed = parse("(net 1 \"GND\")").unwrap();
        assert_eq!(
            parsed,
            Sexp::List(vec![
                Sexp::Atom("net".to_string()),
                Sexp::Atom("1".to_string()),
                Sexp::Atom("GND".to_string())
            ])
        );
    }

    /// Reject missing, extra and unmatched closing parentheses.
    #[test]
    fn rejects_unbalanced_lists() {
        assert!(parse("(kicad_pcb (net 1 GND)").is_err());
        assert!(parse("(kicad_pcb))").is_err());
        assert!(parse(")").is_err());
    }

    /// Require quotes to close even after escapes or a preceding complete expression.
    #[test]
    fn rejects_unterminated_quoted_strings() {
        // Each of these used to parse, silently taking the rest of the input
        // as the string's text.
        assert!(parse(r#"(net 1 "GND)"#).is_err());
        assert!(parse(r#""unterminated"#).is_err());
        assert!(parse(r#"(text "ends in an escape\"#).is_err());
        assert!(parse(r#"(a "b") (c "d"#).is_err());
    }

    /// Keep quoted delimiters out of structural nesting decisions.
    #[test]
    fn quoted_parentheses_are_atoms() {
        // A quoted parenthesis used to be read as a list delimiter.
        let parsed = parse(r#"(text "(" ")")"#).unwrap();
        assert_eq!(
            parsed,
            Sexp::List(vec![
                Sexp::Atom("text".to_string()),
                Sexp::Atom("(".to_string()),
                Sexp::Atom(")".to_string())
            ])
        );
        assert!(parse(r#"(text ")""#).is_err());
    }

    /// Treat backslash-escaped quotes as part of the text.
    #[test]
    fn parses_escaped_quotes_inside_strings() {
        let parsed = parse(r#"(text "a \"quoted\" value")"#).unwrap();
        assert_eq!(parsed.atom_at(1), Some("a \"quoted\" value"));
    }

    proptest! {
        /// Exercise generated short Unicode inputs for ordinary parser errors and
        /// successes.
        #[test]
        fn arbitrary_input_never_panics(input in "\\PC*") {
            let _ = parse(&input);
        }

        /// Recover the same unquoted identifier from the restricted ASCII grammar.
        #[test]
        fn atom_roundtrips_as_single_atom(atom in "[A-Za-z0-9_./:+-]{1,64}") {
            let parsed = parse(&atom).unwrap();
            prop_assert_eq!(parsed.as_atom(), Some(atom.as_str()));
        }
    }
}

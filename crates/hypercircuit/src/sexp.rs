//! Minimal immutable S-expression parser shared by KiCad interchange adapters.

/// Immutable S-expression tree for KiCad navigation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Sexp {
    /// Bare token or decoded quoted string, including an empty string.
    Atom(
        /// Decoded contents, without surrounding quotes.
        String,
    ),
    /// Children in source order, including the list head when present.
    List(
        /// Empty for an authored empty list.
        Vec<Sexp>,
    ),
}

impl Sexp {
    /// Return the first child when it is an atom.
    pub(crate) fn list_name(&self) -> Option<&str> {
        let Self::List(items) = self else {
            return None;
        };
        items.first()?.as_atom()
    }

    /// Borrow the decoded text only for an atomic node.
    pub(crate) fn as_atom(&self) -> Option<&str> {
        match self {
            Self::Atom(value) => Some(value),
            Self::List(_) => None,
        }
    }

    /// Borrow all children including the head. Atoms yield an empty slice.
    pub(crate) fn children(&self) -> &[Self] {
        match self {
            Self::Atom(_) => &[],
            Self::List(items) => items,
        }
    }

    /// Find the first immediate child list with the given head.
    pub(crate) fn named_child(&self, name: &str) -> Option<&Self> {
        self.children()
            .iter()
            .find(|child| child.list_name() == Some(name))
    }

    /// Iterate matching immediate child lists in source order, retaining duplicates.
    pub(crate) fn named_children<'a>(
        &'a self,
        name: &'a str,
    ) -> impl Iterator<Item = &'a Self> + 'a {
        self.children()
            .iter()
            .filter(move |child| child.list_name() == Some(name))
    }

    /// Read an immediate child by zero-based index, including index zero for the head.
    pub(crate) fn atom_at(&self, index: usize) -> Option<&str> {
        self.children().get(index)?.as_atom()
    }

    /// Read a signed decimal integer. Missing, nested, malformed or out-of-range values yield `None`.
    #[cfg(feature = "layout")]
    pub(crate) fn i32_at(&self, index: usize) -> Option<i32> {
        self.atom_at(index)?.parse().ok()
    }
}

/// Require exactly one complete expression, accepting either an atom or a list.
pub(crate) fn parse(input: &str) -> Result<Sexp, String> {
    let mut roots = parse_many(input)?;
    if roots.len() != 1 {
        return Err("expected exactly one root expression".into());
    }
    Ok(roots.remove(0))
}

/// Parse all top-level expressions in order, including an empty sequence. Lexical or nesting errors fail the whole input.
pub(crate) fn parse_many(input: &str) -> Result<Vec<Sexp>, String> {
    let tokens = tokenize(input)?;
    let mut index = 0;
    let mut roots = Vec::new();
    while index < tokens.len() {
        roots.push(parse_one(&tokens, &mut index)?);
    }
    Ok(roots)
}

/// Delimiters keep their lexical identity even when a quoted value spells the same character.
#[derive(PartialEq)]
enum Token {
    /// Begin a child list.
    Open,
    /// End the current list.
    Close,
    /// Text to retain in the tree.
    Atom(
        /// Decoded bare or quoted token.
        String,
    ),
}

/// Consume one expression and advance the cursor past its closing delimiter or atom.
/// Nesting uses one recursive call per level with no configured depth limit.
fn parse_one(tokens: &[Token], index: &mut usize) -> Result<Sexp, String> {
    let token = tokens
        .get(*index)
        .ok_or_else(|| "unexpected end of S-expression".to_owned())?;
    *index += 1;
    match token {
        Token::Open => {
            let mut items = Vec::new();
            while tokens
                .get(*index)
                .is_some_and(|token| *token != Token::Close)
            {
                items.push(parse_one(tokens, index)?);
            }
            if tokens.get(*index).is_none() {
                return Err("unterminated S-expression list".into());
            }
            *index += 1;
            Ok(Sexp::List(items))
        }
        Token::Close => Err("unexpected ')'".into()),
        Token::Atom(value) => Ok(Sexp::Atom(value.clone())),
    }
}

/// Split unquoted delimiters and whitespace, decoding strings before tree construction.
fn tokenize(input: &str) -> Result<Vec<Token>, String> {
    let mut tokens = Vec::new();
    let mut chars = input.chars().peekable();
    while let Some(character) = chars.next() {
        match character {
            '(' => tokens.push(Token::Open),
            ')' => tokens.push(Token::Close),
            '"' => tokens.push(Token::Atom(read_string(&mut chars)?)),
            character if character.is_whitespace() => {}
            _ => {
                let mut atom = String::from(character);
                while let Some(next) = chars.peek() {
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

/// Decode newline, return and tab escapes and retain other escaped characters literally.
/// An unterminated quote or trailing escape fails tokenization.
fn read_string(chars: &mut std::iter::Peekable<std::str::Chars<'_>>) -> Result<String, String> {
    let mut output = String::new();
    let mut escaped = false;
    for character in chars.by_ref() {
        if escaped {
            match character {
                '"' | '\\' => output.push(character),
                'n' => output.push('\n'),
                'r' => output.push('\r'),
                't' => output.push('\t'),
                other => output.push(other),
            }
            escaped = false;
            continue;
        }
        match character {
            '\\' => escaped = true,
            '"' => return Ok(output),
            _ => output.push(character),
        }
    }
    Err("unterminated quoted string".into())
}

/// Grammar regressions shared by single-document and multi-root KiCad callers.
#[cfg(test)]
mod tests {
    use super::{parse, parse_many};

    /// Literal delimiters are atom values in both entry points and cannot close an unfinished list.
    #[test]
    fn quoted_parentheses_preserve_values_and_list_boundaries() {
        let node = parse(r#"(text "(" ")")"#).unwrap();
        assert_eq!(node.atom_at(1), Some("("));
        assert_eq!(node.atom_at(2), Some(")"));
        let rules = parse_many(r#"(name ")") (name "(")"#).unwrap();
        assert_eq!(rules.len(), 2);
        assert_eq!(rules[0].atom_at(1), Some(")"));
        assert_eq!(rules[1].atom_at(1), Some("("));
        assert!(parse(r#"(text ")""#).is_err());
    }
}

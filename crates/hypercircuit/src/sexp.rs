//! Minimal immutable S-expression parser shared by KiCad interchange adapters.

/// Immutable S-expression tree for KiCad navigation.
#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Sexp {
    /// Bare token. A decimal integer here may designate a board net code.
    Atom(
        /// Verbatim text up to the next delimiter.
        String,
    ),
    /// Quoted text, including numeric names and the empty string.
    Quoted(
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
            Self::Atom(value) | Self::Quoted(value) => Some(value),
            Self::List(_) => None,
        }
    }

    /// Borrow all children including the head. Atoms yield an empty slice.
    pub(crate) fn children(&self) -> &[Self] {
        match self {
            Self::Atom(_) | Self::Quoted(_) => &[],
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

    /// Borrow only an unquoted token, so a numeric name cannot become a net code.
    #[cfg(feature = "layout")]
    pub(crate) fn bare_at(&self, index: usize) -> Option<&str> {
        match self.children().get(index)? {
            Self::Atom(value) => Some(value),
            _ => None,
        }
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

/// Parse all top-level expressions in order, including an empty sequence.
/// Each opening delimiter saves the current siblings until the matching
/// close. Move completed lists and decoded strings directly into the tree.
/// Lexical or nesting errors fail the whole input. Storage scales with
/// the tree and its depth. No nesting or total work limit is imposed.
/// Subsequent traversal, cloning and destruction can still recurse.
pub(crate) fn parse_many(input: &str) -> Result<Vec<Sexp>, String> {
    let mut parents = Vec::new();
    let mut items = Vec::new();
    let mut chars = input.chars().peekable();
    while let Some(character) = chars.next() {
        match character {
            '(' => parents.push(std::mem::take(&mut items)),
            ')' => {
                let siblings = parents.pop().ok_or_else(|| "unexpected ')'".to_owned())?;
                let children = std::mem::replace(&mut items, siblings);
                items.push(Sexp::List(children));
            }
            '"' => items.push(Sexp::Quoted(read_string(&mut chars)?)),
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
                items.push(Sexp::Atom(atom));
            }
        }
    }
    if !parents.is_empty() {
        return Err("unterminated S-expression list".into());
    }
    Ok(items)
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

    /// Decoded text is available to every reader. Only bare tokens can be codes.
    #[cfg(feature = "layout")]
    #[test]
    fn quoted_numbers_remain_names() {
        let nets = parse_many(r#"(net 1) (net "1")"#).unwrap();
        assert_eq!(nets[0].atom_at(1), nets[1].atom_at(1));
        assert_eq!(nets[0].bare_at(1), Some("1"));
        assert_eq!(nets[1].bare_at(1), None);
    }

    /// Resume the correct siblings after closing nested and empty lists.
    /// Report the first unmatched close before any later lexical error.
    #[test]
    fn nested_lists_preserve_siblings_and_fail_at_the_first_bad_delimiter() {
        let roots = parse_many(r#"(one (two () "3") four) five"#).unwrap();
        assert_eq!(roots.len(), 2);
        let outer = &roots[0];
        let inner = outer.named_child("two").unwrap();
        assert!(inner.children()[1].children().is_empty());
        assert_eq!(inner.atom_at(2), Some("3"));
        assert_eq!(outer.atom_at(2), Some("four"));
        assert_eq!(roots[1].as_atom(), Some("five"));
        assert_eq!(parse_many(r#")""#).unwrap_err(), "unexpected ')'");
        assert_eq!(
            parse_many("(inner ()").unwrap_err(),
            "unterminated S-expression list"
        );
        assert!(parse_many("").unwrap().is_empty());
        assert!(parse("() ()").is_err());
    }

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

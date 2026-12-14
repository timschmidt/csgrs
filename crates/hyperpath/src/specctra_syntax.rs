//! Tokens for the fixed-grid Specctra route subset. Unquoted parentheses open
//! and close lists. Quoted parentheses belong to atom text. Canonical output
//! escapes quotes, backslashes and supported control characters so source
//! names survive reparsing before geometry is lowered.

use std::borrow::Cow;

use crate::specctra::SpecctraParseError;

/// A structural delimiter or one decoded source atom. Quoting preserves
/// parenthesis characters as atom data.
#[derive(Debug, Eq, PartialEq)]
pub(crate) enum Token<'a> {
    /// Start of a list outside a quoted string.
    Open,
    /// End of a list outside a quoted string.
    Close,
    /// Source slice or escape-decoded text.
    Atom(
        /// Borrowed until an escape requires a decoded buffer.
        Cow<'a, str>,
    ),
}

impl Token<'_> {
    /// Borrow an atom's spelling when this token carries text.
    pub(crate) fn atom(&self) -> Option<&str> {
        match self {
            Self::Atom(value) => Some(value),
            Self::Open | Self::Close => None,
        }
    }
}

/// Tokenize a DSN/SES-style S-expression subset.
///
/// Supported syntax is deliberately small but no longer whitespace-only:
/// parentheses are structural, `;` starts a line comment outside quoted
/// strings, and quoted strings may contain spaces plus `\\`, `\"`, `\n`, `\r`,
/// and `\t` escapes. Unterminated strings or dangling escapes are syntax
/// errors, because accepting partial source atoms would weaken provenance.
pub(crate) fn tokenize(input: &str) -> Result<Vec<Token<'_>>, SpecctraParseError> {
    let mut lexer = Lexer::new(input);
    lexer.tokenize()
}

/// Return whether an atom can be emitted without quotes in the canonical subset.
fn is_bare_atom(atom: &str) -> bool {
    !atom.is_empty()
        && atom.chars().all(|character| {
            !character.is_whitespace()
                && character != '('
                && character != ')'
                && character != '"'
                && character != ';'
        })
}

/// Append one canonical atom, quoting and escaping it when required.
pub(crate) fn write_atom(output: &mut String, atom: &str) {
    if is_bare_atom(atom) {
        output.push_str(atom);
        return;
    }
    output.push('"');
    for character in atom.chars() {
        match character {
            '\\' => output.push_str("\\\\"),
            '"' => output.push_str("\\\""),
            '\n' => output.push_str("\\n"),
            '\r' => output.push_str("\\r"),
            '\t' => output.push_str("\\t"),
            c => output.push(c),
        }
    }
    output.push('"');
}

/// Single-pass UTF-8 scanner. Byte offsets delimit borrowed slices, including non-ASCII names.
struct Lexer<'a> {
    /// Original text backing the borrowed atom slices.
    input: &'a str,
    /// Next character and its byte offset after the consumed prefix.
    chars: std::str::CharIndices<'a>,
    /// Complete tokens accumulated before the current character.
    tokens: Vec<Token<'a>>,
    /// Byte offset of the first character of the current bare atom, if any.
    atom_start: Option<usize>,
}

impl<'a> Lexer<'a> {
    /// Start before the first character with an empty token sequence.
    fn new(input: &'a str) -> Self {
        Self {
            input,
            chars: input.char_indices(),
            tokens: Vec::new(),
            atom_start: None,
        }
    }

    /// Scan through the input, flush the final atom at EOF and return the token buffer.
    fn tokenize(&mut self) -> Result<Vec<Token<'a>>, SpecctraParseError> {
        while let Some((index, character)) = self.chars.next() {
            match character {
                '(' | ')' => {
                    self.flush_atom(index);
                    self.tokens.push(if character == '(' {
                        Token::Open
                    } else {
                        Token::Close
                    });
                }
                ';' => {
                    self.flush_atom(index);
                    self.skip_comment();
                }
                '"' => {
                    self.flush_atom(index);
                    let string = self.parse_quoted_string(index + 1)?;
                    self.tokens.push(Token::Atom(string));
                }
                c if c.is_whitespace() => self.flush_atom(index),
                _ => {
                    self.atom_start.get_or_insert(index);
                }
            }
        }
        self.flush_atom(self.input.len());
        Ok(std::mem::take(&mut self.tokens))
    }

    /// Publish the outstanding bare atom up to the given UTF-8 boundary.
    fn flush_atom(&mut self, end: usize) {
        if let Some(start) = self.atom_start.take() {
            self.tokens
                .push(Token::Atom(Cow::Borrowed(&self.input[start..end])));
        }
    }

    /// Consume through the next line feed or end of input.
    fn skip_comment(&mut self) {
        for (_, character) in self.chars.by_ref() {
            if character == '\n' {
                break;
            }
        }
    }

    /// Borrow the text between quotes unless escape decoding needs owned storage.
    /// Reject unknown escapes, missing escape operands and missing closing quotes.
    fn parse_quoted_string(
        &mut self,
        content_start: usize,
    ) -> Result<Cow<'a, str>, SpecctraParseError> {
        let mut value = None::<String>;
        let mut segment_start = content_start;
        while let Some((index, character)) = self.chars.next() {
            match character {
                '"' => {
                    if let Some(mut value) = value {
                        value.push_str(&self.input[segment_start..index]);
                        return Ok(Cow::Owned(value));
                    }
                    return Ok(Cow::Borrowed(&self.input[content_start..index]));
                }
                '\\' => {
                    let value = value.get_or_insert_with(String::new);
                    value.push_str(&self.input[segment_start..index]);
                    let (escaped_index, escaped) =
                        self.chars.next().ok_or(SpecctraParseError::InvalidSyntax)?;
                    match escaped {
                        '\\' => value.push('\\'),
                        '"' => value.push('"'),
                        'n' => value.push('\n'),
                        'r' => value.push('\r'),
                        't' => value.push('\t'),
                        _ => return Err(SpecctraParseError::InvalidSyntax),
                    }
                    segment_start = escaped_index + escaped.len_utf8();
                }
                _ => {}
            }
        }
        Err(SpecctraParseError::InvalidSyntax)
    }
}

#[cfg(test)]
/// Ownership and text fidelity of the token stream consumed by the route parser.
mod tests {
    use super::*;

    /// Check delimiter identity, source borrowing for plain atoms, and owned decoding for an escaped name.
    #[test]
    fn tokenizer_borrows_unescaped_source_atoms() {
        let tokens = tokenize("(wire 12 \"named net\" \"escaped\\nname\")").unwrap();
        assert_eq!(
            tokens,
            [
                Token::Open,
                Token::Atom(Cow::Borrowed("wire")),
                Token::Atom(Cow::Borrowed("12")),
                Token::Atom(Cow::Borrowed("named net")),
                Token::Atom(Cow::Owned("escaped\nname".into())),
                Token::Close,
            ]
        );
        assert!(
            tokens[1..4]
                .iter()
                .all(|token| matches!(token, Token::Atom(Cow::Borrowed(_))))
        );
        assert!(matches!(tokens[4], Token::Atom(Cow::Owned(_))));
    }
}

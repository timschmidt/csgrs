//! Check literal documentation on declarations inside Rust blocks.
//!
//! Private Rustdoc omits function-local items. Parse the original files so
//! disabled branches and nested declarations remain visible. This pass
//! reads the declaration syntax of `thread_local!` but cannot expand macros
//! or evaluate attribute expressions. Review those separately alongside the
//! compiler's output.

use proc_macro2::{Punct, Spacing, TokenTree};
use std::{
    fs,
    io::{self, Read},
    process::ExitCode,
};
use syn::{
    spanned::Spanned,
    visit::{self, Visit},
    Attribute, Expr, Lit, Meta,
};

/// Count each occurrence, even when several share a name or line.
struct Audit {
    /// Whether the current declaration is inside at least one syntax block.
    in_block: bool,
    /// Number of eligible declarations in this file.
    total: usize,
    /// One-based source line, column and name for each gap.
    missing: Vec<(usize, usize, String)>,
    /// First unreadable key declaration, which invalidates the file's counts.
    error: Option<syn::Error>,
}

/// Accept nonblank doc comments or unconditional literal doc attributes.
/// Other attributes, including hidden status, cannot supply prose.
fn has_prose(attrs: &[Attribute]) -> bool {
    attrs.iter().any(|attr| {
        let Meta::NameValue(meta) = &attr.meta else {
            return false;
        };
        let Expr::Lit(expr) = &meta.value else {
            return false;
        };
        meta.path.is_ident("doc")
            && matches!(&expr.lit, Lit::Str(s) if !s.value().trim().is_empty())
    })
}

impl Audit {
    /// Start at file scope with no declarations counted and no pending gaps.
    fn new() -> Self {
        Self {
            in_block: false,
            total: 0,
            missing: Vec::new(),
            error: None,
        }
    }

    /// Locate gaps at the identifier or the type of an unnamed field.
    fn check(&mut self, name: impl ToString, span: proc_macro2::Span, attrs: &[Attribute]) {
        if !self.in_block {
            return;
        }
        self.total += 1;
        if !has_prose(attrs) {
            let pos = span.start();
            self.missing
                .push((pos.line, pos.column + 1, name.to_string()));
        }
    }
}

/// Inspect a declaration at its identifier and continue through its children.
/// Function and method names live in the signature.
macro_rules! named {
    ($($method:ident: $ty:ident $(.$field:ident)*),+ $(,)?) => {$(
        #[doc = concat!("Check the identifier and attributes of each local `syn::",
                        stringify!($ty), "`, then visit its children in source order.")]
        fn $method(&mut self, node: &'ast syn::$ty) {
            let id = &node$(.$field)*.ident;
            self.check(id, id.span(), &node.attrs);
            visit::$method(self, node);
        }
    )+};
}

impl<'ast> Visit<'ast> for Audit {
    /// Restore the enclosing state after nested blocks, including const expressions.
    fn visit_block(&mut self, block: &'ast syn::Block) {
        let enclosing = self.in_block;
        self.in_block = true;
        visit::visit_block(self, block);
        self.in_block = enclosing;
    }

    named! {
        visit_item_const: ItemConst,
        visit_item_enum: ItemEnum,
        visit_item_fn: ItemFn.sig,
        visit_item_mod: ItemMod,
        visit_item_static: ItemStatic,
        visit_item_struct: ItemStruct,
        visit_item_trait: ItemTrait,
        visit_item_trait_alias: ItemTraitAlias,
        visit_item_type: ItemType,
        visit_item_union: ItemUnion,
        visit_variant: Variant,
        visit_impl_item_const: ImplItemConst,
        visit_impl_item_fn: ImplItemFn.sig,
        visit_impl_item_type: ImplItemType,
        visit_trait_item_const: TraitItemConst,
        visit_trait_item_fn: TraitItemFn.sig,
        visit_trait_item_type: TraitItemType,
        visit_foreign_item_fn: ForeignItemFn.sig,
        visit_foreign_item_static: ForeignItemStatic,
        visit_foreign_item_type: ForeignItemType,
    }

    /// Count the definition itself without treating its template as Rust items.
    fn visit_item_macro(&mut self, node: &'ast syn::ItemMacro) {
        if let Some(id) = &node.ident {
            self.check(id, id.span(), &node.attrs);
        } else {
            self.visit_macro(&node.mac);
        }
    }

    /// Visit each key at the invocation's scope, including blocks inside
    /// module-level initializers. Match source paths without resolving imports.
    fn visit_macro(&mut self, node: &'ast syn::Macro) {
        let mut path = node.path.segments.iter();
        let keys = match (path.next(), path.next(), path.next()) {
            (Some(name), None, None) => name.ident == "thread_local",
            (Some(ns), Some(name), None) => ns.ident == "std" && name.ident == "thread_local",
            _ => false,
        };
        if !keys || self.error.is_some() {
            return;
        }

        // The macro accepts a final key without the semicolon required by ItemStatic.
        let mut tokens = node.tokens.clone();
        if !tokens.is_empty()
            && !matches!(tokens.clone().into_iter().last(), Some(TokenTree::Punct(p)) if p.as_char() == ';')
        {
            tokens.extend([TokenTree::Punct(Punct::new(';', Spacing::Alone))]);
        }
        let parse = |input: syn::parse::ParseStream<'_>| {
            while !input.is_empty() {
                self.visit_item_static(&input.parse::<syn::ItemStatic>()?);
            }
            Ok(())
        };
        if let Err(error) = syn::parse::Parser::parse2(parse, tokens) {
            self.error.get_or_insert(error);
        }
    }

    /// A tuple slot needs its own description even when the type has prose.
    fn visit_field(&mut self, field: &'ast syn::Field) {
        if let Some(id) = &field.ident {
            self.check(id, id.span(), &field.attrs);
        } else {
            self.check("tuple field", field.ty.span(), &field.attrs);
        }
        visit::visit_field(self, field);
    }
}

/// Read a nonempty NUL-terminated list of UTF-8 paths. Reject truncated
/// input and read or parse failures before printing a coverage total.
fn scan(paths: &str) -> Result<bool, String> {
    let list = paths
        .strip_suffix('\0')
        .ok_or("expected NUL-terminated paths")?;
    let mut total = 0;
    let mut missing = 0;
    for path in list.split('\0') {
        if path.is_empty() {
            return Err("empty source path".into());
        }
        let source = fs::read_to_string(path).map_err(|e| format!("{path:?}: {e}"))?;
        let file = syn::parse_file(&source)
            .map_err(|e| format!("{path:?}:{}: {e}", e.span().start().line))?;
        let mut audit = Audit::new();
        audit.visit_file(&file);
        if let Some(error) = audit.error {
            return Err(format!(
                "{path:?}:{}: thread_local!: {error}",
                error.span().start().line
            ));
        }
        total += audit.total;
        missing += audit.missing.len();
        for (line, column, name) in audit.missing {
            println!("{path:?}:{line}:{column}: missing literal documentation for {name}");
        }
    }
    println!(
        "{}/{total} block-local declarations have literal documentation",
        total - missing
    );
    Ok(missing == 0)
}

/// Exit with 1 for documentation gaps and 2 for an invalid inventory.
fn main() -> ExitCode {
    let mut paths = String::new();
    match io::stdin()
        .read_to_string(&mut paths)
        .map_err(|e| e.to_string())
        .and_then(|_| scan(&paths))
    {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::FAILURE,
        Err(error) => {
            eprintln!("{error}");
            ExitCode::from(2)
        },
    }
}

#[cfg(test)]
/// Syntax fixtures for declarations absent from the private Rustdoc index.
mod tests {
    use super::{scan, Audit};
    use syn::visit::Visit;

    /// Return the total and ordered gap names for a single unexpanded fixture.
    fn inspect(source: &str) -> (usize, Vec<String>) {
        let mut audit = Audit::new();
        audit.visit_file(&syn::parse_file(source).unwrap());
        assert!(audit.error.is_none());
        (
            audit.total,
            audit.missing.into_iter().map(|(_, _, name)| name).collect(),
        )
    }

    /// Keep nested items and each tuple slot, excluding the surrounding module items.
    #[test]
    fn scope_and_tuple_fields() {
        let (count, gaps) = inspect(
            r#"
            struct Outside(u8);
            fn f() {
                /// The enum is documented separately.
                enum E {
                    #[doc = "Payload"] A(u8, #[doc = "tag"] u8, u8),
                    B { named: usize },
                }
                if true { fn nested() { const N: u8 = 1; } }
                type Tail = E;
            }
            const OUTSIDE: u8 = 0;
        "#,
        );
        assert_eq!(count, 10);
        assert_eq!(
            gaps,
            [
                "tuple field",
                "tuple field",
                "B",
                "named",
                "nested",
                "N",
                "Tail"
            ]
        );
    }

    /// Include associated and foreign items and declarations in disabled branches.
    #[test]
    fn local_members_and_disabled_items() {
        let (count, gaps) = inspect(
            r#"
            impl Outside {
                fn method() {
                    #[cfg(any())] struct S;
                    trait T { type E; fn get(); }
                    impl T for S { type E = (); fn get() {} }
                    extern "C" { fn read(); static flag: u8; }
                    macro_rules! make { () => { struct Generated; } }
                    make!();
                }
            }
        "#,
        );
        assert_eq!(count, 9);
        assert_eq!(
            gaps,
            ["S", "T", "E", "get", "E", "get", "read", "flag", "make"]
        );
    }

    /// Each key owns its attributes. The final semicolon is optional.
    /// A documented key still needs prose on functions in its initializer.
    #[test]
    fn thread_local_keys_and_initializers() {
        let (count, gaps) = inspect(
            r#"
            std::thread_local! {
                static OUTER: u8 = { const INNER: u8 = 1; INNER };
            }
            fn run() {
                thread_local! {
                    /// Initializer calls a local function.
                    static A: u8 = { fn first() -> u8 { 1 } first() };
                    static B: u8 = const { 2 }
                }
                ::std::thread_local!(static C: u8 = 3;);
                #[cfg(any())]
                std::thread_local! { #[doc(hidden)] pub(crate) static D: u8 = 4; }
                another::thread_local! { unknown syntax }
                macro_rules! outer { () => { thread_local! { static E: u8 = 5; } } }
            }
        "#,
        );
        assert_eq!(count, 7);
        assert_eq!(gaps, ["INNER", "first", "B", "C", "D", "outer"]);
    }

    /// A readable prefix cannot establish coverage of an unreadable key list.
    #[test]
    fn unreadable_thread_local_invalidates_counts() {
        let mut audit = Audit::new();
        audit.visit_file(&syn::parse_quote! {
            fn run() { thread_local! { static A: u8 = 1; static B: u8 = ; } }
        });
        assert!(audit.error.is_some());
    }

    /// A block-local replay schema needs its own description even inside
    /// a documented function. Keep both uses of the same name distinct.
    #[test]
    fn local_replay_rows_require_attached_prose() {
        let (count, gaps) = inspect(
            r#"
            /// Check the replay.
            fn satisfied() { const ROWS: [Kind; 2] = [Bound, Equality]; }
            fn other() {
                /// This replay starts with an equality.
                const ROWS: [Kind; 2] = [Equality, Bound];
            }
        "#,
        );
        assert_eq!(count, 2);
        assert_eq!(gaps, ["ROWS"]);
    }

    /// Metadata, conditional text and unevaluated expressions cannot close gaps.
    #[test]
    fn only_nonblank_literal_prose_counts() {
        let (count, gaps) = inspect(
            r#"
            const _: () = {
                #[doc(hidden)] fn hidden() {}
                #[doc = " "] fn empty() {}
                #[doc = include_str!("note")] fn external() {}
                #[cfg_attr(test, doc = "test only")] fn conditional() {}
                #[doc(alias = "alternative")] fn alias() {}
                #[doc = "first"] #[doc = ""] fn described() {}
            };
        "#,
        );
        assert_eq!(count, 6);
        assert_eq!(gaps, ["hidden", "empty", "external", "conditional", "alias"]);
    }

    /// A missing terminator, an empty path or a non-Rust input invalidates the scan.
    #[test]
    fn incomplete_inputs_fail() {
        for paths in ["", "\0", "src/main.rs", "src/main.rs\0\0", "Cargo.toml\0"] {
            assert!(scan(paths).is_err(), "{paths:?}");
        }
        assert_eq!(scan("src/rustdoc_locals.rs\0"), Ok(true));
    }
}

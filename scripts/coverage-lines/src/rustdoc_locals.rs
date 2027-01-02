//! Check literal documentation inside Rust blocks or throughout source files.
//!
//! Private Rustdoc omits function-local items. Parse the original files so
//! disabled branches and nested declarations remain visible. This pass
//! reads `thread_local!` keys, `proptest!` cases, `fuzz_target!` closures and
//! `counted_bindings!` methods. It cannot expand macros, follow module paths
//! or evaluate attribute expressions.
//! Review those separately alongside the compiler's output.

use proc_macro2::{Punct, Spacing, TokenTree};
use std::{
    fs,
    io::{self, Read},
    process::ExitCode,
};
use syn::{
    parse::ParseStream,
    spanned::Spanned,
    visit::{self, Visit},
    Attribute, Expr, Lit, Meta, Token,
};

/// Count each occurrence, even when several share a name or line.
struct Audit {
    /// True inside a block, or at every depth for an all-items inventory.
    active: bool,
    /// Number of eligible declarations in this file.
    total: usize,
    /// One-based source line, column and name for each gap.
    missing: Vec<(usize, usize, String)>,
    /// First unreadable recognized invocation, which invalidates the file's counts.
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
    /// Start at file scope. By default only entering a block enables counting.
    fn new(all_items: bool) -> Self {
        Self {
            active: all_items,
            total: 0,
            missing: Vec::new(),
            error: None,
        }
    }

    /// Locate gaps at the identifier or the type of an unnamed field.
    fn check(&mut self, name: impl ToString, span: proc_macro2::Span, attrs: &[Attribute]) {
        if !self.active {
            return;
        }
        self.total += 1;
        if !has_prose(attrs) {
            let pos = span.start();
            self.missing
                .push((pos.line, pos.column + 1, name.to_string()));
        }
    }

    /// Visit expressions in proptest's pattern/strategy and pattern/type forms.
    /// Delimiters and commas belong to the invocation, including a trailing comma.
    fn property_inputs(&mut self, input: ParseStream<'_>) -> syn::Result<()> {
        let args;
        syn::parenthesized!(args in input);
        loop {
            self.visit_pat(&args.call(syn::Pat::parse_single)?);
            if args.peek(Token![in]) {
                args.parse::<Token![in]>()?;
                self.visit_expr(&args.parse()?);
            } else {
                args.parse::<Token![:]>()?;
                self.visit_type(&args.parse()?);
            }
            if args.is_empty() {
                break;
            }
            args.parse::<Token![,]>()?;
            if args.is_empty() {
                break;
            }
        }
        Ok(())
    }

    /// Read named cases at the invocation's scope or an anonymous closure.
    /// Visit each written configuration once even when several cases share it.
    /// Parsing establishes source coverage only, independent of macro expansion.
    fn properties(&mut self, input: ParseStream<'_>) -> syn::Result<()> {
        if input.is_empty() || input.peek(Token![#]) || input.peek(Token![fn]) {
            for attr in input.call(Attribute::parse_inner)? {
                if !attr.path().is_ident("proptest_config") {
                    return Err(syn::Error::new_spanned(attr, "expected proptest_config"));
                }
                self.visit_expr(&attr.parse_args()?);
            }
            while !input.is_empty() {
                let attrs = input.call(Attribute::parse_outer)?;
                input.parse::<Token![fn]>()?;
                let name: syn::Ident = input.parse()?;
                self.check(&name, name.span(), &attrs);
                self.property_inputs(input)?;
                self.visit_block(&input.parse()?);
            }
        } else {
            if !input.peek(Token![|]) && !input.peek(Token![move]) {
                self.visit_expr(&input.parse()?);
                input.parse::<Token![,]>()?;
            }
            input.parse::<Option<Token![move]>>()?;
            input.parse::<Token![|]>()?;
            self.property_inputs(input)?;
            input.parse::<Token![|]>()?;
            self.visit_expr(&input.parse()?);
        }
        Ok(())
    }

    /// Read each key as a static, including attributes and initializer blocks.
    fn thread_locals(&mut self, node: &syn::Macro) -> syn::Result<()> {
        // The macro accepts a final key without the semicolon required by ItemStatic.
        let mut tokens = node.tokens.clone();
        if !tokens.is_empty()
            && !matches!(tokens.clone().into_iter().last(), Some(TokenTree::Punct(p)) if p.as_char() == ';')
        {
            tokens.extend([TokenTree::Punct(Punct::new(';', Spacing::Alone))]);
        }
        let parse = |input: ParseStream<'_>| {
            while !input.is_empty() {
                self.visit_item_static(&input.parse::<syn::ItemStatic>()?);
            }
            Ok(())
        };
        syn::parse::Parser::parse2(parse, tokens)
    }

    /// Visit the optional libFuzzer initializer and the callback as written.
    /// The generated entry points have no declarations at this source site.
    fn fuzz_target(&mut self, input: ParseStream<'_>) -> syn::Result<()> {
        if input.peek(syn::Ident) {
            let key: syn::Ident = input.parse()?;
            if key != "init" {
                return Err(syn::Error::new(key.span(), "expected init"));
            }
            input.parse::<Token![:]>()?;
            self.visit_expr(&input.parse()?);
            input.parse::<Token![,]>()?;
        }
        self.visit_expr_closure(&input.parse()?);
        Ok(())
    }

    /// Skip the receiving class reference, then visit each authored Rust
    /// method once. The wasm32 adapters need a separate expansion check.
    fn counted_bindings(&mut self, input: ParseStream<'_>) -> syn::Result<()> {
        input.parse::<syn::Ident>()?;
        input.parse::<Token![;]>()?;
        while !input.is_empty() {
            self.visit_impl_item_fn(&input.parse()?);
        }
        Ok(())
    }
}

/// Inspect a declaration at its identifier and continue through its children.
/// Function and method names live in the signature.
macro_rules! named {
    ($($method:ident: $ty:ident $(.$field:ident)*),+ $(,)?) => {$(
        #[doc = concat!("Check the identifier and attributes of each `syn::",
                        stringify!($ty), "` in scope, then visit its children in source order.")]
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
        let enclosing = self.active;
        self.active = true;
        visit::visit_block(self, block);
        self.active = enclosing;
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

    /// Count a named definition without traversing its template. Dispatch
    /// unnamed invocations to the supported source grammars.
    fn visit_item_macro(&mut self, node: &'ast syn::ItemMacro) {
        if let Some(id) = &node.ident {
            self.check(id, id.span(), &node.attrs);
        } else {
            self.visit_macro(&node.mac);
        }
    }

    /// Match source paths without resolving imports. Keep nested failures
    /// even when the outer invocation parses successfully.
    fn visit_macro(&mut self, node: &'ast syn::Macro) {
        if self.error.is_some() {
            return;
        }
        let matches_path = |namespace: &str, name: &str| {
            let mut path = node.path.segments.iter();
            match (path.next(), path.next(), path.next()) {
                (Some(key), None, None) => key.ident == name,
                (Some(ns), Some(key), None) => ns.ident == namespace && key.ident == name,
                _ => false,
            }
        };
        let (name, result) = if matches_path("proptest", "proptest") {
            (
                "proptest",
                node.parse_body_with(|input: ParseStream<'_>| self.properties(input)),
            )
        } else if matches_path("libfuzzer_sys", "fuzz_target") {
            (
                "fuzz_target",
                node.parse_body_with(|input: ParseStream<'_>| self.fuzz_target(input)),
            )
        } else if node.path.is_ident("counted_bindings") {
            (
                "counted_bindings",
                node.parse_body_with(|input: ParseStream<'_>| self.counted_bindings(input)),
            )
        } else if matches_path("std", "thread_local") {
            ("thread_local", self.thread_locals(node))
        } else {
            return;
        };
        if let Err(error) = result {
            self.error.get_or_insert_with(|| {
                syn::Error::new(error.span(), format!("{name}!: {error}"))
            });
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
fn scan(paths: &str, all_items: bool) -> Result<bool, String> {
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
        let mut audit = Audit::new(all_items);
        audit.visit_file(&file);
        if let Some(error) = audit.error {
            return Err(format!("{path:?}:{}: {error}", error.span().start().line));
        }
        total += audit.total;
        missing += audit.missing.len();
        for (line, column, name) in audit.missing {
            println!("{path:?}:{line}:{column}: missing literal documentation for {name}");
        }
    }
    let scope = if all_items { "parsed" } else { "block-local" };
    println!(
        "{}/{total} {scope} declarations have literal documentation",
        total - missing
    );
    Ok(missing == 0)
}

/// Select the default block scan or include file-scope items with `--all-items`.
/// Exit with 1 for documentation gaps and 2 for invalid arguments or input.
fn main() -> ExitCode {
    let mut args = std::env::args_os().skip(1);
    let all_items = match args.next() {
        None => false,
        Some(arg) if arg == "--all-items" && args.next().is_none() => true,
        _ => {
            eprintln!("usage: rustdoc-locals [--all-items]");
            return ExitCode::from(2);
        },
    };
    let mut paths = String::new();
    match io::stdin()
        .read_to_string(&mut paths)
        .map_err(|e| e.to_string())
        .and_then(|_| scan(&paths, all_items))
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
        inspect_scope(source, false)
    }

    /// Preserve source order in either scope without opening a fixture file.
    fn inspect_scope(source: &str, all_items: bool) -> (usize, Vec<String>) {
        let mut audit = Audit::new(all_items);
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

    /// The macro generates a function at the invocation site. Its configuration,
    /// strategies and body can each contain separate block-local declarations.
    #[test]
    fn property_cases_and_strategy_blocks() {
        let source = r#"
            #[cfg(any())] fn inactive() {}
            ::proptest::proptest! {
                #![proptest_config({ const RUNS: u32 = 8; config(RUNS) })]
                #[test]
                fn property((x, y) in { fn pair() {} pair() }, n: u8,) {
                    struct Local(u8);
                    thread_local!(static KEY: u8 = 0);
                }
                /// Keep a second case with its own attributes.
                #[test]
                fn documented(a in 1..2) { type Inner = u8; }
            }
            fn outer() {
                proptest! { #[test] fn nested(x in 0..2) {} }
                other::proptest! { fn ignored() {} }
            }
        "#;
        let (count, gaps) = inspect(source);
        assert_eq!(count, 7);
        assert_eq!(
            gaps,
            [
                "RUNS",
                "pair",
                "Local",
                "tuple field",
                "KEY",
                "Inner",
                "nested"
            ]
        );
        let (count, gaps) = inspect_scope(source, true);
        assert_eq!(count, 11);
        assert_eq!(
            gaps,
            [
                "inactive",
                "RUNS",
                "property",
                "pair",
                "Local",
                "tuple field",
                "KEY",
                "Inner",
                "outer",
                "nested"
            ]
        );
    }

    /// Closure patterns carry no item name. Keep declarations in all expressions,
    /// including a const block in a type and a disabled helper in the body.
    #[test]
    fn property_closures() {
        let (count, gaps) = inspect(
            r#"
            fn run() {
                proptest!(|(x in 1..2)| { fn first() {} });
                proptest::proptest!({ static CFG: u8 = 2; config(CFG) },
                    move |(y: [u8; { const LEN: usize = 2; LEN }])| {
                        #[cfg(any())] fn second() {}
                    });
            }
        "#,
        );
        assert_eq!(count, 4);
        assert_eq!(gaps, ["first", "CFG", "LEN", "second"]);
    }

    /// Reject a truncated case even when a previous function parsed successfully.
    #[test]
    fn unreadable_property_invalidates_counts() {
        let mut audit = Audit::new(false);
        audit.visit_file(&syn::parse_quote! {
            proptest! {
                fn ok(x in 0..2) {}
                fn broken(y in) {}
            }
        });
        assert!(audit.error.is_some());
    }

    /// The fixed interval decoder defines a type and the primitive root
    /// driver defines two macros inside their callbacks. Count these even
    /// when the entry point itself exists only after expansion.
    #[test]
    fn fuzz_callback_declarations() {
        let source = r#"
            fuzz_target!(|data: &[u8]| {
                type Fixed = FixedInterval<i32, 30>;
            });
            libfuzzer_sys::fuzz_target!(|data: [u64; 2]| {
                macro_rules! fixed { () => { fn generated() {} } }
                /// Check the directed root before replay.
                macro_rules! ieee { () => {} }
            });
            ::libfuzzer_sys::fuzz_target!(init: { fn setup() {} setup() },
                |input: [u8; { const LEN: usize = 2; LEN }]| -> () {
                    #[cfg(any())] fn disabled() {}
                });
            fuzz_target!(|bytes| check(bytes));
            other::fuzz_target!(unknown syntax);
        "#;
        for all_items in [false, true] {
            let (count, gaps) = inspect_scope(source, all_items);
            assert_eq!(count, 6);
            assert_eq!(gaps, ["Fixed", "fixed", "setup", "LEN", "disabled"]);
        }
    }

    /// Check each Rust binding at its method name. The class, JS name
    /// and generated adapter are references or expansion products.
    #[test]
    fn binding_methods_and_local_helpers() {
        let source = r#"
            counted_bindings! { Shape;
                #[js_export(js_refine, refine)]
                pub fn refine(&self, n: u32) -> Mesh {
                    fn validate() {}
                    build(n)
                }
                #[doc = "Construct a sampled disk."]
                #[js_export(js_circle, circle)]
                pub fn circle(n: usize) -> Shape { build(n) }
            }
            foreign::counted_bindings! { another grammar }
        "#;
        let (count, gaps) = inspect(source);
        assert_eq!(count, 1);
        assert_eq!(gaps, ["validate"]);
        let (count, gaps) = inspect_scope(source, true);
        assert_eq!(count, 3);
        assert_eq!(gaps, ["refine", "validate"]);
    }

    /// Neither a valid prefix nor a successful outer parse can conceal
    /// a failed scan. Preserve the first nested diagnostic.
    #[test]
    fn malformed_driver_or_binding_invalidates_counts() {
        for (source, name) in [
            ("fuzz_target!(init: setup(), |x|);", "fuzz_target"),
            (
                "libfuzzer_sys::fuzz_target!(start: f(), |x| {});",
                "fuzz_target",
            ),
            (
                "counted_bindings! { Mesh; pub fn valid() {} pub fn }",
                "counted_bindings",
            ),
            (
                "fuzz_target!(|x| { thread_local!(static A: u8 = ;); });",
                "thread_local",
            ),
        ] {
            let mut audit = Audit::new(true);
            audit.visit_file(&syn::parse_file(source).unwrap());
            let diagnostic = audit.error.unwrap().to_string();
            assert!(diagnostic.starts_with(&format!("{name}!:")), "{diagnostic}");
        }
    }

    /// File-scope syntax cannot credit a separate module body or an unevaluated
    /// include. Inline inner prose belongs to the module, never its child.
    #[test]
    fn declaration_site_documentation() {
        let (count, gaps) = inspect_scope(
            r#"
            //! File introduction.
            mod separate;
            #[doc = include_str!("README.md")] mod guide {}
            mod inline {
                //! Inline introduction.
                fn helper() {}
            }
            thread_local! { static KEY: u8 = 0; }
        "#,
            true,
        );
        assert_eq!(count, 5);
        assert_eq!(gaps, ["separate", "guide", "helper", "KEY"]);
    }

    /// A readable prefix cannot establish coverage of an unreadable key list.
    #[test]
    fn unreadable_thread_local_invalidates_counts() {
        let mut audit = Audit::new(false);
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
            assert!(scan(paths, false).is_err(), "{paths:?}");
        }
        assert_eq!(scan("src/rustdoc_locals.rs\0", false), Ok(true));
        assert_eq!(scan("src/rustdoc_locals.rs\0", true), Ok(true));
    }
}

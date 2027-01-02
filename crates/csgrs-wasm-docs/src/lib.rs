//! Document the ABI hooks that wasm-bindgen 0.2.126 generates for csgrs.
//!
//! Apply [`export`] only during Rustdoc expansion. The ordinary binding
//! attribute remains in charge of executable code. Other generator versions
//! keep their own expansion because their vector conversions can differ.

#![forbid(unsafe_code)]

use proc_macro2::TokenStream;
use quote::quote;
use syn::{ImplItem, Item, Meta};

/// Attach descriptions to the six descriptor and array conversion members
/// of an exported class or numeric enum during documentation generation.
///
/// Place this immediately above a bare `#[wasm_bindgen]` on a csgrs type.
/// The reviewed types have no inheritance, field options or string tags.
/// The generator supplies all implementations. A changed member set in the
/// reviewed generator is an error. Other versions pass through unchanged.
#[proc_macro_attribute]
pub fn export(
    args: proc_macro::TokenStream,
    input: proc_macro::TokenStream,
) -> proc_macro::TokenStream {
    if !args.is_empty() {
        return quote!(compile_error!("export takes no arguments");).into();
    }
    if wasm_bindgen_shared::version() != "0.2.126" {
        return input;
    }
    expand(input.into())
        .unwrap_or_else(syn::Error::into_compile_error)
        .into()
}

/// Keep the struct itself alongside the output of the binding derive.
/// Enum expansion already includes the declaration. Preserve upstream diagnostics.
fn expand(input: TokenStream) -> syn::Result<TokenStream> {
    let mut item: Item = syn::parse2(input)?;
    let (attrs, class) = match &mut item {
        Item::Struct(s) => (&mut s.attrs, true),
        Item::Enum(e) => (&mut e.attrs, false),
        _ => {
            return Err(syn::Error::new_spanned(
                item,
                "expected a struct or numeric enum",
            ));
        }
    };
    let Some(i) = attrs
        .iter()
        .position(|a| a.path().is_ident("wasm_bindgen") && matches!(a.meta, Meta::Path(_)))
    else {
        return Err(syn::Error::new_spanned(
            item,
            "expected a bare wasm_bindgen attribute",
        ));
    };
    attrs.remove(i);
    let guide = if class {
        include_str!("struct_abi.md")
    } else {
        include_str!("enum_abi.md")
    };
    attrs.push(syn::parse_quote!(#[doc = #guide]));
    let generated = if class {
        wasm_bindgen_macro_support::expand_struct_marker(quote!(#[wasm_bindgen()] #item))
            .map(|impls| quote!(#item #impls))
    } else {
        wasm_bindgen_macro_support::expand(TokenStream::new(), quote!(#item))
    };
    let tokens = match generated {
        Ok(tokens) => tokens,
        Err(diagnostic) => return Ok(quote!(#diagnostic)),
    };
    let mut file: syn::File = syn::parse2(tokens)?;
    document(&mut file, class)?;
    Ok(quote!(#file))
}

/// Require one occurrence of each reviewed member. Keep existing attributes
/// and supply prose when there is no nonblank literal description. An alias
/// alone cannot document a conversion. Computed prose needs expansion review.
fn document(file: &mut syn::File, class: bool) -> syn::Result<()> {
    let mut seen = std::collections::BTreeSet::new();
    for entry in &mut file.items {
        let Item::Impl(block) = entry else { continue };
        let Some((_, path, _)) = &block.trait_ else {
            continue;
        };
        let Some(segment) = path.segments.last() else {
            continue;
        };
        let name = segment.ident.to_string();
        for member in &mut block.items {
            let (attrs, ident) = match member {
                ImplItem::Fn(f) => (&mut f.attrs, &f.sig.ident),
                ImplItem::Type(t) => (&mut t.attrs, &t.ident),
                _ => continue,
            };
            let method = ident.to_string();
            let Some(prose) = description(&name, &method, class) else {
                continue;
            };
            if !seen.insert((name.clone(), method)) {
                return Err(syn::Error::new_spanned(ident, "duplicate binding member"));
            }
            let described = attrs.iter().any(|attr| {
                let Meta::NameValue(doc) = &attr.meta else {
                    return false;
                };
                let syn::Expr::Lit(expr) = &doc.value else {
                    return false;
                };
                doc.path.is_ident("doc")
                    && matches!(&expr.lit, syn::Lit::Str(s) if !s.value().trim().is_empty())
            });
            if !described {
                attrs.push(syn::parse_quote!(#[doc = #prose]));
            }
        }
    }
    if seen.len() != 6 {
        return Err(syn::Error::new_spanned(
            file,
            "expected all six binding members",
        ));
    }
    Ok(())
}

/// Describe ownership and errors separately for class wrappers and numeric tags.
fn description(trait_name: &str, member: &str, class: bool) -> Option<&'static str> {
    Some(match (trait_name, member, class) {
        ("WasmDescribe", "describe", true) => {
            "Emit the exported class name as a Rust struct descriptor for the binding generator."
        }
        ("WasmDescribe", "describe", false) => {
            "Emit the enum name and the unused discriminant reserved for absence."
        }
        ("WasmDescribeVector", "describe_vector", true) => {
            "Describe a vector of JavaScript references bearing this class name."
        }
        ("WasmDescribeVector", "describe_vector", false) => {
            "Describe a vector of JavaScript values carrying numeric tags."
        }
        ("VectorIntoWasmAbi", "Abi", _) => {
            "Outbound representation of the owned boxed slice of JavaScript values."
        }
        ("VectorFromWasmAbi", "Abi", _) => {
            "Inbound representation of the owned boxed slice of JavaScript values."
        }
        ("VectorIntoWasmAbi", "vector_into_abi", true) => {
            "Move each value into a JavaScript wrapper in order and transfer the array to the glue. \
             Storage grows with the number of elements."
        }
        ("VectorIntoWasmAbi", "vector_into_abi", false) => {
            "Convert each discriminant to a JavaScript number in order and transfer the array to the glue. \
             Storage grows with the number of elements."
        }
        ("VectorFromWasmAbi", "vector_from_abi", true) => {
            "Consume the wrappers in order and allocate a boxed slice of Rust values. \
             A wrong class or conflicting borrow can throw after earlier values have moved.\n\n\
             # Safety\n\n\
             Pass the matching glue's live, uniquely owned array exactly once. \
             Each wrapper must be able to relinquish its native value."
        }
        ("VectorFromWasmAbi", "vector_from_abi", false) => {
            "Allocate a boxed slice of variants in array order. Numbers are cast to the underlying \
             integer before matching. Fractions truncate toward zero, NaN becomes zero \
             and out-of-range numbers saturate. The resulting tag can be valid. \
             Non-numbers and unmatched tags throw.\n\n\
             # Safety\n\n\
             Pass the matching glue's live, uniquely owned array exactly once."
        }
        _ => return None,
    })
}

#[cfg(test)]
mod tests {
    //! Exercise the real generator, including its unsafe inbound ownership contract.

    use super::*;

    /// Keep the original code and all attributes other than the inserted comments.
    /// Both classes and enums must receive all six descriptions.
    #[test]
    fn generated_implementations_change_only_by_the_six_descriptions() {
        for (input, class, condition) in [
            (
                quote!(
                    pub struct Point {
                        value: u32,
                    }
                ),
                true,
                "conflicting borrow",
            ),
            (
                quote!(
                    pub enum Decision {
                        Yes,
                        No,
                    }
                ),
                false,
                "truncate",
            ),
        ] {
            let raw = if class {
                wasm_bindgen_macro_support::expand_struct_marker(quote!(#[wasm_bindgen()] #input))
            } else {
                wasm_bindgen_macro_support::expand(TokenStream::new(), input)
            };
            let Ok(raw) = raw else {
                panic!("valid binding input")
            };
            let mut original: syn::File = syn::parse2(raw).unwrap();
            let before = quote!(#original).to_string();
            document(&mut original, class).unwrap();
            let annotated = quote!(#original).to_string();
            assert!(annotated.contains(condition));
            assert_eq!(annotated.matches("# Safety").count(), 1);
            document(&mut original, class).unwrap();
            assert_eq!(annotated, quote!(#original).to_string());
            let mut count = 0;
            for item in &mut original.items {
                let Item::Impl(block) = item else { continue };
                for member in &mut block.items {
                    let attrs = match member {
                        ImplItem::Fn(f) => &mut f.attrs,
                        ImplItem::Type(t) => &mut t.attrs,
                        _ => continue,
                    };
                    let old = attrs.len();
                    attrs.retain(|a| !a.path().is_ident("doc"));
                    count += old - attrs.len();
                }
            }
            assert_eq!(count, 6);
            assert_eq!(quote!(#original).to_string(), before);
        }
    }

    /// An alias and a blank line cannot explain an unsafe conversion.
    /// Keep both attributes and any existing substantive description.
    #[test]
    fn metadata_does_not_replace_inbound_safety_docs() {
        let Ok(tokens) = wasm_bindgen_macro_support::expand(
            TokenStream::new(),
            quote! { pub enum Tag { A, B } },
        ) else {
            panic!("valid numeric enum");
        };
        let mut file: syn::File = syn::parse2(tokens).unwrap();
        for item in &mut file.items {
            let Item::Impl(block) = item else { continue };
            for member in &mut block.items {
                let ImplItem::Fn(f) = member else { continue };
                if f.sig.ident == "vector_from_abi" {
                    f.attrs.push(syn::parse_quote!(#[doc(alias = "inbound")]));
                    f.attrs.push(syn::parse_quote!(#[doc = "  "]));
                } else if f.sig.ident == "vector_into_abi" {
                    f.attrs
                        .push(syn::parse_quote!(#[doc = "Existing outbound description."]));
                }
            }
        }
        document(&mut file, false).unwrap();
        let once = quote!(#file).to_string();
        assert!(once.contains("alias = \"inbound\""));
        assert!(once.contains("Existing outbound description."));
        assert!(!once.contains(description("VectorIntoWasmAbi", "vector_into_abi", false).unwrap()));
        assert_eq!(once.matches("# Safety").count(), 1);
        document(&mut file, false).unwrap();
        assert_eq!(once, quote!(#file).to_string());
    }

    /// Refuse inputs outside the reviewed attribute form and incomplete member sets.
    #[test]
    fn unexpected_expansions_cannot_silently_inherit_prose() {
        assert!(expand(quote!(
            pub struct Unmarked;
        ))
        .is_err());
        assert!(expand(quote!(
            #[wasm_bindgen(js_name = Alias)]
            pub struct Renamed;
        ))
        .is_err());
        let mut partial: syn::File = syn::parse_quote! {
            impl WasmDescribe for Foo { fn describe() {} }
        };
        assert!(document(&mut partial, true).is_err());
        partial.items.push(partial.items[0].clone());
        assert!(document(&mut partial, true).is_err());
    }
}

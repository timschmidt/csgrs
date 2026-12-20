# Part 21 dependency decision — 2026-10-15

Implement the required syntax locally. Neither inspected parser preserves exact
numeric lexemes in its AST or exposes caller-selected admission limits. Adopting
one would require replacing the numeric carrier and recursive collection paths.
No upstream implementation, schema file or third-party fixture is copied.

| Candidate | Inspected snapshot | Decision |
| --- | --- | --- |
| Ruststep | `cd89e5a7cd9a6baadcb456392a5888f4cbc6b707` | Not adopted; numeric demotion and oversized-integer panic reproduced |
| step-p21 | `2baab1148970a4a328429a0a5f1e459c979e77ba` | Not adopted; same decisive numeric failures reproduced |

The [Ruststep token parser](https://github.com/ricosjp/ruststep/blob/cd89e5a7cd9a6baadcb456392a5888f4cbc6b707/ruststep/src/parser/token.rs)
converts real tokens to `f64`, integers/exponents to `i64`, and uses `expect` on
integer conversion. Its public parse entry point has no budget argument.
The [fork's token parser](https://github.com/virtualritz/step-p21/blob/2baab1148970a4a328429a0a5f1e459c979e77ba/crates/step-p21/src/parser/token.rs)
retains those choices. Both source snapshots accept the shared hand-authored
escaped-apostrophe, empty-aggregate, complex-instance and forward-reference
fixtures. This observation concerns their repository snapshots, not a claim
about older published releases.

The isolated probe compiles both snapshots and feeds the same literals. Both
round `9007199254740993.0` to `9007199254740992`, convert `1.E400` to infinity and
`1.E-400` to zero. Both panic for the tested integer literals
`9223372036854775808` and `184467440737095516160000`; the probe catches those
panics. These are correctness probes, not comparative performance benchmarks.
They are enough to reject the candidates for authoritative exact import.
No hostile-depth execution or upstream WASM qualification is inferred.

Both manifests identify Apache-2.0 licensing. Their READMEs exclude schema and
STEP fixture directories from the project license's scope. The review copies
none of those resources. Generated schemas, broader entity mapping and external
interoperability fixtures require their own provenance checks.

## Local implementation and regression coverage

The local implementation keeps source slices and flat preorder parameter nodes.
Immediate-child iteration skips whole subtrees using recorded end indices;
parsing and writing use explicit heap frames. This design avoids recursive
parameter-tree destruction as well as recursive parsing. IDs use a compact
sorted index; arbitrary entity numbers cannot request sparse arrays. Caller
limits apply before adding nodes, frames, records, instances and sections.
The existing Hyperreal `Rational` parser owns exact numeric conversion after
separate digit/exponent admission; the IO layer adds no scalar backend.

The [syntax tests](../tests/part21.rs) preserve all five numeric probes
above through parsing and serialization. They compare the large integers
against exact integer expressions and the two extreme exponents against
`10^400` and its reciprocal. Numeric admission counts every significand
digit, including zeros, and the absolute exponent even for a zero value.
The [STEP error tests](../tests/error_sources.rs) distinguish a caller's
exponent refusal from Hyperreal's own expansion guard after admission.

The syntax layer preserves encoded strings and unknown records. It accepts
unresolved references and leaves header interpretation to the caller.
The [typed reader](STEP_MAPPING.md#units-and-text) checks the standard
header and DATA declarations, decodes supported text directives and
resolves dependencies of a selected import. Neither layer provides full
Part 21 or AP242 validation. Extended sections remain unsupported.

The [Part 21 edition 3 reference](https://www.steptools.com/stds/step/IS_final_p21e3.html)
was checked for token rules and entity identity. Clauses 6.4.4.3 and 11.2 require
nonzero identifiers unique across the exchange; leading zeros do not change
identity. Clause 6.4.6 specifies zero padding on the left of binary payloads.
The lexer checks the nonzero u64 range and padding bits and distinguishes
exchange delimiters from record and type keywords. The parser rejects
duplicate definitions across DATA sections after sorting the numeric IDs.
The original implementation failed the identifier and padding regressions
before correction. The binary regression checks all 64 combinations of
padding count and first hexadecimal digit. This review covers only those
token rules.

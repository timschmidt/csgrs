# Predicate plots

The gallery compared paths that have since been removed. It remains retired.

A future plotter should keep each `hyperreal::Real` input and its predicate
outcome together. Use the following legend for a decided sample.

| Certainty | Meaning |
| --- | --- |
| `Certainty::Exact` | Structural information, exact arithmetic or certified refinement established the result. |
| `Certainty::Filtered` | A conservative filter certified the result. |
| `Certainty::Approximate` | The policy permitted a terminal approximation. |

Give `PredicateOutcome::Unknown` its own marker and retain the refinement
need. Show the escalation stage separately. In particular,
`Escalation::Refined` can accompany certified refinement or a terminal
approximation. A display coordinate rounded for a pixel must never replace
the input to the predicate.

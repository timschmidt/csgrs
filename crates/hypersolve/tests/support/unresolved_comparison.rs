/// Both signs of the masked dyadic leave a certified real comparison unresolved.
const OPEN: hyperlimit::PredicateRefinement = hyperlimit::PredicateRefinement {
    needed: hyperlimit::RefinementNeed::RealRefinement,
    stage: hyperlimit::Escalation::Undecided,
};

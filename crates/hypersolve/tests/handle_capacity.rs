//! Nonallocating capacity boundaries and the binding and row identities they protect.
use hypersolve::{
    HandleCapacityError, Problem, SketchSolveProblem, SymbolId, VariableId, certify_candidate,
    context_from_problem,
};

/// An admitted count must fit both the host length and the last occupied 32-bit index.
/// A failed request leaves the ordinal and symbol of the next real insertion available.
#[test]
fn variable_batch_checks_the_last_occupied_index() {
    let mut model = Problem::default();
    let capacity = usize::try_from(u64::from(u32::MAX) + 1).unwrap_or(usize::MAX);
    assert_eq!(model.check_variable_capacity(capacity), Ok(()));
    assert_eq!(model.add_variable("first", 5.into()), VariableId(0));
    assert_eq!(model.check_variable_capacity(capacity - 1), Ok(()));
    assert_eq!(
        model.check_variable_capacity(capacity),
        Err(HandleCapacityError::Variables)
    );
    assert_eq!(model.add_variable("next", 7.into()), VariableId(1));
    assert_eq!(model.variables[1].symbol, SymbolId(1));
}

/// Check each sketch table independently, simultaneous denial order, and the exact
/// parameter names, symbol identities and row attribution after retrying a smaller batch.
#[test]
fn sketch_batch_capacity_preserves_compound_entity_and_constraint_handles() {
    let capacity = usize::try_from(u64::from(u32::MAX) + 1).unwrap_or(usize::MAX);
    let mut sketch = SketchSolveProblem::new();
    assert_eq!(sketch.check_capacity(capacity, capacity, capacity), Ok(()));
    let p = sketch.add_point2d("p", 1.into(), 2.into());
    let first = sketch.add_points_coincident("self", p, p);
    assert_eq!(
        sketch.check_capacity(capacity - 2, capacity - 1, capacity - 1),
        Ok(())
    );
    for (parameters, entities, constraints, error) in [
        (
            capacity - 1,
            capacity,
            capacity,
            HandleCapacityError::Parameters,
        ),
        (0, capacity, capacity, HandleCapacityError::Entities),
        (0, 0, capacity, HandleCapacityError::Constraints),
    ] {
        assert_eq!(
            sketch.check_capacity(parameters, entities, constraints),
            Err(error)
        );
    }
    sketch.check_capacity(10, 4, 1).unwrap();
    assert_eq!(sketch.add_distance("d", 3.into()).0, 1);
    assert_eq!(sketch.add_normal2d("n", 1.into(), 0.into()).0, 2);
    let q = sketch.add_point3d("q", 4.into(), 5.into(), 6.into());
    assert_eq!(q.0, 3);
    assert_eq!(
        sketch
            .add_normal3d("frame", 1.into(), 0.into(), 0.into(), 0.into())
            .0,
        4
    );
    let second = sketch.add_points_coincident("self3", q, q);
    assert_eq!((first.0, second.0), (0, 1));
    let lowered = sketch.lower_to_problem();
    let names: Vec<_> = lowered
        .problem
        .variables
        .iter()
        .map(|v| v.name.as_str())
        .collect();
    assert_eq!(
        names,
        [
            "p.x", "p.y", "d.value", "n.x", "n.y", "q.x", "q.y", "q.z", "frame.w", "frame.x",
            "frame.y", "frame.z"
        ]
    );
    let component_values = [1, 2, 3, 1, 0, 4, 5, 6, 1, 0, 0, 0];
    for (index, (parameter, variable)) in sketch
        .parameters()
        .iter()
        .zip(&lowered.problem.variables)
        .enumerate()
    {
        let expected = u32::try_from(index).unwrap();
        assert_eq!(parameter.handle.0, expected);
        assert_eq!(variable.id, VariableId(expected));
        assert_eq!(variable.symbol, SymbolId(expected));
        assert_eq!(
            parameter.value,
            hyperreal::Real::from(component_values[index])
        );
        assert_eq!(variable.value, parameter.value);
    }
    let sources: Vec<_> = lowered.rows.iter().map(|row| row.constraint).collect();
    assert_eq!(sources, [first, first, second, second, second]);
    assert!(
        certify_candidate(
            &lowered.problem.analyze(),
            &context_from_problem(&lowered.problem)
        )
        .all_satisfied()
    );
}

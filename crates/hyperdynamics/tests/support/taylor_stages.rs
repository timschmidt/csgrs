//! Check retained Lie coefficients independently of the order selection strategy.

use hyperdynamics::field::taylor_flow::FlowTaylorProgram;

/// Compare with a fresh preparation, then derive the row and partial-request
/// layout directly from the time and state bindings, including the remainder.
/// A fresh program alone would reproduce a systematic indexing error.
pub fn check_preparation<const N: usize>(
    program: &FlowTaylorProgram<N>,
    fresh: &FlowTaylorProgram<N>,
) {
    let identity = program.identity();
    assert_eq!(identity, fresh.identity());
    assert_eq!(program.order(), fresh.order());
    assert_eq!(program.stages().len(), program.order() + 1);
    assert_eq!(program.stages().len(), fresh.stages().len());
    for (i, (a, b)) in program.stages().iter().zip(fresh.stages()).enumerate() {
        assert_eq!(a.degree(), i + 1);
        assert_eq!(a.degree(), b.degree());
        assert_eq!(a.outputs(), b.outputs());
        assert_eq!(a.program().definition(), b.program().definition());
        if i == 0 {
            assert!(a.derivatives().is_none() && b.derivatives().is_none());
            assert_eq!(a.program().definition(), identity.source());
            assert_eq!(*a.outputs(), std::array::from_fn(|row| row));
            continue;
        }
        let previous = &program.stages()[i - 1];
        let partials = a.derivatives().unwrap();
        let reference = b.derivatives().unwrap();
        assert_eq!(partials.requests(), reference.requests());
        assert_eq!(
            partials.source().definition(),
            reference.source().definition()
        );
        assert_eq!(
            partials.program().definition(),
            reference.program().definition()
        );

        let source = previous.program().definition();
        assert!(std::ptr::eq(partials.source().definition(), source));
        let outputs = &partials.program().definition().outputs;
        assert!(outputs.starts_with(&source.outputs));
        assert_eq!(outputs.len(), source.outputs.len() + N * (N + 1));
        assert_eq!(partials.requests().len(), N * (N + 1));
        for (row, &output) in previous.outputs().iter().enumerate() {
            let variables =
                std::iter::once(identity.time()).chain(identity.state().iter().copied());
            for (column, variable) in variables.enumerate() {
                let index = row * (N + 1) + column;
                let request = &partials.requests()[index];
                assert_eq!(request.output, output);
                assert_eq!(request.powers, [(variable, 1)]);
                assert_eq!(
                    partials.coefficient_output(index),
                    Some(source.outputs.len() + index)
                );
            }
        }
        assert_eq!(partials.coefficient_output(partials.requests().len()), None);
        let stage = a.program().definition();
        assert!(stage.outputs.starts_with(outputs));
        assert_eq!(stage.outputs.len(), outputs.len() + N);
        assert_eq!(*a.outputs(), std::array::from_fn(|row| outputs.len() + row));
    }
}

/// Compare the common prefix of a parent and a restricted or continued program.
/// Pointer equality checks storage reuse separately from the formula checks above.
/// Neither the stage records nor the coefficient wrappers need the same address.
pub fn check_shared_prefix<const N: usize>(
    program: &FlowTaylorProgram<N>,
    parent: &FlowTaylorProgram<N>,
) {
    for (a, b) in program.stages().iter().zip(parent.stages()) {
        assert!(std::ptr::eq(
            a.program().definition(),
            b.program().definition()
        ));
        match (a.derivatives(), b.derivatives()) {
            (Some(a), Some(b)) => {
                assert!(std::ptr::eq(a.requests(), b.requests()));
                assert!(std::ptr::eq(
                    a.source().definition(),
                    b.source().definition()
                ));
                assert!(std::ptr::eq(
                    a.program().definition(),
                    b.program().definition()
                ));
            }
            (None, None) => {}
            _ => panic!("derivative association changed"),
        }
    }
}

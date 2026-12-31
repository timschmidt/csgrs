#![no_main]
//! Replay up to eight rectangular cuts on integer stock, including point and
//! segment inputs. Check every stage against a disjoint cover of unit cells.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]

use hyperlimit::{Point2, PredicatePolicy};
use hyperpath::{RectangularPocket, rectangular_rest_material_graph};
use hyperreal::{Rational, Real};
use libfuzzer_sys::fuzz_target;

/// Embed a signed integer as an exact rational scalar.
fn r(value: i64) -> Real {
    Real::new(Rational::new(value))
}

/// Pair integer coordinates for a stock or cutter corner.
fn p(x: i64, y: i64) -> Point2 {
    Point2::new(r(x), r(y))
}

/// Decode a bounded coordinate in the inclusive range −16 through 47.
fn coord(byte: u8) -> i64 {
    i64::from(byte % 64) - 16
}

/// Read four bytes as two opposite corners, including zero-extent rectangles.
fn ordered_rect(bytes: &[u8]) -> Option<RectangularPocket> {
    if bytes.len() < 4 {
        return None;
    }
    let x0 = coord(bytes[0]);
    let y0 = coord(bytes[1]);
    let x1 = coord(bytes[2]);
    let y1 = coord(bytes[3]);
    Some(
        RectangularPocket::new(
            p(x0.min(x1), y0.min(y1)),
            p(x0.max(x1), y0.max(y1)),
            PredicatePolicy::STRICT,
        )
        .expect("ordered integer corners"),
    )
}

/// Index an exact integer boundary within the byte-generated 64-coordinate grid.
fn grid_index(coordinate: &Real) -> usize {
    let integer = coordinate
        .exact_rational_ref()
        .unwrap()
        .to_big_integer()
        .unwrap();
    let value = i64::try_from(integer).unwrap();
    assert!((-16..=47).contains(&value));
    (value + 16) as usize
}

/// Mark covered open unit cells and require disjoint interiors for every returned piece.
fn cover(pieces: &[RectangularPocket]) -> [u64; 64] {
    let mut rows = [0_u64; 64];
    for piece in pieces {
        let left = grid_index(&piece.min().x);
        let right = grid_index(&piece.max().x);
        let columns = ((1_u64 << (right - left)) - 1) << left;
        for row in &mut rows[grid_index(&piece.min().y)..grid_index(&piece.max().y)] {
            assert_eq!(*row & columns, 0);
            *row |= columns;
        }
    }
    rows
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 8 {
        return;
    }

    let stock = match ordered_rect(&data[0..4]) {
        Some(stock) => stock,
        None => return,
    };
    let mut cutters = Vec::new();
    for chunk in data[4..].chunks(4).take(8) {
        if let Some(cutter) = ordered_rect(chunk) {
            cutters.push(cutter);
        }
    }
    if cutters.is_empty() {
        return;
    }

    let mut expected = cover(std::slice::from_ref(&stock));
    let cutter_cells: Vec<_> = cutters
        .iter()
        .map(|c| cover(std::slice::from_ref(c)))
        .collect();
    let graph = rectangular_rest_material_graph(stock.clone(), cutters, PredicatePolicy::STRICT)
        .expect("integer rectangle rest graph should certify");
    assert!(graph.all_area_certified());
    assert_eq!(
        graph.removed_area() + graph.remaining_area(),
        stock.width() * stock.height()
    );
    assert_eq!(graph.stages().len(), cutter_cells.len());
    assert_eq!(graph.stock(), &stock);
    assert_eq!(graph.cutters().len(), cutter_cells.len());
    for (index, stage) in graph.stages().iter().enumerate() {
        assert_eq!(stage.cutter_index(), index);
        assert_eq!(stage.cutter(), &graph.cutters()[index]);
        assert_eq!(cover(stage.before()), expected);
        assert!(stage.area_certification().all_satisfied());
        assert_eq!(stage.cuts().len(), stage.before().len());
        let mut removed = [0_u64; 64];
        for (subject, cut) in stage.cuts().iter().enumerate() {
            assert_eq!(cut.subject_index, subject);
            assert_eq!(&cut.difference.subject, &stage.before()[subject]);
            assert_eq!(&cut.difference.cutter, stage.cutter());
            if let Some(piece) = &cut.removed {
                assert_ne!(piece.min().x, piece.max().x);
                assert_ne!(piece.min().y, piece.max().y);
                for (row, cells) in removed.iter_mut().zip(cover(std::slice::from_ref(piece))) {
                    assert_eq!(*row & cells, 0);
                    *row |= cells;
                }
            }
        }
        for ((row, cut), removed) in expected.iter_mut().zip(cutter_cells[index]).zip(removed) {
            assert_eq!(removed, *row & cut);
            *row &= !cut;
        }
        assert_eq!(cover(stage.after()), expected);
        for piece in stage.after() {
            assert_ne!(piece.min().x, piece.max().x);
            assert_ne!(piece.min().y, piece.max().y);
        }
    }
    assert_eq!(cover(graph.remaining()), expected);
});

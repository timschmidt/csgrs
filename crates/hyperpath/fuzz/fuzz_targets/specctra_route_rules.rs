//! Use six bytes to vary rule scope, signed dimensions and grid denominator.
//! Check exact record replay and the first rejected field at each boundary.
#![cfg_attr(doc, doc = include_str!("../../../../fuzz/driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(data: &[u8]) -> ()`")]
#![no_main]

use hyperpath::{
    NetId, SpecctraGridRouteRuleRecord, SpecctraImportError, SpecctraParseError, SpecctraRuleField,
    TraceLayer, parse_specctra_grid_route_records, serialize_specctra_grid_route_rule_records,
    specctra_grid_route_rule_record,
};
use libfuzzer_sys::fuzz_target;

/// Decode one signed-byte rule dimension before validating the grid record.
fn signed(byte: u8) -> i64 {
    i64::from(i8::from_ne_bytes([byte]))
}

fuzz_target!(|data: &[u8]| {
    if data.len() < 6 {
        return;
    }

    if let Ok(text) = std::str::from_utf8(data) {
        let _ = parse_specctra_grid_route_records(text);
    }

    let rule = SpecctraGridRouteRuleRecord {
        net: if data[0] & 1 == 0 {
            Some(NetId(u32::from(data[1])))
        } else {
            None
        },
        layer: if data[0] & 2 == 0 {
            Some(TraceLayer(u16::from(data[2] % 32)))
        } else {
            None
        },
        clearance: signed(data[3]),
        width: signed(data[4]),
        grid_denominator: u64::from(data[5] % 32),
    };

    let text = serialize_specctra_grid_route_rule_records(&[rule]);
    let parsed = parse_specctra_grid_route_records(&text);
    let exact = specctra_grid_route_rule_record(rule);
    let field = if rule.clearance < 0 {
        Some(SpecctraRuleField::Clearance)
    } else if rule.width < 0 {
        Some(SpecctraRuleField::Width)
    } else {
        None
    };
    if let Some(field) = field {
        assert_eq!(exact, Err(SpecctraImportError::NegativeRuleValue(field)));
        // Text validates the denominator before lowering the signed dimensions.
        assert_eq!(
            parsed,
            Err(if rule.grid_denominator == 0 {
                SpecctraParseError::InvalidGrid
            } else {
                SpecctraParseError::NegativeRuleValue(field)
            })
        );
    } else if rule.grid_denominator == 0 {
        assert_eq!(exact, Err(SpecctraImportError::InvalidGrid));
        assert_eq!(parsed, Err(SpecctraParseError::InvalidGrid));
    } else {
        assert_eq!(parsed.unwrap().rules, vec![rule]);
        assert_eq!(exact.unwrap().net, rule.net);
    }
});

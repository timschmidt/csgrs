//! Compare GenCAD and IPC-2581 evidence at the package report boundary.

use super::{package_diagnostics as package, package_warning as warning};
use crate::report::{Report, report_summary};
use std::path::Path;

/// Read comma-separated counts by whole key and exact value, rejecting
/// repeated keys and allowing the diagnostic to include review advice.
fn counts(name: &str, text: &str, code: &str, expected: &str) {
    let rows = package(name, text);
    let message = &warning(&rows, code).message;
    let fields = message
        .split_once(": ")
        .unwrap()
        .1
        .split(';')
        .next()
        .unwrap()
        .split(", ")
        .collect::<Vec<_>>();
    for pair in expected.split_whitespace() {
        let key = pair.split_once('=').unwrap().0;
        let values = fields
            .iter()
            .copied()
            .filter(|f| f.split_once('=').unwrap().0 == key)
            .collect::<Vec<_>>();
        assert_eq!(values, [pair], "{message}");
    }
}

/// Supply a valid report without findings for both companion writers.
fn empty_report() -> Report {
    Report {
        files: vec![],
        inputs: vec![],
        diagnostics: vec![],
        coverage: Default::default(),
        violation_count: 0,
        waived_count: 0,
        waived_violations: vec![],
        summary: report_summary(&[], 0),
        violations: vec![],
    }
}

/// Check the in-tree writer and reader together. The identifier follows
/// the keyword, including TESTPIN records generated from actual IPC data.
#[test]
fn exchange_evidence_gencad_review() {
    let ipc = crate::ipc356::parse_ipc356_report(
        "317 /GND U1 1 X010000Y020000D000600 ACCESS=TOP MASK=OPEN FEATURE=SMD\n327 /VCC U2 2 X030000Y040000D000600 ACCESS=BOTTOM FEATURE=VIA\n",
        Path::new("test.ipc"),
    );
    let text = crate::gencad_review::report_to_gencad_review(&empty_report(), &[ipc]).unwrap();
    counts(
        "review.gencad",
        &text,
        "gencad-summary",
        "unique-components=2 unique-signals=2 unique-testpoints=2 testpoint-records=2",
    );
}

/// Reduced from KiCad's offset export. Placement and drawing commands
/// describe one component. NODE statements connect the three signals.
#[test]
fn exchange_evidence_gencad_blocks() {
    counts(
        "fixture.cad",
        "$COMPONENTS\nCOMPONENT \"D1\"\nDEVICE \"DEV_fixture\"\nPLACE 0 0\nLAYER TOP\nROTATION 0\nSHAPE \"fixture\" 0 0\nTEXT 0 0 0.05 0 0 SILKSCREEN_TOP \"D1\"\nSHEET \"RefDes: D1, Value: \"\n$ENDCOMPONENTS\n$SIGNALS\nSIGNAL \"GND\"\nNODE \"D1\" \"1\"\nSIGNAL \"X1Y2\"\nNODE \"D1\" \"2\"\nSIGNAL \"D99\"\nNODE \"D1\" \"3\"\n$ENDSIGNALS\n$ROUTES\nROUTE \"GND\"\nTRACK TRACK1270000\nVIA VIA1270000.635000.101 0.3 -0.4 ALL 0.025 via1\n$ENDROUTES\n",
        "gencad-summary",
        "component-records=1 unique-components=1 signal-records=3 unique-signals=3 route-records=1",
    );
}

/// Punctuation and spaces inside a quoted identity survive tokenization.
#[test]
fn exchange_evidence_gencad_identity() {
    counts(
        "test.cad",
        r#"$NETS
"Power rail" U1
"Power;rail" U2
"Power,rail" U3
"Power rail" U4
"power rail" U5
"Power \"rail\"" U6
$ENDNETS"#,
        "gencad-summary",
        "signal-records=6 unique-signals=5",
    );
}

/// Quoted keywords are compact identifiers, including comment-like names.
#[test]
fn exchange_evidence_gencad_aliases() {
    counts(
        "board.gencad",
        "$PARTS\nPART \"A\"\npart \"B\"\n$ENDPARTS\n$PROBES\nPROBE \"TP1\"\nPROBE \"TP2\"\n$ENDPROBES\n$COMPONENTS\n\"COMPONENT\" 1 2\n\"COMMENT\" 3 4\n$ENDCOMPONENTS",
        "gencad-summary",
        "unique-parts=2 unique-testpoints=2 unique-components=2",
    );
}

/// A leading byte order mark is outside the first section name.
#[test]
fn exchange_evidence_gencad_bom() {
    counts(
        "board.gencad",
        "\u{feff}$COMPONENTS\nC1\n$ENDCOMPONENTS",
        "gencad-summary",
        "sections=1 component-records=1",
    );
}

/// Section names are whole words. Extensions cannot mimic declared roles.
#[test]
fn exchange_evidence_gencad_sections() {
    counts(
        "board.gencad",
        "$COMPANY\nName\n$PARTITION\npart\n$MAGNET\nnet\n$CONTEST\nTP\n$ROUTER\nline\n$BOARDING\n",
        "gencad-summary",
        "sections=6 board=0 components=0 parts=0 signals=0 routes=0 test=0",
    );
}

/// Only unquoted decimal tokens in active data contribute. Huge exponents
/// require no power construction or conversion through binary floating point.
#[test]
fn exchange_evidence_gencad_decimal() {
    counts(
        "board.gencad",
        "OUTSIDE 3 4\n$BOARD\nLINE NaN inf\nLINE 1 ; 2 3\nLINE 3 # 4\nTEXT \"4 5 6 7\"\nLINE -.25 1e999999999999999999999999999999\nLINE 1. +2E-4\n$ENDBOARD\nLINE 1 2",
        "gencad-summary",
        "coordinate-like-records=2",
    );
}

/// Withhold all totals when a declaration cannot supply a name.
#[test]
fn exchange_evidence_gencad_missing_name() {
    for bad in [
        "SIGNAL",
        "SIGNAL \"\"",
        "SIGNAL ; absent",
        "SIGNAL \"broken",
        "SIGNAL \"OK\"suffix",
    ] {
        let rows = package(
            "board.gencad",
            &format!("$SIGNALS\nSIGNAL A\n{bad}\n$ENDSIGNALS"),
        );
        assert_eq!(warning(&rows, "gencad-invalid-record").line, Some(3));
        assert!(!rows.iter().any(|r| r.code.ends_with("-summary")));
    }
}

/// An explicit mismatched closer cannot silently change the active section.
#[test]
fn exchange_evidence_gencad_end() {
    let rows = package("board.gencad", "$NETS\nNET GND\n$ENDPARTS\n");
    assert_eq!(warning(&rows, "gencad-invalid-record").line, Some(3));
    assert!(!rows.iter().any(|r| r.code.ends_with("-summary")));
}

/// Scan exchange suffixes before reading artwork or IPC-D-356 keywords.
#[test]
fn exchange_evidence_gencad_names() {
    for name in [
        "outline.gencad",
        "board.GCD",
        "ipc356.gencad",
        "ipc2581.gencad",
        "copper_fixture.cad",
    ] {
        counts(
            name,
            "$NETS\nVDD\n$ENDNETS\n",
            "gencad-summary",
            "signals=1 unique-signals=1",
        );
    }
}

/// A named XML export is exchange material even on a copper or test layer.
#[test]
fn exchange_evidence_ipc_names() {
    for name in [
        "copper.ipc2581",
        "outline_ipc2581.xml",
        "ipc356_dpmx.xml",
        "fixture_ipc2581.xml",
    ] {
        counts(
            name,
            "<IPC-2581><Net name=\"A\"/></IPC-2581>",
            "ipc2581-summary",
            "nets=1",
        );
    }
}

/// No parser success may accompany an invalid or unsupported document.
fn reject(text: &str, code: &str) {
    let rows = package("ipc2581.xml", text);
    assert_eq!(rows.len(), 1, "{rows:?}");
    warning(&rows, code);
}

/// An empty document cannot establish a manufacturing handoff.
#[test]
fn exchange_evidence_ipc_missing() {
    for xml in ["", " \n<!-- metadata -->", "<?xml version=\"1.0\"?>"] {
        reject(xml, "ipc2581-xml-invalid");
    }
}

/// Never publish partial counts when EOF arrives inside an element.
#[test]
fn exchange_evidence_ipc_open() {
    reject("<IPC-2581>\n<Layer name=\"L1\"/>", "ipc2581-xml-invalid");
}

/// Extra roots or non-markup data outside the root invalidate the inventory.
#[test]
fn exchange_evidence_ipc_document() {
    for xml in [
        "<IPC-2581/><IPC-2581/>",
        "before<IPC-2581/>",
        "<IPC-2581/>outside",
        "<IPC-2581/><![CDATA[bad]]>",
    ] {
        reject(xml, "ipc2581-xml-invalid");
    }
}

/// Skip no broken attribute, even on unrelated metadata.
#[test]
fn exchange_evidence_ipc_attributes() {
    for attr in [
        "name='top' name='bottom'",
        "name=unquoted",
        "extra",
        "name='&missing;'",
        "name='<'",
    ] {
        reject(
            &format!("<IPC-2581><Layer {attr}/></IPC-2581>"),
            "ipc2581-xml-invalid",
        );
    }
}

/// Distinct prefixes for the same expanded name do not make two attributes.
#[test]
fn exchange_evidence_ipc_namespace_errors() {
    for xml in [
        "<p:IPC-2581/>",
        "<IPC-2581 bad:x='0'/>",
        "<IPC-2581 xmlns:a='urn:test' xmlns:b='urn:test' a:id='1' b:id='2'/>",
    ] {
        reject(xml, "ipc2581-xml-invalid");
    }
}

/// Check entity references even in text outside the counted attributes.
#[test]
fn exchange_evidence_ipc_entities() {
    for xml in [
        "<IPC-2581>&undeclared;</IPC-2581>",
        "<IPC-2581>&#0;</IPC-2581>",
        "<IPC-2581>bad\u{0}text</IPC-2581>",
    ] {
        reject(xml, "ipc2581-xml-invalid");
    }
}

/// Multiple or misplaced declarations cannot reset the XML version.
#[test]
fn exchange_evidence_ipc_declarations() {
    for xml in [
        "<?xml version='1.0'?><?xml version='1.0'?><IPC-2581/>",
        "<IPC-2581><?xml version='1.0'?></IPC-2581>",
        "<?xml version='9.0'?><IPC-2581/>",
    ] {
        reject(xml, "ipc2581-xml-invalid");
    }
}

/// A review companion, arbitrary XML and a foreign root are distinct
/// from a candidate manufacturing document.
#[test]
fn exchange_evidence_ipc_root() {
    let review = crate::ipc2581_review::report_to_ipc2581_review(&empty_report()).unwrap();
    for xml in [
        &review[..],
        "<html><Layer/></html>",
        "<IPC-2581 xmlns='urn:foreign'/>",
    ] {
        reject(xml, "ipc2581-unsupported-root");
    }
}

/// Count matching namespaces, ignore foreign extensions and normalize
/// character references before comparing unique names.
#[test]
fn exchange_evidence_ipc_namespaces() {
    let text = "<i:IPC-2581 xmlns:i='http://webstds.ipc.org/2581' xmlns:e='urn:other'><e:Layer name='extra'/><Layer name='unqualified'/><i:Layer name='F.Cu' e:id='excluded'/><i:Layer name='F.&#67;u'/><i:Net name='N' e:ref='x'/></i:IPC-2581>";
    counts("ipc2581.xml", text, "ipc2581-summary", "layers=2 nets=1");
    counts(
        "ipc2581.xml",
        text,
        "ipc2581-design-evidence",
        "named-layers=1 named-nets=1 refdes=0",
    );
}

/// KiCad's BOM RefDes names and packageRef spellings are distinct evidence
/// from the software that wrote the file and the part number it placed.
#[test]
fn exchange_evidence_ipc_packages() {
    let text = "<IPC-2581><SoftwarePackage name='KiCad'/><RefDes name='R1' packageRef='PKG:A'/><Component refDes='U1' part='OTHER' packageRef='PKG:B'/><Package name='PKG:B'/></IPC-2581>";
    counts(
        "ipc2581.xml",
        text,
        "ipc2581-design-evidence",
        "refdes=2 package-names=2",
    );
}

/// Exclude false keyword matches such as Padstack, Magnet and Score.
#[test]
fn exchange_evidence_ipc_vocabulary() {
    let text = "<IPC-2581><Layer/><PadstackDef/><Magnet name='north'/><Player/><Partition/><SoftwarePackage name='tool'/><Score value='1'/><StackupLayer name='Top'/><LogicalNet name='A'/></IPC-2581>";
    counts(
        "ipc2581.xml",
        text,
        "ipc2581-summary",
        "layers=2 stackup-like=1 nets=1 components=0 packages=0",
    );
    counts(
        "ipc2581.xml",
        text,
        "ipc2581-design-evidence",
        "named-layers=1 named-nets=1 material-like=0",
    );
}

/// Unrelated attributes and values cannot imply dimensions, units or materials.
#[test]
fn exchange_evidence_ipc_keys() {
    let text = "<IPC-2581><Layer name='IN' score='x' opportunity='MM' weight='123' composition='x'/><Component refDes='R1' packageRef='PKG'/></IPC-2581>";
    counts(
        "ipc2581.xml",
        text,
        "ipc2581-design-evidence",
        "coordinate-like=0 unit-like=0 material-like=0 thickness-like=0 package-names=1",
    );
}

/// Preserve hashes inside compact net names, including active-low suffixes.
#[test]
fn exchange_evidence_gencad_hash() {
    counts(
        "board.gencad",
        "$NETS\nRESET# U1\nRESET U2\nV#1 U3\nV#2 U4\n$ENDNETS",
        "gencad-summary",
        "signal-records=4 unique-signals=4",
    );
}

/// Free text following a comment keyword is not a quoted declaration.
#[test]
fn exchange_evidence_gencad_comment() {
    counts(
        "board.gencad",
        "$NETS\nCOMMENT 1\" spacing on pins 2 3\nVCC\n$ENDNETS",
        "gencad-summary",
        "signal-records=1 coordinate-like-records=0",
    );
}

/// Report the start of the failing event in the original UTF-8 source.
#[test]
fn exchange_evidence_ipc_line() {
    let rows = package(
        "board.ipc2581",
        "\u{feff}<?xml version='1.0'?>\r\n<IPC-2581>\r\n<!-- β -->\r\n<Net\n name='one' name='two'/></IPC-2581>",
    );
    assert_eq!(warning(&rows, "ipc2581-xml-invalid").line, Some(4));
    assert_eq!(rows.len(), 1);
}

/// Declaration pseudo-attributes must be unique, ordered and supported.
#[test]
fn exchange_evidence_ipc_declaration_fields() {
    for attributes in [
        "version='1.0' version='1.1'",
        "version='1.0' encoding='UTF-8' encoding='UTF-8'",
        "version='1.0' standalone='maybe'",
        "version='1.0' other='x'",
    ] {
        reject(
            &format!("<?xml {attributes}?><IPC-2581/>"),
            "ipc2581-xml-invalid",
        );
    }
}

/// Raw controls and duplicate XML declarations invalidate a drawing.
#[test]
fn exchange_evidence_svg_document() {
    for (xml, line) in [
        ("<svg>\n<path id='bad\u{7}'/></svg>", 2),
        ("<?xml version='1.0'?>\n<?xml version='1.0'?><svg/>", 2),
        ("<svg>\n<text>bad]]>text</text></svg>", 2),
    ] {
        let rows = super::tests::drawing_reports("svg", xml);
        assert_eq!(rows.len(), 1, "{rows:?}");
        assert_eq!(rows[0].code, "drawing::svg-invalid", "{rows:?}");
        assert_eq!(rows[0].line, Some(line));
    }
}

/// Normalize escaped punctuation and preserve XML 1.1 numeric references
/// while checking literal controls in text that does not affect the tally.
#[test]
fn exchange_evidence_ipc_xml_versions() {
    counts(
        "board.ipc2581",
        "<?xml version='1.1' encoding='UTF-8' standalone='yes'?><IPC-2581><Net name='A&lt;B'/><Net name='A&#60;B'/><Note>&#x1;</Note></IPC-2581>",
        "ipc2581-design-evidence",
        "named-nets=1",
    );
    reject(
        "<IPC-2581><Note>&#x1;</Note></IPC-2581>",
        "ipc2581-xml-invalid",
    );
}

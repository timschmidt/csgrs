//! Try strict Gerber import and triangulation. Require a certified import
//! with empty stroke channels. Nonempty material can fail to triangulate.
//! An empty region must yield empty mesh buffers. Check successful triangles
//! in the XY plane without inferring exact source fidelity.
#![cfg_attr(doc, doc = include_str!("../driver.md"))]
#![cfg_attr(doc, doc = "\n\n`fn __libfuzzer_sys_run(bytes: &[u8]) -> ()`")]
#![no_main]

use libfuzzer_sys::fuzz_target;

fuzz_target!(|bytes: &[u8]| {
    let session = csgrs::Csg::strict();
    if let Ok(outcome) =
        csgrs::io::gerber::import_gerber_with_context(bytes, session.context())
    {
        let (region, strings, paths) = session.record(outcome);
        assert_eq!(session.certainty(), csgrs::GeometryCertainty::Certified);
        assert!(strings.is_empty() && paths.is_empty());
        csgrs_fuzz::profile::check_triangulation(&region, &session);
    }
});

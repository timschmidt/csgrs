//! IPC-2581 handoff evidence from a selected XML vocabulary. Totals
//! measure markup, not validated objects or physical geometry. Keep
//! the complete UTF-8 file and distinct names and values in memory.
//! No total work or memory limit is imposed.

use super::{handoff_warning, xml};
use crate::report::Diagnostic;
use std::collections::BTreeSet;
use std::path::Path;

/// Return parser warnings for one source. A read failure, invalid XML
/// or unsupported root suppresses all success and inventory messages.
pub(super) fn diagnostics(path: &Path, source: &str) -> Vec<Diagnostic> {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(error) => {
            return vec![handoff_warning(
                source,
                "ipc2581-unreadable",
                None,
                format!("IPC-2581 handoff file could not be read: {error}"),
            )];
        }
    };
    let summary = match xml::scan::<Summary>(&text) {
        Ok(summary) => summary,
        Err((line, error)) => {
            return vec![handoff_warning(
                source,
                "ipc2581-xml-invalid",
                Some(line),
                format!("IPC-2581 handoff XML could not be parsed: {error}"),
            )];
        }
    };
    if !summary.accepted {
        return vec![handoff_warning(
            source,
            "ipc2581-unsupported-root",
            None,
            format!(
                "Unsupported IPC-2581 document element or namespace: {}",
                summary.root
            ),
        )];
    }
    let mut rows = vec![handoff_warning(
        source,
        "ipc2581-present",
        None,
        format!(
            "IPC-2581/DPMX candidate with root {}; HyperDRC records parser evidence but does not import full manufacturing geometry yet",
            summary.root
        ),
    )];
    if [
        summary.layers,
        summary.stackup,
        summary.nets,
        summary.components,
        summary.packages,
    ]
    .iter()
    .any(|&count| count != 0)
    {
        let message = format!(
            "IPC-2581/DPMX parser evidence: layers={}, stackup-like={}, nets={}, components={}, packages={}; \
             review against Gerber/drill/BOM sidecars until full IPC-2581 import is implemented",
            summary.layers, summary.stackup, summary.nets, summary.components, summary.packages
        );
        rows.push(handoff_warning(source, "ipc2581-summary", None, message));
    }
    let evidence = summary.design;
    if evidence != Design::default() {
        let message = format!(
            "IPC-2581/DPMX design evidence: named-layers={}, named-nets={}, refdes={}, package-names={}, \
             drill-like={}, coordinate-like={}, unit-like={}, material-like={}, material-names={}, \
             thickness-like={}, thickness-values={}; evidence is informational until full IPC-2581 object import is implemented",
            evidence.layers.len(),
            evidence.nets.len(),
            evidence.refdes.len(),
            evidence.packages.len(),
            evidence.drill,
            evidence.coordinates,
            evidence.units,
            evidence.material,
            evidence.materials.len(),
            evidence.thickness,
            evidence.thickness_values.len()
        );
        rows.push(handoff_warning(
            source,
            "ipc2581-design-evidence",
            None,
            message,
        ));
    }
    rows
}

/// Structural tag counts. Repeated references contribute even when
/// their identifiers coincide. Stackup layers enter two categories.
#[derive(Default)]
struct Summary {
    /// Original local name of the single document element.
    root: String,
    /// Whether the document uses a recognized root and namespace.
    accepted: bool,
    /// Require descendants to use the root's namespace convention.
    qualified: bool,
    /// Lowercase local name of the current selected opening tag.
    tag: String,
    /// Layer declarations, references, feature groups and stackup layers.
    layers: usize,
    /// Stackup, group and stackup layer tags. Exclude pad stacks.
    stackup: usize,
    /// Net, logical net and physical net tags.
    nets: usize,
    /// Component and part tags, excluding BOM references.
    components: usize,
    /// Package tags, excluding software and BOM containers.
    packages: usize,
    /// Independent attribute counts and distinct spellings.
    design: Design,
}

/// Recognized nonempty attributes on selected elements. Compare
/// normalized, trimmed values case-sensitively without interpreting
/// numbers, resolving references or equating unit conversions.
#[derive(Default, PartialEq)]
struct Design {
    /// Layer names, identifiers and explicit references.
    layers: BTreeSet<String>,
    /// Net names, identifiers and explicit references.
    nets: BTreeSet<String>,
    /// Component references including names on RefDes elements.
    refdes: BTreeSet<String>,
    /// Package identifiers and references, distinct from part numbers.
    packages: BTreeSet<String>,
    /// Nonempty attributes on drill or hole elements and explicit drill keys.
    drill: usize,
    /// Coordinate argument occurrences, including start and end axes.
    coordinates: usize,
    /// Unit and units attributes, regardless of their vocabulary.
    units: usize,
    /// Material tags plus explicit material key occurrences.
    material: usize,
    /// Material names, identifiers and references.
    materials: BTreeSet<String>,
    /// Explicit thickness and copper weight arguments.
    thickness: usize,
    /// Distinct thickness or copper weight spellings.
    thickness_values: BTreeSet<String>,
}

/// Namespace used by KiCad's IPC-2581 export.
const IPC_NS: &str = "http://webstds.ipc.org/2581";

/// Recognize complete local names so unrelated extension terms cannot
/// contribute a substring match.
const LAYERS: &[&str] = &["layer", "layerref", "layerfeature", "stackuplayer"];
/// Named net tags, separate from connections carrying a net attribute.
const NETS: &[&str] = &["net", "logicalnet", "physicalnet", "phynet"];
/// Material and dielectric vocabulary used for names and occurrences.
const MATERIALS: &[&str] = &[
    "material",
    "dielectric",
    "dielectricmaterial",
    "laminate",
    "prepreg",
    "core",
];

impl xml::Inventory for Summary {
    /// Admit the exchange root or its compact aliases, either unqualified
    /// or in the IPC namespace. Ignore foreign elements at any depth.
    fn element(&mut self, root: bool, namespace: Option<&str>, name: &str) -> anyhow::Result<bool> {
        if root {
            self.root = name.to_owned();
            self.qualified = namespace.is_some();
            self.accepted = matches!(name, "IPC-2581" | "IPC2581" | "DPMX")
                && matches!(namespace, None | Some(IPC_NS));
        }
        if !self.accepted || namespace != self.qualified.then_some(IPC_NS) {
            return Ok(false);
        }
        self.tag = name.to_ascii_lowercase();
        let tag = self.tag.as_str();
        self.layers += usize::from(LAYERS.contains(&tag));
        self.stackup += usize::from(matches!(tag, "stackup" | "stackupgroup" | "stackuplayer"));
        self.nets += usize::from(NETS.contains(&tag));
        self.components += usize::from(matches!(tag, "component" | "part"));
        self.packages += usize::from(tag == "package");
        self.design.material += usize::from(MATERIALS.contains(&tag));
        Ok(true)
    }

    /// Restrict bare name and ID attributes to their owning element.
    /// Ignore extension attributes, including schema locations. Explicit
    /// references may appear on other selected elements such as Set.
    fn attribute(
        &mut self,
        _root: bool,
        namespace: Option<&str>,
        key: &str,
        value: std::borrow::Cow<'_, str>,
    ) {
        let value = value.trim();
        if namespace.is_some() || value.is_empty() {
            return;
        }
        let tag = self.tag.as_str();
        let key = key.to_ascii_lowercase();
        let key = key.as_str();
        let named = matches!(key, "name" | "id");
        let d = &mut self.design;
        if (named && LAYERS.contains(&tag))
            || matches!(
                key,
                "layer" | "layerref" | "layerrefdes" | "fromlayer" | "tolayer"
            )
        {
            d.layers.insert(value.to_owned());
        }
        if (named && NETS.contains(&tag)) || matches!(key, "net" | "netname" | "netref") {
            d.nets.insert(value.to_owned());
        }
        if (tag == "refdes" && key == "name")
            || matches!(key, "refdes" | "componentref" | "component" | "designator")
            || (key == "ref" && matches!(tag, "component" | "refdes"))
        {
            d.refdes.insert(value.to_owned());
        }
        if (tag == "package" && named) || matches!(key, "package" | "packagename" | "packageref") {
            d.packages.insert(value.to_owned());
        }
        if matches!(tag, "drill" | "hole" | "padstackholedef" | "drilltool")
            || matches!(
                key,
                "drill" | "drilldiameter" | "holediameter" | "holesize" | "drillsize"
            )
        {
            d.drill += 1;
        }
        if matches!(
            key,
            "x" | "y"
                | "x1"
                | "y1"
                | "x2"
                | "y2"
                | "startx"
                | "starty"
                | "endx"
                | "endy"
                | "centerx"
                | "centery"
                | "location"
                | "position"
                | "coordinate"
                | "coord"
        ) {
            d.coordinates += 1;
        }
        d.units += usize::from(matches!(key, "unit" | "units"));
        let material = matches!(key, "material" | "materialname" | "materialref");
        d.material += usize::from(material || MATERIALS.contains(&key));
        if material || (named && MATERIALS.contains(&tag)) {
            d.materials.insert(value.to_owned());
        }
        if matches!(
            key,
            "thickness" | "overallthickness" | "copperweight" | "copperthickness"
        ) {
            d.thickness += 1;
            d.thickness_values.insert(value.to_owned());
        }
    }
}

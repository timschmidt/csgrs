//! Stage polyline edits in a table or JSON document before applying them to a scene.
//! The table clones retained paths along with the controls. Applying JSON authors
//! fresh polylines from the serialized controls, even if the text matches the preview.

use egui::{ScrollArea, TextEdit, Window};

use crate::geometry::{Polyline, Vertex};
use crate::theme::Theme;

/// Number of polylines exposed by the table and the corresponding JSON envelope.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum EditorLayout {
    /// Edit the first polyline and encode it as a bare object.
    Single,
    /// Edit two side-by-side polylines under the JSON keys `polyline1` and `polyline2`.
    Dual,
    /// Edit a variable-length list under the JSON key `polylines`.
    Multi,
}

impl EditorLayout {
    /// The single offset and dual Boolean tabs edit a prefix. A shared
    /// scene may have additional wires which must survive visible edits.
    fn visible(self, wires: &[Polyline]) -> &[Polyline] {
        let count = match self {
            Self::Single => 1,
            Self::Dual => 2,
            Self::Multi => return wires,
        };
        &wires[..count.min(wires.len())]
    }

    /// Check the inputs consumed by the scene before publication. The
    /// single offset tab also supports open wires for outlines. Both
    /// Boolean operands and the multi-offset rings must be closed.
    pub fn validate(self, wires: &[Polyline]) -> Result<(), String> {
        let minimum = if self == Self::Dual { 2 } else { 1 };
        if wires.len() < minimum {
            return Err(format!("expected at least {minimum} polyline(s)"));
        }
        for (index, wire) in wires.iter().enumerate() {
            wire.validate_editor_record(self != Self::Single)
                .map_err(|error| format!("polyline {index}: {error}"))?;
        }
        Ok(())
    }
}

/// Typed JSON envelope for the ordered Boolean operands. Decode directly
/// so repeated fields are reported before a map can overwrite them.
#[derive(serde::Deserialize, serde::Serialize)]
struct Pair<T> {
    /// First operand, including the minuend for difference.
    polyline1: T,
    /// Second operand, including the subtrahend for difference.
    polyline2: T,
}

/// JSON envelope for the ordered collection in the multi-offset editor.
#[derive(serde::Deserialize, serde::Serialize)]
struct WireList<T> {
    /// All source rings in the order shown by the table.
    polylines: T,
}

/// Window with staged table and JSON edits. Applying a tab publishes its draft to the scene.
pub struct PolylineEditor {
    /// Window caption supplied by the scene.
    title: String,
    /// Selects visible tables, initial window width and JSON shape.
    layout: EditorLayout,
    /// Whether egui should present the window this frame.
    open: bool,
    /// Editable table draft cloned from the scene, including in-memory path snapshots.
    pending: Vec<Polyline>,
    /// Last JSON baseline for the change indicator. Empty on encoding failure.
    current_json: String,
    /// Independently editable JSON text, replaced on a successful apply.
    pending_json: String,
    /// Most recent parse or wire admission failure, shown above either tab.
    draft_error: Option<String>,
    /// Input view selected by the user across frames and window openings.
    tab: EditorTab,
    /// Whether this opening has already copied the current scene into its drafts.
    initialized: bool,
}

/// Draft representation currently shown in the editor window.
#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
enum EditorTab {
    /// Edit handles and closure flags on cloned polylines.
    #[default]
    Table,
    /// Edit the serialized authoring records as multiline text.
    Json,
}

impl PolylineEditor {
    /// Create a closed editor window for one polyline.
    pub fn single(title: &str) -> Self {
        Self::new(title, EditorLayout::Single)
    }

    /// Create a closed editor window for a pair of operands.
    pub fn dual(title: &str) -> Self {
        Self::new(title, EditorLayout::Dual)
    }

    /// Create a closed editor window with add and delete controls for whole polylines.
    pub fn multi(title: &str) -> Self {
        Self::new(title, EditorLayout::Multi)
    }

    /// Initialize empty drafts with the table tab selected. The first opening reads the scene.
    fn new(title: &str, layout: EditorLayout) -> Self {
        Self {
            title: title.to_string(),
            layout,
            open: false,
            pending: Vec::new(),
            current_json: String::new(),
            pending_json: String::new(),
            draft_error: None,
            tab: EditorTab::Table,
            initialized: false,
        }
    }

    /// Refresh both drafts from the visible records, retaining exact
    /// snapshots in the table. Opening or canceling discards stale errors.
    fn reset(&mut self, polylines: &[Polyline]) {
        self.pending = self.layout.visible(polylines).to_vec();
        match self.serialize(&self.pending) {
            Ok(json) => {
                self.current_json = json;
                self.draft_error = None;
            }
            Err(error) => {
                self.current_json.clear();
                self.draft_error = Some(error);
            }
        }
        self.pending_json.clone_from(&self.current_json);
    }

    /// Validate the entire selected draft before changing live geometry.
    /// Only the multi-offset list replaces all slots. On failure leave
    /// both drafts and the original scene available for correction.
    fn apply(&mut self, polylines: &mut Vec<Polyline>) -> Result<(), String> {
        let next = match self.tab {
            EditorTab::Table => {
                self.layout.validate(&self.pending)?;
                self.pending.clone()
            }
            EditorTab::Json => self.parse(&self.pending_json)?,
        };
        let json = self.serialize(&next)?;
        let count = self.layout.visible(polylines).len();
        polylines.splice(..count, next.iter().cloned());
        self.pending = next;
        self.pending_json.clone_from(&json);
        self.current_json = json;
        self.draft_error = None;
        Ok(())
    }

    /// Request display on the next UI frame.
    pub fn show_window(&mut self) {
        self.open = true;
    }

    /// On opening, copy live geometry into the drafts. Draw the selected tab and reset the
    /// initialization flag on close.
    pub fn ui(&mut self, ctx: &egui::Context, polylines: &mut Vec<Polyline>, theme: &Theme) {
        if self.open && !self.initialized {
            self.reset(polylines);
            self.initialized = true;
        }

        let mut open = self.open;
        Window::new(&self.title)
            .open(&mut open)
            .default_width(match self.layout {
                EditorLayout::Single => 760.0,
                EditorLayout::Dual => 860.0,
                EditorLayout::Multi => 920.0,
            })
            .default_height(560.0)
            .resizable(true)
            .show(ctx, |ui| {
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut self.tab, EditorTab::Table, "Table");
                    ui.selectable_value(&mut self.tab, EditorTab::Json, "JSON");
                });
                ui.separator();
                if let Some(error) = &self.draft_error {
                    ui.colored_label(theme.error, error);
                    ui.separator();
                }
                match self.tab {
                    EditorTab::Table => self.table_tab(ui, polylines, theme),
                    EditorTab::Json => self.json_tab(ui, polylines, theme),
                }
            });

        self.open = open;
        if !open {
            self.initialized = false;
        }
    }

    /// Apply a valid table draft or reset both tabs from the live
    /// scene. Incomplete wires can stay in the table while being edited.
    fn table_tab(&mut self, ui: &mut egui::Ui, polylines: &mut Vec<Polyline>, theme: &Theme) {
        ui.horizontal(|ui| {
            if ui.button("Apply Changes").clicked() {
                self.draft_error = self.apply(polylines).err();
            }
            if ui.button("Cancel").clicked() {
                self.reset(polylines);
            }
            if self.pending != self.layout.visible(polylines) {
                ui.colored_label(theme.warning, "Changes pending");
            }
        });
        ui.separator();

        match self.layout {
            EditorLayout::Single => self.single_table(ui),
            EditorLayout::Dual => self.dual_table(ui),
            EditorLayout::Multi => self.multi_table(ui),
        }
    }

    /// Show the first wire, its closure flag and the append action for bulge vertices.
    fn single_table(&mut self, ui: &mut egui::Ui) {
        ensure_len(&mut self.pending, 1);
        ui.horizontal(|ui| {
            if self.pending[0].curve_data.is_empty() && ui.button("Add Vertex").clicked() {
                add_vertex(&mut self.pending[0]);
            }
            ui.checkbox(&mut self.pending[0].is_closed, "Closed");
        });
        ScrollArea::both().show(ui, |ui| vertex_table(ui, &mut self.pending[0]));
    }

    /// Ensure two slots exist and expose the first two handle grids in separate columns.
    fn dual_table(&mut self, ui: &mut egui::Ui) {
        ensure_len(&mut self.pending, 2);
        ui.columns(2, |columns| {
            for (index, column) in columns.iter_mut().enumerate() {
                column.heading(format!("Polyline {}", index + 1));
                column.horizontal(|ui| {
                    if self.pending[index].curve_data.is_empty()
                        && ui.button("Add Vertex").clicked()
                    {
                        add_vertex(&mut self.pending[index]);
                    }
                    ui.checkbox(&mut self.pending[index].is_closed, "Closed");
                });
                ScrollArea::both().show(column, |ui| vertex_table(ui, &mut self.pending[index]));
            }
        });
    }

    /// Edit collapsible loop tables, append a closed one-vertex record or remove the selected loop
    /// after iteration.
    fn multi_table(&mut self, ui: &mut egui::Ui) {
        if ui.button("Add Polyline").clicked() {
            let mut polyline = Polyline::new();
            polyline.is_closed = true;
            add_vertex(&mut polyline);
            self.pending.push(polyline);
        }
        ScrollArea::vertical().show(ui, |ui| {
            let mut delete = None;
            for index in 0..self.pending.len() {
                egui::CollapsingHeader::new(format!("Polyline {}", index + 1))
                    .default_open(index < 3)
                    .show(ui, |ui| {
                        ui.horizontal(|ui| {
                            if self.pending[index].curve_data.is_empty()
                                && ui.button("Add Vertex").clicked()
                            {
                                add_vertex(&mut self.pending[index]);
                            }
                            ui.checkbox(&mut self.pending[index].is_closed, "Closed");
                            if ui.button("Delete").clicked() {
                                delete = Some(index);
                            }
                        });
                        vertex_table(ui, &mut self.pending[index]);
                    });
            }
            if let Some(index) = delete {
                self.pending.remove(index);
            }
        });
    }

    /// Parse on Apply JSON. Success replaces the scene and both drafts. An error leaves the text
    /// available for correction.
    fn json_tab(&mut self, ui: &mut egui::Ui, polylines: &mut Vec<Polyline>, theme: &Theme) {
        ui.horizontal(|ui| {
            if ui.button("Apply JSON").clicked() {
                self.draft_error = self.apply(polylines).err();
            }
            if self.pending_json != self.current_json {
                ui.colored_label(theme.warning, "JSON changes pending");
            }
        });
        ui.separator();
        ui.add_sized(
            ui.available_size(),
            TextEdit::multiline(&mut self.pending_json)
                .font(egui::TextStyle::Monospace)
                .desired_rows(24),
        );
    }

    /// Encode only finite controls so no coordinate silently becomes
    /// JSON null. A missing fixed slot also prevents encoding.
    fn serialize(&self, polylines: &[Polyline]) -> Result<String, String> {
        for (index, wire) in self.layout.visible(polylines).iter().enumerate() {
            wire.validate_finite()
                .map_err(|error| format!("polyline {index}: {error}"))?;
        }
        match self.layout {
            EditorLayout::Single => {
                serde_json::to_string_pretty(polylines.first().ok_or("missing polyline")?)
            }
            EditorLayout::Dual => serde_json::to_string_pretty(&Pair {
                polyline1: polylines.first().ok_or("missing polyline1")?,
                polyline2: polylines.get(1).ok_or("missing polyline2")?,
            }),
            EditorLayout::Multi => serde_json::to_string_pretty(&WireList { polylines }),
        }
        .map_err(|error| format!("failed to encode JSON: {error}"))
    }

    /// Decode a complete object and check every wire before replacing
    /// the scene. Further operation-specific conditions such as region
    /// winding or availability of a requested offset remain separate.
    fn parse(&self, json: &str) -> Result<Vec<Polyline>, String> {
        if !json.trim_start().starts_with('{') {
            return Err("expected a JSON object".into());
        }
        let wires = match self.layout {
            EditorLayout::Single => serde_json::from_str(json).map(|wire| vec![wire]),
            EditorLayout::Dual => serde_json::from_str::<Pair<Polyline>>(json)
                .map(|pair| vec![pair.polyline1, pair.polyline2]),
            EditorLayout::Multi => {
                serde_json::from_str::<WireList<Vec<Polyline>>>(json).map(|list| list.polylines)
            }
        }
        .map_err(|error| format!("failed to parse JSON: {error}"))?;
        self.layout.validate(&wires)?;
        Ok(wires)
    }
}

/// Snapshot the draft rows for one frame. Editing either endpoint updates its
/// incident joint for the next frame, leaving other coincident controls alone.
/// Deletion is available for legacy vertices.
fn vertex_table(ui: &mut egui::Ui, polyline: &mut Polyline) {
    let mut delete = None;
    let handles: Vec<_> = polyline.handles().collect();
    egui::Grid::new(ui.next_auto_id())
        .striped(true)
        .num_columns(4)
        .show(ui, |ui| {
            ui.label("Handle");
            ui.label("X");
            ui.label("Y");
            ui.label("");
            ui.end_row();
            for (index, mut vertex) in handles.into_iter().enumerate() {
                ui.label(index.to_string());
                let x_changed = ui
                    .add(egui::DragValue::new(&mut vertex.x).speed(0.1))
                    .changed();
                let y_changed = ui
                    .add(egui::DragValue::new(&mut vertex.y).speed(0.1))
                    .changed();
                if x_changed || y_changed {
                    polyline.set_handle(index, vertex.x, vertex.y);
                }
                if polyline.curve_data.is_empty() && ui.button("Delete").clicked() {
                    delete = Some(index);
                }
                ui.end_row();
            }
        });
    if let Some(index) = delete {
        polyline.remove(index);
    }
}

/// Append a straight legacy vertex at the origin or ten units above and to the right of the last
/// vertex. Primitive-backed records ignore the append.
fn add_vertex(polyline: &mut Polyline) {
    let vertex = polyline
        .iter_vertexes()
        .next_back()
        .map(|last| Vertex::new(last.x + 10.0, last.y + 10.0, 0.0))
        .unwrap_or_else(|| Vertex::new(0.0, 0.0, 0.0));
    polyline.add(vertex.x, vertex.y, vertex.bulge);
}

/// Pad the draft with empty open polylines until the requested slots exist.
fn ensure_len(polylines: &mut Vec<Polyline>, len: usize) {
    while polylines.len() < len {
        polylines.push(Polyline::new());
    }
}

#[cfg(test)]
mod tests {
    //! Regression checks for typed decoding, joint validation and draft publication.
    use super::*;
    use crate::geometry::CurvePrimitive;

    /// A quadratic cap with a straight closing edge. The signed middle
    /// weight controls whether the unit chart contains a pole.
    fn cap(weight: f64) -> Polyline {
        let start = Vertex::new(0.0, 0.0, 0.0);
        let end = Vertex::new(2.0, 0.0, 0.0);
        Polyline::from_curve_data(
            vec![
                CurvePrimitive::RationalQuadratic {
                    start,
                    control: Vertex::new(1.0, 1.0, 0.0),
                    end,
                    start_weight: 1.0,
                    control_weight: weight,
                    end_weight: 16.0,
                },
                CurvePrimitive::Line {
                    start: end,
                    end: start,
                },
            ],
            true,
        )
    }

    /// The repeated key supplies a valid last value. Decoding through a
    /// generic map would quietly discard the first definition.
    #[test]
    fn authoring_rejects_duplicate_operands_and_weights() {
        for editor in [PolylineEditor::dual("pair"), PolylineEditor::multi("set")] {
            let text = editor.serialize(&[cap(-1.0), cap(2.0)]).unwrap();
            let duplicate = text.replacen(
                "\"control_weight\":",
                "\"control_weight\": 0.0, \"control_weight\":",
                1,
            );
            assert_ne!(duplicate, text);
            assert!(editor.parse(&duplicate).is_err());
            let key = if editor.layout == EditorLayout::Dual {
                "polyline2"
            } else {
                "polylines"
            };
            let duplicate = format!("{{\"{key}\":null,{}", &text[1..]);
            assert!(editor.parse(&duplicate).is_err());
        }
    }

    /// W=(1−5t)² vanishes between the preview samples. Testing only
    /// finite coordinates or the requested sample parameters misses it.
    #[test]
    fn authoring_rejects_zero_weights_and_unsampled_poles() {
        let editor = PolylineEditor::dual("pair");
        for weight in [-4.0, 0.0] {
            let text = editor.serialize(&[cap(-1.0), cap(weight)]).unwrap();
            assert!(editor.parse(&text).is_err());
        }
    }

    /// Failure in the second slot cannot publish the first edit or
    /// replace either draft. The next valid JSON submission can commit.
    #[test]
    fn authoring_apply_rolls_back_and_retries_both_tabs() {
        let original = vec![cap(1.0), cap(2.0), cap(3.0)];
        let mut live = original.clone();
        let mut editor = PolylineEditor::dual("pair");
        editor.reset(&live);
        let baseline = editor.current_json.clone();
        editor.pending[0] = cap(5.0);
        editor.pending[1].is_closed = false;
        let draft = editor.pending.clone();
        assert!(editor.apply(&mut live).unwrap_err().contains("polyline 1"));
        assert_eq!(live, original);
        assert_eq!(editor.pending, draft);
        assert_eq!(editor.pending_json, baseline);

        editor.tab = EditorTab::Json;
        let invalid = editor.serialize(&[cap(6.0), cap(-4.0)]).unwrap();
        editor.pending_json = invalid.clone();
        let error = editor.apply(&mut live).unwrap_err();
        assert!(
            error.contains("polyline 1") && error.contains("denominator"),
            "{error}"
        );
        assert_eq!(live, original);
        assert_eq!(editor.pending, draft);
        assert_eq!(editor.current_json, baseline);
        assert_eq!(editor.pending_json, invalid);

        editor.pending_json = editor.serialize(&[cap(6.0), cap(-1.0)]).unwrap();
        editor.apply(&mut live).unwrap();
        assert_eq!(live, [cap(6.0), cap(-1.0), cap(3.0)]);
        assert_eq!(editor.pending, live[..2]);
        assert_eq!(editor.current_json, editor.pending_json);
        assert_eq!(editor.parse(&editor.current_json).unwrap(), live[..2]);
        assert_eq!(live[1].plot_samples(0.1).unwrap().len(), 26);

        editor.tab = EditorTab::Table;
        editor.pending[0] = cap(1.0);
        editor.apply(&mut live).unwrap();
        assert_eq!(live, [cap(1.0), cap(-1.0), cap(3.0)]);
        assert_eq!(editor.parse(&editor.current_json).unwrap(), live[..2]);
    }

    /// An open offset source can be edited and outlined. A single
    /// vertex has no segment, and a multi-offset list requires rings.
    #[test]
    fn authoring_distinguishes_open_wires_from_rings_and_incomplete_drafts() {
        let mut line = Polyline::new();
        line.add(0.0, 0.0, 0.0);
        let mut editor = PolylineEditor::single("wire");
        let mut live = vec![cap(1.0), cap(2.0)];
        editor.reset(&live);
        editor.pending[0] = line.clone();
        assert!(editor.apply(&mut live).is_err());
        line.add(3.0, 0.0, 0.0);
        editor.pending[0] = line.clone();
        editor.apply(&mut live).unwrap();
        assert_eq!(live, [line.clone(), cap(2.0)]);
        assert_eq!(editor.parse(&editor.current_json).unwrap(), [line.clone()]);
        assert_eq!(live[0].to_curve_string().unwrap().segments().len(), 1);
        let multi = PolylineEditor::multi("rings");
        assert!(multi.parse(&multi.serialize(&[line]).unwrap()).is_err());
        assert!(multi.parse(r#"{"polylines":[]}"#).is_err());
        assert!(
            multi
                .parse(&multi.serialize(&[cap(1.0), cap(-1.0)]).unwrap())
                .is_ok()
        );
    }

    /// A fresh import checks each adjacent pair, even for an open wire.
    /// Moving a joint by one representable step must not bridge the gap.
    #[test]
    fn authoring_checks_exact_adjacency_before_applying_a_draft() {
        let mut wire = cap(-1.0);
        wire.is_closed = false;
        let CurvePrimitive::Line { start, .. } = &mut wire.curve_data[1] else {
            unreachable!()
        };
        start.x = start.x.next_up();
        let editor = PolylineEditor::single("wire");
        let error = editor
            .parse(&editor.serialize(&[wire]).unwrap())
            .unwrap_err();
        assert!(error.contains("disconnected"), "{error}");
    }

    /// Serde JSON encodes nonfinite floats as null. Do not stage an
    /// apparently successful JSON baseline that could never be read back.
    #[test]
    fn authoring_reset_reports_unencodable_coordinates() {
        let mut editor = PolylineEditor::single("wire");
        let mut invalid = cap(1.0);
        invalid.set_handle(1, f64::INFINITY, 1.0);
        editor.reset(&[invalid]);
        assert!(
            editor
                .draft_error
                .as_deref()
                .is_some_and(|e| e.contains("finite"))
        );
        assert!(editor.pending_json.is_empty());
        assert!(editor.pending[0].handle(1).unwrap().x.is_infinite());
        editor.reset(&[cap(1.0)]);
        assert!(editor.draft_error.is_none());
        assert!(!editor.pending_json.is_empty());
    }

    /// The table keeps the native 2⁻⁶⁰ extension. JSON explicitly authors
    /// a new endpoint at one from the displayed controls.
    #[test]
    fn authoring_table_keeps_source_while_json_reauthors() {
        use hypercurve::{CurvePath2, LineSeg2, Point2, Real};
        let end = Point2::new(
            Real::one() + Real::from(2).powi_i64(-60).unwrap(),
            Real::zero(),
        );
        let line = LineSeg2::try_new(Point2::from_values(0, 0), end).unwrap();
        let source = CurvePath2::try_new(vec![line.try_into().unwrap()]).unwrap();
        let mut live = vec![Polyline::from_curve_path(&source, false).unwrap()];
        let mut editor = PolylineEditor::single("wire");
        editor.reset(&live);
        editor.apply(&mut live).unwrap();
        assert_eq!(live[0].to_curve_path().unwrap(), source);
        editor.tab = EditorTab::Json;
        editor.apply(&mut live).unwrap();
        let imported = live[0].to_curve_path().unwrap();
        assert_ne!(imported, source);
        assert_eq!(imported.end(), Point2::from_values(1, 0).into());
    }
}

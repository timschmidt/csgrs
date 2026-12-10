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
    /// Last serialized baseline used by the change indicator and table cancel action.
    current_json: String,
    /// Independently editable JSON text, replaced on a successful apply.
    pending_json: String,
    /// Most recent JSON parse diagnostic shown above either tab.
    json_error: Option<String>,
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
            json_error: None,
            tab: EditorTab::Table,
            initialized: false,
        }
    }

    /// Seed both drafts from the supplied table records and clear any parse error.
    pub fn initialize_with_polylines(&mut self, polylines: Vec<Polyline>) {
        self.pending = polylines;
        self.current_json = self.serialize(&self.pending);
        self.pending_json = self.current_json.clone();
        self.json_error = None;
    }

    /// Request display on the next UI frame.
    pub fn show_window(&mut self) {
        self.open = true;
    }

    /// On opening, copy live geometry into the drafts. Draw the selected tab and reset the
    /// initialization flag on close.
    pub fn ui(&mut self, ctx: &egui::Context, polylines: &mut Vec<Polyline>, theme: &Theme) {
        if self.open && !self.initialized {
            self.pending = polylines.clone();
            self.current_json = self.serialize(polylines);
            self.pending_json = self.current_json.clone();
            self.json_error = None;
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
                if let Some(error) = &self.json_error {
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

    /// Apply publishes the table draft and refreshes the JSON baseline. Cancel restores the live
    /// polylines to the table.
    fn table_tab(&mut self, ui: &mut egui::Ui, polylines: &mut Vec<Polyline>, theme: &Theme) {
        ui.horizontal(|ui| {
            if ui.button("Apply Changes").clicked() {
                *polylines = self.pending.clone();
                self.current_json = self.serialize(polylines);
                self.pending_json = self.current_json.clone();
            }
            if ui.button("Cancel").clicked() {
                self.pending = polylines.clone();
                self.pending_json = self.current_json.clone();
            }
            if self.pending != *polylines {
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

    /// Ensure a first slot exists and expose its closure flag, add control and handle grid.
    fn single_table(&mut self, ui: &mut egui::Ui) {
        ensure_len(&mut self.pending, 1);
        ui.horizontal(|ui| {
            if ui.button("Add Vertex").clicked() {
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
                    if ui.button("Add Vertex").clicked() {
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
                            if ui.button("Add Vertex").clicked() {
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
                match self.parse(&self.pending_json) {
                    Ok(parsed) => {
                        *polylines = parsed;
                        self.pending = polylines.clone();
                        self.current_json = self.serialize(polylines);
                        self.pending_json = self.current_json.clone();
                        self.json_error = None;
                    }
                    Err(error) => self.json_error = Some(error),
                }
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

    /// Pretty-print the layout’s editor records. A missing single record yields empty text and
    /// missing dual slots encode as null.
    fn serialize(&self, polylines: &[Polyline]) -> String {
        match self.layout {
            EditorLayout::Single => polylines
                .first()
                .and_then(|polyline| serde_json::to_string_pretty(polyline).ok())
                .unwrap_or_default(),
            EditorLayout::Dual => serde_json::to_string_pretty(&serde_json::json!({
                "polyline1": polylines.first(),
                "polyline2": polylines.get(1),
            }))
            .unwrap_or_default(),
            EditorLayout::Multi => serde_json::to_string_pretty(&serde_json::json!({
                "polylines": polylines,
            }))
            .unwrap_or_default(),
        }
    }

    /// Decode all records for this layout before returning them. Syntax, missing operands and
    /// incompatible record types produce diagnostics. Geometric admission occurs in the consuming
    /// operation.
    fn parse(&self, json: &str) -> Result<Vec<Polyline>, String> {
        match self.layout {
            EditorLayout::Single => serde_json::from_str(json)
                .map(|polyline| vec![polyline])
                .map_err(|e| format!("failed to parse polyline: {e}")),
            EditorLayout::Dual => {
                let value: serde_json::Value =
                    serde_json::from_str(json).map_err(|e| format!("failed to parse JSON: {e}"))?;
                let first = value.get("polyline1").ok_or("missing polyline1")?.clone();
                let second = value.get("polyline2").ok_or("missing polyline2")?.clone();
                Ok(vec![
                    serde_json::from_value(first)
                        .map_err(|e| format!("failed to parse polyline1: {e}"))?,
                    serde_json::from_value(second)
                        .map_err(|e| format!("failed to parse polyline2: {e}"))?,
                ])
            }
            EditorLayout::Multi => {
                let value: serde_json::Value =
                    serde_json::from_str(json).map_err(|e| format!("failed to parse JSON: {e}"))?;
                serde_json::from_value(value["polylines"].clone())
                    .map_err(|e| format!("failed to parse polylines: {e}"))
            }
        }
    }
}

/// Display flattened handles and forward coordinate edits through the shared handle setter.
/// Deletion is available for legacy vertices.
fn vertex_table(ui: &mut egui::Ui, polyline: &mut Polyline) {
    let mut delete = None;
    let handles = polyline.handles();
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

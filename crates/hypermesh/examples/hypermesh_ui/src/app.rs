//! Exact two-operand modeling and its display-only projection for the egui demo.

use std::str::FromStr;
use std::sync::{Arc, Mutex};

use eframe::glow::HasContext as _;
use egui::{Align2, CentralPanel, Color32, ComboBox, FontId, Sense, SidePanel, TopBottomPanel};
use hypergraphics::backend::{GpuColoredMesh, UnlitProgram};
use hypergraphics::{
    Color3, ExactCamera, ExactMesh, ExactVertex, Primitive, Projection64, RenderVertex64, Viewport,
    axes_mesh, grid_mesh,
};
use hypermesh::{
    BooleanMeshBatch, BooleanOp, BooleanProgram, MeshCertainty, MeshContext, MeshOutcome, Point3,
    PredicatePolicy, Real, Triangle, TriangleMesh, TriangleMeshRef, boolean,
};
use scopeguard::{ScopeGuard, guard};
use web_time::{Duration, Instant};

/// Use the 512-bit approximate predicate terminal when required. The completed Boolean supplies
/// its own local certainty.
const GEOMETRY_CONTEXT: MeshContext = MeshContext::new(PredicatePolicy::APPROXIMATE_512);

/// Two native operands, their last Boolean outcome, and display data shared with the paint
/// callback.
pub struct MainApp {
    /// Fixed side-two cube centered at the origin.
    cube_a: TriangleMesh,
    /// Side-two cube translated along x by the current slider setting.
    cube_b: TriangleMesh,
    /// Selected set operation, including the order of a directed difference.
    operation: DemoOperation,
    /// Draw the first input's translucent faces and permit its wire overlay.
    show_cube_a: bool,
    /// Draw the translated input's translucent faces and permit its wire overlay.
    show_cube_b: bool,
    /// Draw the selected solid's boundary and permit its wire overlay.
    show_boolean_result: bool,
    /// Enable triangle edges for visible meshes, including face diagonals.
    show_wireframe: bool,
    /// Signed x translation in quarter units. The slider ranges from −2 to 8 quarters.
    offset_quarters: i32,
    /// Display yaw in radians modulo one turn.
    spin: f32,
    /// Previous update time used to advance the animation with a capped step.
    last_frame: Instant,
    /// Last successful single-root native batch, including successful empty geometry. Cleared
    /// on solve failure.
    result: Option<BooleanMeshBatch>,
    /// Exact-position display primitives rebuilt after each solve attempt.
    render_scene: RenderScene,
    /// Lazy renderer slot shared with paint callbacks and drained during shutdown.
    render_resources: Arc<Mutex<Option<RenderResources>>>,
    /// Owner of the canvas objects on the browser thread. WebRunner drops the app without
    /// invoking the native exit hook.
    #[cfg(target_arch = "wasm32")]
    web_gl: Option<Arc<eframe::glow::Context>>,
    /// Counts, elapsed solve time, certainty or error from the last attempt.
    stats: DemoStats,
}

impl MainApp {
    /// Configure text sizes, build the two cubes and solve their default union before the first
    /// frame.
    pub fn new(cc: &eframe::CreationContext<'_>) -> Self {
        cc.egui_ctx.style_mut(|style| {
            for font_id in style.text_styles.values_mut() {
                font_id.size += 1.0;
            }
        });

        let cube_a = cube_mesh(-1, 1);
        let offset_quarters = 4;
        let cube_b = shifted_cube_mesh(offset_quarters);
        let mut app = Self {
            cube_a,
            cube_b,
            operation: DemoOperation::Union,
            show_cube_a: true,
            show_cube_b: true,
            show_boolean_result: true,
            show_wireframe: true,
            offset_quarters,
            spin: 0.0,
            last_frame: Instant::now(),
            result: None,
            render_scene: RenderScene::empty(),
            render_resources: Arc::new(Mutex::new(None)),
            #[cfg(target_arch = "wasm32")]
            web_gl: cc.gl.clone(),
            stats: DemoStats::default(),
        };
        app.recompute();
        app
    }

    /// Rebuild the translated operand, solve with the selected order and replace both the
    /// statistics and display scene. Failures clear any previous result.
    fn recompute(&mut self) {
        let started = Instant::now();
        self.cube_b = shifted_cube_mesh(self.offset_quarters);

        let refs = match self.operation {
            DemoOperation::Union => vec![self.cube_a.as_ref(), self.cube_b.as_ref()],
            DemoOperation::Intersection => vec![self.cube_a.as_ref(), self.cube_b.as_ref()],
            DemoOperation::CubeAMinusB => vec![self.cube_a.as_ref(), self.cube_b.as_ref()],
            DemoOperation::CubeBMinusA => vec![self.cube_b.as_ref(), self.cube_a.as_ref()],
            DemoOperation::SymmetricDifference => {
                vec![self.cube_a.as_ref(), self.cube_b.as_ref()]
            }
        };
        let op = match self.operation {
            DemoOperation::Union => BooleanOp::Union,
            DemoOperation::Intersection => BooleanOp::Intersection,
            DemoOperation::CubeAMinusB | DemoOperation::CubeBMinusA => BooleanOp::Difference,
            DemoOperation::SymmetricDifference => BooleanOp::SymmetricDifference,
        };

        match run_boolean(&refs, op) {
            Ok(result) => {
                self.stats = DemoStats::ok(
                    started.elapsed(),
                    &self.cube_a,
                    &self.cube_b,
                    &result.value,
                    result.certainty,
                );
                self.result = Some(result.value);
            }
            Err(error) => {
                self.stats = DemoStats::failed(
                    started.elapsed(),
                    &self.cube_a,
                    &self.cube_b,
                    error.to_string(),
                );
                self.result = None;
            }
        }
        self.render_scene =
            RenderScene::from_demo(&self.cube_a, &self.cube_b, self.result.as_ref());
    }

    /// Take the renderer once and delete its GL objects while the app's owning context is
    /// available.
    fn release_resources(&self, gl: &eframe::glow::Context) {
        let mut slot = self
            .render_resources
            .lock()
            .unwrap_or_else(|error| error.into_inner());
        if let Some(resources) = slot.take() {
            // The native exit hook supplies the paint context. On web the app keeps
            // its WebGL context on the JS thread until its renderer is dropped.
            unsafe { resources.destroy(gl) };
        }
    }

    /// Aim at x = 1/2 with fixed pitch and zoom. Preserve the animated yaw's
    /// binary value and propagate a nonfinite angle as an arithmetic error.
    fn camera(&self) -> hypergraphics::Result<ExactCamera> {
        Ok(ExactCamera {
            yaw: Real::try_from(f64::from(self.spin))?,
            pitch: Real::try_from(-0.65_f64)?,
            zoom: Real::from(6),
            target: point(real_ratio(1, 2), Real::zero(), Real::zero()),
            ..ExactCamera::default()
        })
    }
}

#[cfg(target_arch = "wasm32")]
impl Drop for MainApp {
    /// Release canvas resources on the WebGL thread when eframe drops the web app.
    fn drop(&mut self) {
        if let Some(gl) = &self.web_gl {
            self.release_resources(gl);
        }
    }
}

impl eframe::App for MainApp {
    /// Release any initialized renderer through the native Glow runner's current context.
    fn on_exit(&mut self, gl: Option<&eframe::glow::Context>) {
        if let Some(gl) = gl {
            self.release_resources(gl);
        }
    }

    /// Advance the display orbit, apply controls and schedule the GL callback for a positive
    /// viewport and exportable scene. A projection failure replaces the view
    /// with a diagnostic and leaves solver statistics and certainty intact.
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let dt = now.duration_since(self.last_frame).as_secs_f32().min(0.05);
        self.last_frame = now;
        self.spin = (self.spin + dt * 0.35) % std::f32::consts::TAU;
        ctx.request_repaint();

        TopBottomPanel::top("top").show(ctx, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.heading("hypermesh exact CSG");
                ui.separator();
                ui.label("Mesh Booleans over exact coordinates");
            });
        });

        SidePanel::right("controls")
            .default_width(292.0)
            .show(ctx, |ui| {
                ui.heading("Boolean");
                let mut changed = false;
                ComboBox::from_label("Operation")
                    .selected_text(self.operation.label())
                    .show_ui(ui, |ui| {
                        for operation in DemoOperation::ALL {
                            changed |= ui
                                .selectable_value(&mut self.operation, operation, operation.label())
                                .changed();
                        }
                    });
                changed |= ui
                    .add(
                        egui::Slider::new(&mut self.offset_quarters, -2..=8)
                            .text("Cube B x offset")
                            .custom_formatter(|value, _| format!("{:.2}", value / 4.0)),
                    )
                    .changed();
                if ui.button("Run Boolean").clicked() {
                    changed = true;
                }
                if changed {
                    self.recompute();
                }

                ui.separator();
                ui.heading("Display");
                ui.checkbox(&mut self.show_cube_a, "Cube A");
                ui.checkbox(&mut self.show_cube_b, "Cube B");
                ui.checkbox(&mut self.show_boolean_result, "Boolean result");
                ui.checkbox(&mut self.show_wireframe, "Wireframe");

                ui.separator();
                ui.heading("Mesh");
                ui.label(format!("Cube A triangles: {}", self.stats.cube_a_triangles));
                ui.label(format!("Cube B triangles: {}", self.stats.cube_b_triangles));
                ui.label(format!("Result triangles: {}", self.stats.result_triangles));
                ui.label(format!("Result vertices: {}", self.stats.result_vertices));
                ui.label("Predicate policy: APPROXIMATE_512");
                ui.label(format!(
                    "Predicate result: {}",
                    self.stats
                        .certainty
                        .map_or("not completed", certainty_label)
                ));
                ui.label(format!(
                    "Solve: {:.2} ms",
                    self.stats.elapsed.as_secs_f64() * 1000.0
                ));
                if let Some(error) = &self.stats.error {
                    ui.separator();
                    ui.colored_label(Color32::from_rgb(255, 122, 122), error);
                }
            });

        CentralPanel::default().show(ctx, |ui| {
            let (rect, _) = ui.allocate_exact_size(ui.available_size(), Sense::hover());
            if !rect.is_positive() {
                return;
            }
            let painter = ui.painter_at(rect);
            painter.rect_filled(rect, 0.0, Color32::from_rgb(17, 20, 24));
            let projection =
                Viewport::new(0.0, 0.0, f64::from(rect.width()), f64::from(rect.height()))
                    .and_then(|viewport| {
                        self.camera()?
                            .projection64(viewport, GEOMETRY_CONTEXT.predicate_policy())
                    });
            let projection = match projection {
                Ok(projection) => projection,
                Err(error) => {
                    log::warn!("hypergraphics projection failed: {error}");
                    painter.text(
                        rect.center(),
                        Align2::CENTER_CENTER,
                        format!("Projection failed — {error}"),
                        FontId::proportional(18.0),
                        Color32::from_rgb(255, 178, 178),
                    );
                    return;
                }
            };
            let render_frame = match self.render_scene.render_frame() {
                Ok(frame) => frame,
                Err(error) => {
                    log::warn!("hypergraphics export failed: {error}");
                    return;
                }
            };
            let visibility = RenderVisibility {
                show_cube_a: self.show_cube_a,
                show_cube_b: self.show_cube_b,
                show_boolean_result: self.show_boolean_result,
                show_wireframe: self.show_wireframe,
            };
            let resources = Arc::clone(&self.render_resources);
            painter.add(egui::PaintCallback {
                rect,
                callback: Arc::new(eframe::egui_glow::CallbackFn::new(move |_, painter| {
                    let gl = painter.gl();
                    if let Err(error) =
                        render_hypergraphics(gl, &resources, &render_frame, &projection, visibility)
                    {
                        log::warn!("hypergraphics render failed: {error}");
                    }
                })),
            });

            if self.result.is_none() {
                painter.text(
                    rect.center(),
                    Align2::CENTER_CENTER,
                    "No output for this operation",
                    FontId::proportional(18.0),
                    Color32::from_rgb(255, 178, 178),
                );
            }
        });
    }
}

/// Independent display layers retaining exact model positions and per-vertex display colors.
#[derive(Clone, Debug)]
struct RenderScene {
    /// Exact-position ground grid lines.
    grid: ExactMesh,
    /// Exact-position coordinate axes.
    axes: ExactMesh,
    /// Exact-position shaded fixed-cube triangles.
    input_a_faces: ExactMesh,
    /// Exact-position shaded translated-cube triangles.
    input_b_faces: ExactMesh,
    /// Exact-position fixed-cube triangle edges.
    input_a_wire: ExactMesh,
    /// Exact-position translated-cube triangle edges.
    input_b_wire: ExactMesh,
    /// Exact-position shaded output triangles.
    result_faces: ExactMesh,
    /// Exact-position output triangle edges.
    result_wire: ExactMesh,
}

impl RenderScene {
    /// Build the grid and axes with empty operand and result layers.
    fn empty() -> Self {
        let grid_color = Color3::new(0.18, 0.21, 0.25).expect("finite grid color");
        Self {
            grid: grid_mesh(10, real_ratio(1, 2), grid_color).expect("valid grid mesh"),
            axes: axes_mesh(Real::from(3), Real::zero()).expect("valid axes mesh"),
            input_a_faces: ExactMesh::empty(Primitive::Triangles),
            input_b_faces: ExactMesh::empty(Primitive::Triangles),
            input_a_wire: ExactMesh::empty(Primitive::Lines),
            input_b_wire: ExactMesh::empty(Primitive::Lines),
            result_faces: ExactMesh::empty(Primitive::Triangles),
            result_wire: ExactMesh::empty(Primitive::Lines),
        }
    }

    /// Expand both inputs into shaded faces and edges. Add the first Boolean root when present.
    fn from_demo(
        cube_a: &TriangleMesh,
        cube_b: &TriangleMesh,
        result: Option<&BooleanMeshBatch>,
    ) -> Self {
        let blue = Color3::new(0.31, 0.67, 1.0).expect("finite input color");
        let red = Color3::new(1.0, 0.47, 0.40).expect("finite input color");
        let green = Color3::new(0.41, 0.86, 0.60).expect("finite result color");
        let pale_green = Color3::new(0.82, 0.98, 0.87).expect("finite wire color");
        let mut scene = Self::empty();
        scene.input_a_faces = input_mesh_faces(cube_a, blue);
        scene.input_b_faces = input_mesh_faces(cube_b, red);
        scene.input_a_wire = input_mesh_wire(cube_a, blue);
        scene.input_b_wire = input_mesh_wire(cube_b, red);
        if let Some(result) = result {
            scene.result_faces = boolean_mesh_faces(result, green);
            scene.result_wire = boolean_mesh_wire(result, pale_green);
        }
        scene
    }

    /// Export every layer to binary64 for one paint callback. Return the first projection
    /// failure before publishing the frame.
    fn render_frame(&self) -> hypergraphics::Result<RenderFrame> {
        Ok(RenderFrame {
            grid: self.grid.to_render_vertices64()?,
            axes: self.axes.to_render_vertices64()?,
            input_a_faces: self.input_a_faces.to_render_vertices64()?,
            input_b_faces: self.input_b_faces.to_render_vertices64()?,
            input_a_wire: self.input_a_wire.to_render_vertices64()?,
            input_b_wire: self.input_b_wire.to_render_vertices64()?,
            result_faces: self.result_faces.to_render_vertices64()?,
            result_wire: self.result_wire.to_render_vertices64()?,
        })
    }
}

/// Owned binary64 geometry captured by the callback. Each triangle uses three vertices and each
/// line uses two.
#[derive(Clone, Debug, Default)]
struct RenderFrame {
    /// Binary64 ground grid lines.
    grid: Vec<RenderVertex64>,
    /// Binary64 coordinate axes.
    axes: Vec<RenderVertex64>,
    /// Binary64 shaded fixed-cube triangles.
    input_a_faces: Vec<RenderVertex64>,
    /// Binary64 shaded translated-cube triangles.
    input_b_faces: Vec<RenderVertex64>,
    /// Binary64 fixed-cube triangle edges.
    input_a_wire: Vec<RenderVertex64>,
    /// Binary64 translated-cube triangle edges.
    input_b_wire: Vec<RenderVertex64>,
    /// Binary64 shaded output triangles.
    result_faces: Vec<RenderVertex64>,
    /// Binary64 output triangle edges.
    result_wire: Vec<RenderVertex64>,
}

/// One linked program and eight vertex array/buffer pairs belonging to the same context.
/// Initialization either acquires the whole set or deletes the successful prefix.
struct RenderResources {
    /// Shader and uniform bindings shared across all scene layers.
    program: UnlitProgram,
    /// GPU ground grid lines.
    grid: GpuColoredMesh,
    /// GPU coordinate axes.
    axes: GpuColoredMesh,
    /// GPU shaded fixed-cube triangles.
    input_a_faces: GpuColoredMesh,
    /// GPU shaded translated-cube triangles.
    input_b_faces: GpuColoredMesh,
    /// GPU fixed-cube triangle edges.
    input_a_wire: GpuColoredMesh,
    /// GPU translated-cube triangle edges.
    input_b_wire: GpuColoredMesh,
    /// GPU shaded output triangles.
    result_faces: GpuColoredMesh,
    /// GPU output triangle edges.
    result_wire: GpuColoredMesh,
}

/// Fragment opacity in the result color pass after the nearest-depth prepass.
const RESULT_FACE_ALPHA: f32 = 0.92;

/// Copy of the four display switches used by one deferred paint callback.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
struct RenderVisibility {
    /// Permit drawing faces of the fixed cube.
    show_cube_a: bool,
    /// Permit drawing faces of the translated cube.
    show_cube_b: bool,
    /// Permit drawing faces of the selected result.
    show_boolean_result: bool,
    /// Permit edge layers when their corresponding surface is visible.
    show_wireframe: bool,
}

impl RenderVisibility {
    /// Draw the fixed cube edges only when both switches are enabled.
    const fn show_cube_a_wire(self) -> bool {
        self.show_cube_a && self.show_wireframe
    }

    /// Draw the translated cube edges only when both switches are enabled.
    const fn show_cube_b_wire(self) -> bool {
        self.show_cube_b && self.show_wireframe
    }

    /// Draw the result edges only when both switches are enabled.
    const fn show_boolean_result_wire(self) -> bool {
        self.show_boolean_result && self.show_wireframe
    }

    /// Whether any enabled surface layer uses alpha blending.
    const fn has_translucent_faces(self) -> bool {
        self.show_cube_a || self.show_cube_b || self.show_boolean_result
    }
}

impl RenderResources {
    /// Allocate a program and each scene layer, deleting prior allocations if a later mesh
    /// fails.
    ///
    /// # Safety
    ///
    /// Use the owning current GL context on its render thread.
    unsafe fn new(gl: &eframe::glow::Context) -> hypergraphics::Result<Self> {
        unsafe {
            // Keep each object armed for deletion until every layer exists.
            let program = guard(UnlitProgram::new(gl)?, |program| program.destroy(gl));
            let mesh = |kind| {
                GpuColoredMesh::new(gl, kind).map(|mesh| guard(mesh, |mesh| mesh.destroy(gl)))
            };
            let grid = mesh(Primitive::Lines)?;
            let axes = mesh(Primitive::Lines)?;
            let input_a_faces = mesh(Primitive::Triangles)?;
            let input_b_faces = mesh(Primitive::Triangles)?;
            let input_a_wire = mesh(Primitive::Lines)?;
            let input_b_wire = mesh(Primitive::Lines)?;
            let result_faces = mesh(Primitive::Triangles)?;
            let result_wire = mesh(Primitive::Lines)?;
            Ok(Self {
                program: ScopeGuard::into_inner(program),
                grid: ScopeGuard::into_inner(grid),
                axes: ScopeGuard::into_inner(axes),
                input_a_faces: ScopeGuard::into_inner(input_a_faces),
                input_b_faces: ScopeGuard::into_inner(input_b_faces),
                input_a_wire: ScopeGuard::into_inner(input_a_wire),
                input_b_wire: ScopeGuard::into_inner(input_b_wire),
                result_faces: ScopeGuard::into_inner(result_faces),
                result_wire: ScopeGuard::into_inner(result_wire),
            })
        }
    }

    /// Consume every layer and the program and delete them in the owning GL context.
    ///
    /// # Safety
    ///
    /// Use the owning current GL context on its render thread.
    unsafe fn destroy(self, gl: &eframe::glow::Context) {
        unsafe {
            for mesh in [
                self.grid,
                self.axes,
                self.input_a_faces,
                self.input_b_faces,
                self.input_a_wire,
                self.input_b_wire,
                self.result_faces,
                self.result_wire,
            ] {
                mesh.destroy(gl);
            }
            self.program.destroy(gl);
        }
    }

    /// Upload all layers in scene order. A narrowing or count failure aborts the draw. The
    /// following frame retries every layer.
    ///
    /// # Safety
    ///
    /// Use the owning current GL context on its render thread.
    unsafe fn upload(
        &mut self,
        gl: &eframe::glow::Context,
        frame: &RenderFrame,
    ) -> hypergraphics::Result<()> {
        unsafe {
            self.grid.upload_render_vertices64(gl, &frame.grid)?;
            self.axes.upload_render_vertices64(gl, &frame.axes)?;
            self.input_a_faces
                .upload_render_vertices64(gl, &frame.input_a_faces)?;
            self.input_b_faces
                .upload_render_vertices64(gl, &frame.input_b_faces)?;
            self.input_a_wire
                .upload_render_vertices64(gl, &frame.input_a_wire)?;
            self.input_b_wire
                .upload_render_vertices64(gl, &frame.input_b_wire)?;
            self.result_faces
                .upload_render_vertices64(gl, &frame.result_faces)?;
            self.result_wire
                .upload_render_vertices64(gl, &frame.result_wire)?;
        }
        Ok(())
    }

    /// Bind the finite GPU projection, draw the grid and axes, then blend enabled meshes and
    /// draw their requested wire overlays.
    ///
    /// # Safety
    ///
    /// Use the owning current GL context on its render thread.
    unsafe fn draw(
        &self,
        gl: &eframe::glow::Context,
        projection: &hypergraphics::Projection64,
        visibility: RenderVisibility,
    ) -> hypergraphics::Result<()> {
        unsafe {
            self.program.bind(gl, projection)?;
            draw_mesh(gl, &self.program, &self.grid, 1.0)?;
            draw_mesh(gl, &self.program, &self.axes, 1.0)?;
            if visibility.has_translucent_faces() {
                gl.enable(eframe::glow::BLEND);
                gl.blend_func(eframe::glow::SRC_ALPHA, eframe::glow::ONE_MINUS_SRC_ALPHA);
            }
            if visibility.show_cube_a {
                draw_mesh(gl, &self.program, &self.input_a_faces, 0.24)?;
            }
            if visibility.show_cube_a_wire() {
                draw_mesh(gl, &self.program, &self.input_a_wire, 1.0)?;
            }
            if visibility.show_cube_b {
                draw_mesh(gl, &self.program, &self.input_b_faces, 0.24)?;
            }
            if visibility.show_cube_b_wire() {
                draw_mesh(gl, &self.program, &self.input_b_wire, 1.0)?;
            }
            if visibility.show_boolean_result {
                draw_depth_prepassed_mesh(
                    gl,
                    &self.program,
                    &self.result_faces,
                    RESULT_FACE_ALPHA,
                )?;
            }
            if visibility.show_boolean_result_wire() {
                draw_mesh(gl, &self.program, &self.result_wire, 1.0)?;
            }
        }
        Ok(())
    }
}

/// Lazily allocate, clear the paint region and upload and draw one frame. Reset the callback's
/// depth, polygon offset and blending state on returned errors as well as success.
fn render_hypergraphics(
    gl: &eframe::glow::Context,
    resources: &Arc<Mutex<Option<RenderResources>>>,
    frame: &RenderFrame,
    projection: &Projection64,
    visibility: RenderVisibility,
) -> hypergraphics::Result<()> {
    let mut guard = resources.lock().expect("render resources mutex poisoned");
    if guard.is_none() {
        *guard = Some(unsafe { RenderResources::new(gl)? });
    }
    let resources = guard.as_mut().expect("render resources should exist");
    unsafe {
        gl.enable(eframe::glow::DEPTH_TEST);
        gl.depth_func(eframe::glow::LEQUAL);
        gl.clear_color(17.0 / 255.0, 20.0 / 255.0, 24.0 / 255.0, 1.0);
        gl.clear(eframe::glow::COLOR_BUFFER_BIT | eframe::glow::DEPTH_BUFFER_BIT);
        gl.enable(eframe::glow::POLYGON_OFFSET_FILL);
        gl.polygon_offset(1.0, 1.0);
        let result = resources
            .upload(gl, frame)
            .and_then(|()| resources.draw(gl, projection, visibility));
        gl.use_program(None);
        gl.disable(eframe::glow::POLYGON_OFFSET_FILL);
        gl.disable(eframe::glow::DEPTH_TEST);
        gl.disable(eframe::glow::BLEND);
        result
    }
}

/// Populate depth without writing color, then blend fragments at equal depth. Reset the depth
/// write mask and comparison function after the color pass.
///
/// # Safety
///
/// Use the owning current GL context on its render thread.
unsafe fn draw_depth_prepassed_mesh(
    gl: &eframe::glow::Context,
    program: &UnlitProgram,
    mesh: &GpuColoredMesh,
    alpha: f32,
) -> hypergraphics::Result<()> {
    unsafe {
        // Blending translucent triangles in mesh order accumulates different
        // layers at different pixels. Populate depth first, then shade only
        // the nearest result surface exactly once.
        gl.color_mask(false, false, false, false);
        gl.depth_mask(true);
        gl.depth_func(eframe::glow::LEQUAL);
        mesh.draw(gl);

        gl.color_mask(true, true, true, true);
        gl.depth_mask(false);
        gl.depth_func(eframe::glow::EQUAL);
        let result = draw_mesh(gl, program, mesh, alpha);
        gl.depth_mask(true);
        gl.depth_func(eframe::glow::LEQUAL);
        result
    }
}

/// Set finite fragment opacity on the bound program and issue the mesh's draw call.
///
/// # Safety
///
/// Use the owning current GL context on its render thread.
unsafe fn draw_mesh(
    gl: &eframe::glow::Context,
    program: &UnlitProgram,
    mesh: &GpuColoredMesh,
    alpha: f32,
) -> hypergraphics::Result<()> {
    unsafe {
        program.set_alpha(gl, alpha)?;
        mesh.draw(gl);
    }
    Ok(())
}

/// Choices offered by the operation selector for the two displayed cubes.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum DemoOperation {
    /// Material belonging to either cube.
    Union,
    /// Material common to both cubes.
    Intersection,
    /// Remove the translated cube from the fixed cube.
    CubeAMinusB,
    /// Remove the fixed cube from the translated cube.
    CubeBMinusA,
    /// Material belonging to exactly one cube.
    SymmetricDifference,
}

impl DemoOperation {
    /// Selector order, also exercised by the demo's operation tests.
    const ALL: [Self; 5] = [
        Self::Union,
        Self::Intersection,
        Self::CubeAMinusB,
        Self::CubeBMinusA,
        Self::SymmetricDifference,
    ];

    /// Visible operation name, including minuend and subtrahend for a difference.
    const fn label(self) -> &'static str {
        match self {
            Self::Union => "Union",
            Self::Intersection => "Intersection",
            Self::CubeAMinusB => "Cube A - Cube B",
            Self::CubeBMinusA => "Cube B - Cube A",
            Self::SymmetricDifference => "Symmetric difference",
        }
    }
}

/// Last attempt's native input and output sizes, local predicate certainty and time measured
/// before rendering.
#[derive(Clone, Debug)]
struct DemoStats {
    /// Wall time from starting operand preparation through the return of the Boolean call.
    elapsed: Duration,
    /// Actual input triangle count on the fixed operand.
    cube_a_triangles: usize,
    /// Actual input triangle count on the translated operand.
    cube_b_triangles: usize,
    /// Number of oriented triangles in the single output, or zero without an output.
    result_triangles: usize,
    /// Length of the native single-root position arena, or zero without an output.
    result_vertices: usize,
    /// Completion receipt for a successful operation, including empty results.
    certainty: Option<MeshCertainty>,
    /// Display text from the kernel error on a failed attempt.
    error: Option<String>,
}

impl Default for DemoStats {
    /// Initial zero counters with neither a completion receipt nor an error.
    fn default() -> Self {
        Self {
            elapsed: Duration::ZERO,
            cube_a_triangles: 0,
            cube_b_triangles: 0,
            result_triangles: 0,
            result_vertices: 0,
            certainty: None,
            error: None,
        }
    }
}

impl DemoStats {
    /// Record actual input sizes, output row and shared arena lengths and the operation
    /// receipt. A single-operation program must supply its root row.
    fn ok(
        elapsed: Duration,
        cube_a: &TriangleMesh,
        cube_b: &TriangleMesh,
        result: &BooleanMeshBatch,
        certainty: MeshCertainty,
    ) -> Self {
        let output = result
            .results
            .first()
            .expect("one operation produces one output row");
        Self {
            elapsed,
            cube_a_triangles: cube_a.triangles.len(),
            cube_b_triangles: cube_b.triangles.len(),
            result_triangles: output.triangles.len(),
            result_vertices: result.vertices.len(),
            certainty: Some(certainty),
            error: None,
        }
    }

    /// Record elapsed time, operand sizes and error text with zero output counts and no receipt.
    fn failed(
        elapsed: Duration,
        cube_a: &TriangleMesh,
        cube_b: &TriangleMesh,
        error: String,
    ) -> Self {
        Self {
            cube_a_triangles: cube_a.triangles.len(),
            cube_b_triangles: cube_b.triangles.len(),
            elapsed,
            error: Some(error),
            ..Self::default()
        }
    }
}

/// Run one native operation on the ordered borrowed meshes under the demo policy, forwarding
/// typed errors and local certainty.
fn run_boolean(
    meshes: &[TriangleMeshRef<'_>],
    op: BooleanOp,
) -> hypermesh::HypermeshResult<MeshOutcome<BooleanMeshBatch>> {
    boolean(&GEOMETRY_CONTEXT, meshes, BooleanProgram::Operation(op))
}

/// Distinguish certified completion from use of the approximate terminal in the status panel.
fn certainty_label(certainty: MeshCertainty) -> &'static str {
    match certainty {
        MeshCertainty::Certified => "certified",
        MeshCertainty::Approximate512Consumed => "APPROXIMATE_512 consumed",
    }
}

/// Triangulate an axis-aligned cube between two integer extents in increasing order.
fn cube_mesh(min: i32, max: i32) -> TriangleMesh {
    TriangleMesh::new(
        vec![
            p(min, min, min),
            p(max, min, min),
            p(max, max, min),
            p(min, max, min),
            p(min, min, max),
            p(max, min, max),
            p(max, max, max),
            p(min, max, max),
        ],
        cube_triangles(),
    )
}

/// Center the side-two cube at the exact quarter-unit x offset, retaining y and z extents of
/// ±1.
fn shifted_cube_mesh(offset_quarters: i32) -> TriangleMesh {
    let offset = real_ratio(offset_quarters, 4);
    let min = &offset - &Real::one();
    let max = &offset + &Real::one();
    TriangleMesh::new(
        vec![
            point(min.clone(), r(-1), r(-1)),
            point(max.clone(), r(-1), r(-1)),
            point(max.clone(), r(1), r(-1)),
            point(min.clone(), r(1), r(-1)),
            point(min.clone(), r(-1), r(1)),
            point(max.clone(), r(-1), r(1)),
            point(max.clone(), r(1), r(1)),
            point(min, r(1), r(1)),
        ],
        cube_triangles(),
    )
}

/// Twelve outward-oriented triangles over the shared eight-corner numbering of both
/// constructors.
fn cube_triangles() -> Vec<Triangle> {
    vec![
        Triangle::new(4, 5, 6),
        Triangle::new(4, 6, 7),
        Triangle::new(0, 3, 2),
        Triangle::new(0, 2, 1),
        Triangle::new(1, 2, 6),
        Triangle::new(1, 6, 5),
        Triangle::new(0, 4, 7),
        Triangle::new(0, 7, 3),
        Triangle::new(3, 7, 6),
        Triangle::new(3, 6, 2),
        Triangle::new(0, 1, 5),
        Triangle::new(0, 5, 4),
    ]
}

/// Expand indexed input faces with one display color per triangle. Skip rows with missing
/// corners.
fn input_mesh_faces(mesh: &TriangleMesh, color: Color3) -> ExactMesh {
    let mut out = ExactMesh::empty(Primitive::Triangles);
    for triangle in mesh.triangles.iter() {
        let [Some(a), Some(b), Some(c)] = triangle
            .indices()
            .map(|index| mesh.positions.get(index).cloned())
        else {
            continue;
        };
        let shaded = flat_shaded_color(color, [&a, &b, &c]);
        for point in [a, b, c] {
            out.push(ExactVertex::new(point, shaded));
        }
    }
    out
}

/// Emit the three edges of each addressable input triangle, retaining shared edges once per
/// incident face.
fn input_mesh_wire(mesh: &TriangleMesh, color: Color3) -> ExactMesh {
    let mut out = ExactMesh::empty(Primitive::Lines);
    for triangle in mesh.triangles.iter() {
        push_wire_triangle(
            &mut out,
            triangle
                .indices()
                .map(|index| mesh.positions.get(index).cloned()),
            color,
        );
    }
    out
}

/// Expand the first output's oriented triangles from the shared native arena. An absent root
/// contributes no faces and incomplete rows are skipped.
fn boolean_mesh_faces(batch: &BooleanMeshBatch, color: Color3) -> ExactMesh {
    let mut out = ExactMesh::empty(Primitive::Triangles);
    let Some(result) = batch.results.first() else {
        return out;
    };
    for triangle in &result.triangles {
        let [Some(a), Some(b), Some(c)] =
            triangle.map(|index| batch.vertices.get(index as usize).cloned())
        else {
            continue;
        };
        let shaded = flat_shaded_color(color, [&a, &b, &c]);
        for point in [a, b, c] {
            out.push(ExactVertex::new(point, shaded));
        }
    }
    out
}

/// Estimate a face normal at the binary64 display boundary for ambient and diffuse lighting.
/// Unprojectable, tiny or nonfinite normals fall back to the base color.
fn flat_shaded_color(base: Color3, [a, b, c]: [&Point3; 3]) -> Color3 {
    /// Base fraction of the surface color independent of light direction.
    const AMBIENT: f64 = 0.28;
    /// Maximum additional color fraction from the front-facing light term.
    const DIFFUSE: f64 = 0.72;
    /// Fixed unit vector from a surface toward the world-space light.
    const LIGHT: [f64; 3] = [
        0.365_148_371_670_110_7,
        -0.182_574_185_835_055_36,
        0.912_870_929_175_276_9,
    ];

    let Some(a) = a.to_f64_array_lossy() else {
        return base;
    };
    let Some(b) = b.to_f64_array_lossy() else {
        return base;
    };
    let Some(c) = c.to_f64_array_lossy() else {
        return base;
    };
    let ab = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
    let ac = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
    let normal = [
        ab[1] * ac[2] - ab[2] * ac[1],
        ab[2] * ac[0] - ab[0] * ac[2],
        ab[0] * ac[1] - ab[1] * ac[0],
    ];
    let length = (normal[0] * normal[0] + normal[1] * normal[1] + normal[2] * normal[2]).sqrt();
    if !length.is_finite() || length <= f64::EPSILON {
        return base;
    }
    let diffuse =
        ((normal[0] * LIGHT[0] + normal[1] * LIGHT[1] + normal[2] * LIGHT[2]) / length).max(0.0);
    let intensity = (AMBIENT + DIFFUSE * diffuse) as f32;
    Color3::new(
        base.r() * intensity,
        base.g() * intensity,
        base.b() * intensity,
    )
    .unwrap_or(base)
}

/// Use only the first root's triangle indices to emit unshaded edges from the shared position
/// arena.
fn boolean_mesh_wire(batch: &BooleanMeshBatch, color: Color3) -> ExactMesh {
    let mut out = ExactMesh::empty(Primitive::Lines);
    let Some(result) = batch.results.first() else {
        return out;
    };
    for triangle in &result.triangles {
        push_wire_triangle(
            &mut out,
            triangle.map(|index| batch.vertices.get(index as usize).cloned()),
            color,
        );
    }
    out
}

/// Append all three oriented line segments only when all three endpoints are present.
fn push_wire_triangle(out: &mut ExactMesh, vertices: [Option<Point3>; 3], color: Color3) {
    let [Some(a), Some(b), Some(c)] = vertices else {
        return;
    };
    out.push(ExactVertex::new(a.clone(), color));
    out.push(ExactVertex::new(b.clone(), color));
    out.push(ExactVertex::new(b.clone(), color));
    out.push(ExactVertex::new(c.clone(), color));
    out.push(ExactVertex::new(c, color));
    out.push(ExactVertex::new(a, color));
}

/// Construct a model point at integer Cartesian coordinates.
fn p(x: i32, y: i32, z: i32) -> Point3 {
    point(r(x), r(y), r(z))
}

/// Assemble three native scalars without projecting them through a display type.
fn point(x: Real, y: Real, z: Real) -> Point3 {
    Point3::new(x, y, z)
}

/// Promote an integer literal to its exact native scalar.
fn r(value: i32) -> Real {
    value.into()
}

/// Construct the small signed rational used for camera and fixture coordinates. All callers use
/// a positive denominator. Integral ratios take the integer path.
fn real_ratio(numerator: i32, denominator: i32) -> Real {
    if numerator % denominator == 0 {
        return r(numerator / denominator);
    }
    Real::from_str(&format!("{numerator}/{denominator}")).expect("literal rational should parse")
}

/// Headless UI, cube topology, certainty and display regressions.
#[cfg(test)]
mod tests {
    use super::*;

    /// Check that hiding a surface also hides its edges and disabling wireframe leaves visible
    /// faces enabled.
    #[test]
    fn display_visibility_gates_each_wireframe_and_the_boolean_result() {
        let visible = RenderVisibility {
            show_cube_a: true,
            show_cube_b: true,
            show_boolean_result: true,
            show_wireframe: true,
        };
        assert!(visible.show_cube_a_wire());
        assert!(visible.show_cube_b_wire());
        assert!(visible.show_boolean_result_wire());
        assert!(visible.has_translucent_faces());

        let faces_only = RenderVisibility {
            show_wireframe: false,
            ..visible
        };
        assert!(!faces_only.show_cube_a_wire());
        assert!(!faces_only.show_cube_b_wire());
        assert!(!faces_only.show_boolean_result_wire());

        let inputs_only = RenderVisibility {
            show_boolean_result: false,
            ..visible
        };
        assert!(inputs_only.show_cube_a_wire());
        assert!(inputs_only.show_cube_b_wire());
        assert!(!inputs_only.show_boolean_result_wire());

        let hidden = RenderVisibility {
            show_cube_a: false,
            show_cube_b: false,
            show_boolean_result: false,
            show_wireframe: true,
        };
        assert!(!hidden.has_translucent_faces());
    }

    /// A bad display angle must not draw a different view or invalidate the Boolean result.
    /// Restoring a finite yaw should resume painting without another solve.
    #[test]
    fn invalid_yaw_skips_paint_and_preserves_the_solve() {
        let ctx = egui::Context::default();
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(ctx.clone()));
        let receipt = app.stats.certainty;
        assert!(receipt.is_some());
        for yaw in [f32::NAN, f32::INFINITY, f32::NEG_INFINITY, 0.5] {
            app.spin = yaw;
            if yaw.is_finite() {
                assert_eq!(app.camera().unwrap().yaw, real_ratio(1, 2));
            } else {
                assert!(matches!(
                    app.camera(),
                    Err(hypergraphics::Error::Arithmetic(_))
                ));
            }
            let output = ctx.run(egui::RawInput::default(), |ctx| {
                eframe::App::update(&mut app, ctx, &mut eframe::Frame::_new_kittest());
            });
            let paints = output
                .shapes
                .iter()
                .any(|shape| matches!(shape.shape, egui::Shape::Callback(_)));
            assert_eq!(paints, yaw.is_finite(), "yaw {yaw}");
            let diagnostic = output.shapes.iter().any(|shape| {
                matches!(&shape.shape, egui::Shape::Text(text)
                    if text.galley.text().contains("Projection failed"))
            });
            assert_eq!(diagnostic, !yaw.is_finite());
            assert!(app.result.is_some());
            assert_eq!(app.stats.certainty, receipt);
        }
    }

    /// A narrow panel can consume the whole screen before the central viewport is laid out.
    #[test]
    fn empty_viewport_skips_the_gl_callback() {
        let ctx = egui::Context::default();
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(ctx.clone()));
        let input = egui::RawInput {
            screen_rect: Some(egui::Rect::from_min_size(
                egui::Pos2::ZERO,
                egui::vec2(1.0, 1.0),
            )),
            ..Default::default()
        };
        let output = ctx.run(input, |ctx| {
            eframe::App::update(&mut app, ctx, &mut eframe::Frame::_new_kittest());
        });
        assert!(
            output
                .shapes
                .iter()
                .all(|shape| !matches!(shape.shape, egui::Shape::Callback(_)))
        );
    }

    /// A failed operation retains operand counts and clears the previous successful result.
    #[test]
    fn failure_stats_preserve_the_actual_operand_sizes() {
        let ctx = eframe::CreationContext::_new_kittest(egui::Context::default());
        let mut app = MainApp::new(&ctx);
        app.cube_a = TriangleMesh::new(vec![p(0, 0, 0)], vec![Triangle::new(0, 1, 2)]);
        app.recompute();
        assert!(app.result.is_none() && app.stats.error.is_some() && app.stats.certainty.is_none());
        assert_eq!(
            (app.stats.cube_a_triangles, app.stats.cube_b_triangles),
            (1, 12)
        );
    }

    /// Check input counts and two exact x extrema of the cube translated one unit.
    #[test]
    fn demo_primitives_are_exact_cubes() {
        let cube = cube_mesh(-1, 1);
        let shifted = shifted_cube_mesh(4);

        assert_eq!(cube.positions.len(), 8);
        assert_eq!(cube.triangles.len(), 12);
        assert_eq!(shifted.triangles.len(), 12);
        assert_eq!(shifted.positions[0].x, r(0));
        assert_eq!(shifted.positions[1].x, r(2));
    }

    /// Solve through the UI selector. Check certified receipts and the signed double
    /// areas of the x-normal caps at x = −1, 0, 1 and 2 for the default overlap.
    #[test]
    fn demo_boolean_operations_materialize() {
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(
            egui::Context::default(),
        ));
        for operation in DemoOperation::ALL {
            app.operation = operation;
            app.recompute();
            assert_eq!(
                app.stats.certainty,
                Some(MeshCertainty::Certified),
                "{operation:?}"
            );
            let batch = app.result.as_ref().unwrap();
            let triangles = &batch.results[0].triangles;
            assert_eq!(
                app.render_scene.result_faces.vertex_count(),
                3 * triangles.len()
            );
            let caps = match operation {
                DemoOperation::Union => [-8, 0, 0, 8],
                DemoOperation::Intersection => [0, -8, 8, 0],
                DemoOperation::CubeAMinusB => [-8, 8, 0, 0],
                DemoOperation::CubeBMinusA => [0, 0, -8, 8],
                DemoOperation::SymmetricDifference => [-8, 8, -8, 8],
            };
            for (x, expected) in [-1, 0, 1, 2].map(r).into_iter().zip(caps) {
                let mut twice_area = Real::zero();
                for triangle in triangles {
                    let [a, b, c] = triangle.map(|i| &batch.vertices[i as usize]);
                    if a.x == x && b.x == x && c.x == x {
                        twice_area += (&b.y - &a.y) * (&c.z - &a.z) - (&b.z - &a.z) * (&c.y - &a.y);
                    }
                }
                assert_eq!(twice_area, r(expected), "{operation:?} cap at {x}");
            }
        }
    }

    /// Coincident inputs have a successful empty difference with a receipt and no display faces.
    #[test]
    fn empty_difference_keeps_its_receipt() {
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(
            egui::Context::default(),
        ));
        app.offset_quarters = 0;
        app.operation = DemoOperation::CubeBMinusA;
        app.recompute();
        let batch = app.result.as_ref().unwrap();
        assert!(batch.vertices.is_empty() && batch.results[0].triangles.is_empty());
        assert_eq!(app.stats.certainty, Some(MeshCertainty::Certified));
        assert!(app.stats.error.is_none());
        assert_eq!(
            (
                app.render_scene.result_faces.vertex_count(),
                app.render_scene.result_wire.vertex_count()
            ),
            (0, 0)
        );
    }

    /// Check a rectangle's two coplanar triangles receive identical display colors.
    #[test]
    fn flat_shading_is_consistent_across_coplanar_triangles() {
        let base = Color3::new(0.41, 0.86, 0.60).unwrap();
        let a = p(0, 0, 0);
        let b = p(2, 0, 0);
        let c = p(2, 2, 0);
        let d = p(0, 2, 0);

        assert_eq!(
            flat_shaded_color(base, [&a, &b, &c]),
            flat_shaded_color(base, [&a, &c, &d])
        );
    }

    /// Check differently oriented coordinate faces receive distinct colors under the fixed
    /// light.
    #[test]
    fn flat_shading_distinguishes_surface_orientations() {
        let base = Color3::new(0.41, 0.86, 0.60).unwrap();
        let origin = p(0, 0, 0);
        let x = p(1, 0, 0);
        let y = p(0, 1, 0);
        let z = p(0, 0, 1);

        assert_ne!(
            flat_shaded_color(base, [&origin, &x, &y]),
            flat_shaded_color(base, [&origin, &y, &z])
        );
    }

    /// Require a certified union and check each triangle lies on an exterior plane of the
    /// combined box.
    #[test]
    fn default_union_contains_only_exterior_boundary_triangles() {
        let cube_a = cube_mesh(-1, 1);
        let cube_b = shifted_cube_mesh(4);
        let result = run_boolean(&[cube_a.as_ref(), cube_b.as_ref()], BooleanOp::Union).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        let result = result.value;
        let output = &result.results[0];

        for triangle in &output.triangles {
            let vertices = triangle.map(|index| &result.vertices[index as usize]);
            let on_boundary = [
                vertices.iter().all(|vertex| vertex.x == r(-1)),
                vertices.iter().all(|vertex| vertex.x == r(2)),
                vertices.iter().all(|vertex| vertex.y == r(-1)),
                vertices.iter().all(|vertex| vertex.y == r(1)),
                vertices.iter().all(|vertex| vertex.z == r(-1)),
                vertices.iter().all(|vertex| vertex.z == r(1)),
            ];
            assert!(
                on_boundary.into_iter().any(|is_boundary| is_boundary),
                "union emitted an internal triangle: {vertices:?}"
            );
        }
    }

    /// Check uniform triangle and plane colors and observe all six exterior planes in the
    /// default union.
    #[test]
    fn default_union_shades_each_exterior_plane_consistently() {
        let cube_a = cube_mesh(-1, 1);
        let cube_b = shifted_cube_mesh(4);
        let result = run_boolean(&[cube_a.as_ref(), cube_b.as_ref()], BooleanOp::Union).unwrap();
        assert_eq!(result.certainty, MeshCertainty::Certified);
        let result = result.value;
        let green = Color3::new(0.41, 0.86, 0.60).unwrap();
        let faces = boolean_mesh_faces(&result, green);
        let mut plane_colors = [None; 6];
        let output = &result.results[0];

        for (triangle, rendered) in output
            .triangles
            .iter()
            .zip(faces.vertices().as_chunks::<3>().0)
        {
            assert!(
                rendered
                    .iter()
                    .all(|vertex| vertex.color == rendered[0].color)
            );
            let vertices = triangle.map(|index| &result.vertices[index as usize]);
            let plane = [
                vertices.iter().all(|vertex| vertex.x == r(-1)),
                vertices.iter().all(|vertex| vertex.x == r(2)),
                vertices.iter().all(|vertex| vertex.y == r(-1)),
                vertices.iter().all(|vertex| vertex.y == r(1)),
                vertices.iter().all(|vertex| vertex.z == r(-1)),
                vertices.iter().all(|vertex| vertex.z == r(1)),
            ]
            .into_iter()
            .position(|is_boundary| is_boundary)
            .expect("every union triangle should be on one exterior plane");
            match plane_colors[plane] {
                Some(color) => assert_eq!(rendered[0].color, color),
                None => plane_colors[plane] = Some(rendered[0].color),
            }
        }
        assert!(plane_colors.into_iter().all(|color| color.is_some()));
    }

    /// Model two depth layers and check blend order and opacity independently of a driver.
    #[test]
    fn result_depth_prepass_preserves_alpha_without_accumulating_hidden_faces() {
        /// Apply the result opacity to one scalar source and destination color channel.
        fn blend(source: f32, destination: f32) -> f32 {
            source * RESULT_FACE_ALPHA + destination * (1.0 - RESULT_FACE_ALPHA)
        }
        /// Select the nearer of the two depths before blending its color with the background.
        fn depth_prepass(draw_order: [(f32, f32); 2], background: f32) -> f32 {
            let (_, visible_color) = draw_order
                .into_iter()
                .min_by(|left, right| left.0.total_cmp(&right.0))
                .unwrap();
            blend(visible_color, background)
        }

        let background = 0.1;
        let hidden = (0.8, 0.28);
        let visible = (0.2, 0.94);
        let mesh_order_blend = blend(visible.1, blend(hidden.1, background));
        let depth_prepass_blend = depth_prepass([hidden, visible], background);

        assert_eq!(RESULT_FACE_ALPHA, 0.92);
        assert_ne!(mesh_order_blend, depth_prepass_blend);
        assert_eq!(
            depth_prepass_blend,
            depth_prepass([visible, hidden], background),
            "nearest-surface color should be independent of triangle order"
        );
    }
}

/// Offscreen tests of the same Glow resource constructors and exit hook as the native demo.
#[cfg(all(test, target_os = "linux"))]
#[path = "gl_tests.rs"]
mod gl_tests;

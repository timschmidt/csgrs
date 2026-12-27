//! Opt-in EGL pbuffer regressions. Intercept only allocation calls, leaving the driver
//! responsible for shaders, object identity, drawing state and deletion.

use super::*;
use eframe::{App as _, glow};
use glutin::{
    api::egl::{device::Device, display::Display},
    config::{ConfigSurfaceTypes, ConfigTemplateBuilder},
    context::ContextAttributesBuilder,
    prelude::*,
    surface::{PbufferSurface, SurfaceAttributesBuilder},
};
use std::{
    cell::{OnceCell, RefCell},
    ffi::CStr,
    num::NonZeroU32,
};

/// Driver names allocated during one renderer construction.
#[derive(Default)]
struct Allocations {
    /// Return zero on the buffer creation following this many successful buffers.
    fail_after: Option<usize>,
    /// Real buffer names forwarded to Glow before the injected failure.
    buffers: Vec<glow::NativeBuffer>,
    /// Real vertex array names, including the one preceding a failed buffer allocation.
    arrays: Vec<glow::NativeVertexArray>,
    /// Linked or partially initialized program names created by the backend.
    programs: Vec<glow::NativeProgram>,
}

thread_local! {
    /// EGL dispatch used by the three allocation interceptors on this context's thread.
    static DISPLAY: OnceCell<Display> = const { OnceCell::new() };
    /// Allocation trace and failure injection for the current attempt.
    static TRACE: RefCell<Allocations> = RefCell::default();
}

/// Forward Glow's one-name buffer allocation, or inject a null name at the selected stage.
/// The caller supplies a writable array of `count` names as required by glGenBuffers.
unsafe extern "system" fn gen_buffers(count: i32, names: *mut u32) {
    TRACE.with_borrow_mut(|trace| unsafe {
        if trace.fail_after == Some(trace.buffers.len()) {
            std::ptr::write_bytes(names, 0, count as usize);
            return;
        }
        let generate: unsafe extern "system" fn(i32, *mut u32) =
            std::mem::transmute(driver_proc(c"glGenBuffers"));
        generate(count, names);
        trace.buffers.extend(
            std::slice::from_raw_parts(names, count as usize)
                .iter()
                .filter_map(|&id| NonZeroU32::new(id).map(glow::NativeBuffer)),
        );
    });
}

/// Record the real VAO names written into the caller's glGenVertexArrays output array.
unsafe extern "system" fn gen_arrays(count: i32, names: *mut u32) {
    unsafe {
        let generate: unsafe extern "system" fn(i32, *mut u32) =
            std::mem::transmute(driver_proc(c"glGenVertexArrays"));
        generate(count, names);
        TRACE.with_borrow_mut(|trace| {
            trace.arrays.extend(
                std::slice::from_raw_parts(names, count as usize)
                    .iter()
                    .filter_map(|&id| NonZeroU32::new(id).map(glow::NativeVertexArray)),
            )
        });
    }
}

/// Return the real program name and remember it for the driver's glIsProgram query.
unsafe extern "system" fn create_program() -> u32 {
    let create: unsafe extern "system" fn() -> u32 =
        unsafe { std::mem::transmute(driver_proc(c"glCreateProgram")) };
    let id = unsafe { create() };
    TRACE.with_borrow_mut(|trace| {
        trace
            .programs
            .extend(NonZeroU32::new(id).map(glow::NativeProgram))
    });
    id
}

/// Resolve an entry point on the EGL display retained by this test thread.
fn driver_proc(name: &CStr) -> *const std::ffi::c_void {
    DISPLAY.with(|display| display.get().unwrap().get_proc_address(name))
}

/// Run an acceptance witness with a current desktop GL context on a one-pixel EGL surface.
fn with_gl(test: impl FnOnce(&glow::Context)) {
    unsafe {
        let (display, config) = Device::query_devices()
            .unwrap()
            .find_map(|device| {
                let display = Display::with_device(&device, None).ok()?;
                let template = ConfigTemplateBuilder::new()
                    .with_depth_size(crate::native_options().depth_buffer)
                    .with_surface_type(ConfigSurfaceTypes::PBUFFER)
                    .build();
                let config = display.find_configs(template).ok()?.next()?;
                Some((display, config))
            })
            .expect("requires an EGL device supporting pbuffers");
        let context = display
            .create_context(&config, &ContextAttributesBuilder::new().build(None))
            .unwrap();
        let size = NonZeroU32::MIN;
        let surface = display
            .create_pbuffer_surface(
                &config,
                &SurfaceAttributesBuilder::<PbufferSurface>::new().build(size, size),
            )
            .unwrap();
        let _current = context.make_current(&surface).unwrap();
        DISPLAY.with(|slot| slot.set(display).unwrap());
        let gl = glow::Context::from_loader_function_cstr(|name| match name.to_bytes() {
            b"glGenBuffers" => gen_buffers as *const _,
            b"glGenVertexArrays" => gen_arrays as *const _,
            b"glCreateProgram" => create_program as *const _,
            _ => driver_proc(name),
        });
        test(&gl);
    }
}

/// Query the real driver for all names recorded during an attempt.
fn assert_released(gl: &glow::Context) {
    TRACE.with_borrow(|trace| unsafe {
        assert!(
            trace.programs.iter().all(|&id| !gl.is_program(id)),
            "live program"
        );
        assert!(
            trace.buffers.iter().all(|&id| !gl.is_buffer(id)),
            "live buffer"
        );
        let is_array: unsafe extern "system" fn(u32) -> u8 =
            std::mem::transmute(driver_proc(c"glIsVertexArray"));
        assert!(
            trace.arrays.iter().all(|id| is_array(id.0.get()) == 0),
            "live vertex array"
        );
    });
}

/// Fail each of the eight VBO allocations, then retry successfully and invoke the exit hook twice.
#[test]
#[ignore = "requires an EGL device supporting desktop GL and pbuffers"]
fn allocation_failure_and_exit_release_all_gl_objects() {
    with_gl(|gl| {
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(
            egui::Context::default(),
        ));
        for fail_after in 0..8 {
            TRACE.set(Allocations {
                fail_after: Some(fail_after),
                ..Default::default()
            });
            assert!(unsafe { RenderResources::new(gl) }.is_err());
            TRACE.with_borrow(|trace| assert_eq!(trace.buffers.len(), fail_after));
            assert_released(gl);

            TRACE.set(Allocations::default());
            *app.render_resources.lock().unwrap() =
                Some(unsafe { RenderResources::new(gl) }.unwrap());
            TRACE.with_borrow(|trace| {
                assert_eq!(
                    (
                        trace.programs.len(),
                        trace.buffers.len(),
                        trace.arrays.len()
                    ),
                    (1, 8, 8)
                )
            });
            app.on_exit(Some(gl));
            app.on_exit(Some(gl));
            assert_released(gl);
        }
    });
}

/// A finite binary64 vertex can overflow a GPU attribute. Check callback cleanup and retry.
#[test]
#[ignore = "requires an EGL device supporting desktop GL and pbuffers"]
fn failed_upload_restores_draw_state_for_the_next_callback() {
    with_gl(|gl| {
        let mut app = MainApp::new(&eframe::CreationContext::_new_kittest(
            egui::Context::default(),
        ));
        let projection = app
            .camera()
            .expect("the initial orbit angle is finite")
            .projection64(
                Viewport::new(0.0, 0.0, 10.0, 10.0).unwrap(),
                GEOMETRY_CONTEXT.predicate_policy(),
            )
            .unwrap();
        let draw = |frame: &RenderFrame| {
            render_hypergraphics(
                gl,
                &app.render_resources,
                frame,
                &projection,
                RenderVisibility {
                    show_cube_a: true,
                    show_cube_b: true,
                    show_boolean_result: true,
                    show_wireframe: true,
                },
            )
        };
        let mut frame = app.render_scene.render_frame().unwrap();
        frame
            .result_wire
            .push(RenderVertex64::new([f64::MAX; 3], Color3::new(1.0, 1.0, 1.0).unwrap()).unwrap());
        assert!(draw(&frame).is_err());
        unsafe {
            assert!(!gl.is_enabled(glow::DEPTH_TEST));
            assert!(!gl.is_enabled(glow::POLYGON_OFFSET_FILL));
        }
        frame.result_wire.pop();
        draw(&frame).unwrap();
        app.on_exit(Some(gl));
    });
}

/// Render overlapping red and green triangles in both orders and read the actual pbuffer.
/// Only the nearer green surface contributes to the blended pixel.
#[test]
#[ignore = "requires an EGL device supporting desktop GL and pbuffers"]
fn depth_prepass_blends_the_front_surface_in_both_orders() {
    with_gl(|gl| unsafe {
        let program = UnlitProgram::new(gl).unwrap();
        let mut mesh = GpuColoredMesh::new(gl, Primitive::Triangles).unwrap();
        let identity = Projection64::try_from_column_major_f32([
            1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ])
        .unwrap();
        program.bind(gl, &identity).unwrap();
        gl.viewport(0, 0, 1, 1);
        gl.enable(glow::DEPTH_TEST);
        gl.enable(glow::BLEND);
        gl.blend_func(glow::SRC_ALPHA, glow::ONE_MINUS_SRC_ALPHA);
        gl.clear_color(0.0, 0.0, 0.0, 1.0);
        let front = (-0.5, Color3::new(0.0, 1.0, 0.0).unwrap());
        let back = (0.5, Color3::new(1.0, 0.0, 0.0).unwrap());
        for order in [[back, front], [front, back]] {
            gl.clear(glow::COLOR_BUFFER_BIT | glow::DEPTH_BUFFER_BIT);
            let vertices: Vec<_> = order
                .into_iter()
                .flat_map(|(z, color)| {
                    [[-1.0, -1.0, z], [1.0, -1.0, z], [0.0, 1.0, z]]
                        .map(|point| RenderVertex64::new(point, color).unwrap())
                })
                .collect();
            mesh.upload_render_vertices64(gl, &vertices).unwrap();
            draw_depth_prepassed_mesh(gl, &program, &mesh, RESULT_FACE_ALPHA).unwrap();
            let mut pixel = [0; 4];
            gl.read_pixels(
                0,
                0,
                1,
                1,
                glow::RGBA,
                glow::UNSIGNED_BYTE,
                glow::PixelPackData::Slice(Some(&mut pixel)),
            );
            assert_eq!([pixel[0], pixel[2]], [0, 0]);
            assert!(
                pixel[1].abs_diff((RESULT_FACE_ALPHA * 255.0).round() as u8) <= 1,
                "{pixel:?}"
            );
        }
        gl.use_program(None);
        mesh.destroy(gl);
        program.destroy(gl);
    });
}

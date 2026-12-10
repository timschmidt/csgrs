//! `glow` backend for exact meshes.
//!
//! The backend receives f64 render exports from hyperreal-owned scene data and
//! narrows them to OpenGL f32 attributes only at upload/uniform time.

use glow::{Context, HasContext as _};

use crate::camera::Projection64;
use crate::error::{Error, Result};
#[cfg(feature = "exact")]
use crate::geometry::ExactMesh;
use crate::render::{Primitive, RenderVertex64};

/// Shader input bound to the first three floats of each vertex.
const POSITION_ATTRIBUTE: u32 = 0;
/// Shader input bound to the linear RGB triplet after the position.
const COLOR_ATTRIBUTE: u32 = 1;
/// WebGL spelling accepted for ES 1.00 vertex array support.
const OES_VERTEX_ARRAY_OBJECT: &str = "OES_vertex_array_object";
/// GL-prefixed OES extension name accepted for the same vertex array path.
const GL_OES_VERTEX_ARRAY_OBJECT: &str = "GL_OES_vertex_array_object";
/// Apple extension name accepted when checking vertex array support.
const GL_APPLE_VERTEX_ARRAY_OBJECT: &str = "GL_APPLE_vertex_array_object";

/// Desktop vertex stage that transforms XYZ and passes linear RGB to the fragment stage.
const VS_UNLIT: &str = r#"#version 330
uniform mat4 u_mvp;
layout(location=0) in vec3 a_pos;
layout(location=1) in vec3 a_col;
out vec3 v_col;
void main() { v_col = a_col; gl_Position = u_mvp * vec4(a_pos, 1.0); }
"#;

/// Desktop fragment stage that combines interpolated color with the current alpha.
const FS_UNLIT: &str = r#"#version 330
uniform float u_alpha;
in vec3 v_col;
out vec4 o_col;
void main() { o_col = vec4(v_col, u_alpha); }
"#;

/// ES 3.00 vertex stage with explicit position and color locations.
const VS_UNLIT_ES300: &str = r#"#version 300 es
precision highp float;
uniform mat4 u_mvp;
layout(location=0) in vec3 a_pos;
layout(location=1) in vec3 a_col;
out vec3 v_col;
void main() { v_col = a_col; gl_Position = u_mvp * vec4(a_pos, 1.0); }
"#;

/// ES 3.00 fragment stage with an explicit RGBA output.
const FS_UNLIT_ES300: &str = r#"#version 300 es
precision highp float;
uniform float u_alpha;
in vec3 v_col;
out vec4 o_col;
void main() { o_col = vec4(v_col, u_alpha); }
"#;

/// ES 1.00 vertex stage using attributes whose locations are bound before linking.
const VS_UNLIT_ES100: &str = r#"#version 100
precision highp float;
uniform mat4 u_mvp;
attribute vec3 a_pos;
attribute vec3 a_col;
varying vec3 v_col;
void main() { v_col = a_col; gl_Position = u_mvp * vec4(a_pos, 1.0); }
"#;

/// ES 1.00 fragment stage writing interpolated RGB and uniform alpha to the built-in output.
const FS_UNLIT_ES100: &str = r#"#version 100
precision mediump float;
uniform float u_alpha;
varying vec3 v_col;
void main() { gl_FragColor = vec4(v_col, u_alpha); }
"#;

/// GPU-side colored mesh with an interleaved `xyz rgb` stride.
#[must_use = "GPU objects must be released with GpuColoredMesh::destroy"]
pub struct GpuColoredMesh {
    /// Vertex array holding the XYZ and RGB attribute bindings for this mesh.
    vao: glow::VertexArray,
    /// Buffer holding the interleaved binary32 attributes in the owning GL context.
    vbo: glow::Buffer,
    /// Number of uploaded vertices to draw, validated against the signed GL count limit.
    vertex_count: i32,
    /// Grouping used by the draw call. An exact mesh upload sets it from the source mesh.
    primitive: Primitive,
}

impl GpuColoredMesh {
    /// Create an empty GPU mesh.
    ///
    /// # Safety
    ///
    /// `gl` must be a current, valid OpenGL context and access to it must be
    /// serialized according to the context's thread-affinity rules. GLSL ES
    /// 1.00 contexts must expose `OES_vertex_array_object`.
    pub unsafe fn new(gl: &Context, primitive: Primitive) -> Result<Self> {
        unsafe {
            validate_vertex_array_support(
                context_shader_dialect(gl),
                gl.supported_extensions().iter().map(String::as_str),
            )?;
            let vao = gl.create_vertex_array().map_err(Error::Backend)?;
            let vbo = match gl.create_buffer() {
                Ok(vbo) => vbo,
                Err(error) => {
                    gl.delete_vertex_array(vao);
                    return Err(Error::Backend(error));
                }
            };
            gl.bind_vertex_array(Some(vao));
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(vbo));
            gl.enable_vertex_attrib_array(POSITION_ATTRIBUTE);
            gl.vertex_attrib_pointer_f32(POSITION_ATTRIBUTE, 3, glow::FLOAT, false, 24, 0);
            gl.enable_vertex_attrib_array(COLOR_ATTRIBUTE);
            gl.vertex_attrib_pointer_f32(COLOR_ATTRIBUTE, 3, glow::FLOAT, false, 24, 12);
            gl.bind_vertex_array(None);
            Ok(Self {
                vao,
                vbo,
                vertex_count: 0,
                primitive,
            })
        }
    }

    /// Upload already exported f64 render vertices, narrowing to f32 at the GL edge.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this mesh's objects, and
    /// access must be serialized according to its thread-affinity rules.
    pub unsafe fn upload_render_vertices64(
        &mut self,
        gl: &Context,
        vertices: &[RenderVertex64],
    ) -> Result<()> {
        let vertex_count = vertex_count_i32(vertices.len())?;
        let mut packed = Vec::with_capacity(vertices.len().checked_mul(6).ok_or(
            Error::VertexCountOverflow {
                count: vertices.len(),
            },
        )?);
        for vertex in vertices {
            for &value in vertex.position() {
                packed.push(f64_to_f32(value, "vertex position")?);
            }
            packed.extend_from_slice(&vertex.color().to_array());
        }
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(&packed),
                glow::STATIC_DRAW,
            );
        }
        self.vertex_count = vertex_count;
        Ok(())
    }

    /// Upload a flat interleaved `xyz rgb` f32 buffer without repacking it.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this mesh's objects, and
    /// access must be serialized according to its thread-affinity rules.
    pub unsafe fn upload_xyz_rgb_f32(&mut self, gl: &Context, values: &[f32]) -> Result<()> {
        let vertex_count = validate_xyz_rgb_f32(values)?;
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(values),
                glow::STATIC_DRAW,
            );
        }
        self.vertex_count = vertex_count;
        Ok(())
    }

    /// Export and upload a hyperreal-owned mesh.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this mesh's objects, and
    /// access must be serialized according to its thread-affinity rules.
    #[cfg(feature = "exact")]
    pub unsafe fn upload_exact_mesh(&mut self, gl: &Context, mesh: &ExactMesh) -> Result<()> {
        let vertex_count = vertex_count_i32(mesh.vertex_count())?;
        let mut packed = Vec::with_capacity(mesh.vertex_count().checked_mul(6).ok_or(
            Error::VertexCountOverflow {
                count: mesh.vertex_count(),
            },
        )?);
        for vertex in mesh.vertices() {
            let position =
                vertex
                    .position
                    .to_f64_array_lossy()
                    .ok_or(Error::NonFiniteProjection {
                        value: "vertex position",
                    })?;
            for value in position {
                packed.push(f64_to_f32(value, "vertex position")?);
            }
            packed.extend_from_slice(&vertex.color.to_array());
        }
        self.primitive = mesh.primitive();
        unsafe {
            gl.bind_buffer(glow::ARRAY_BUFFER, Some(self.vbo));
            gl.buffer_data_u8_slice(
                glow::ARRAY_BUFFER,
                bytemuck::cast_slice(&packed),
                glow::STATIC_DRAW,
            );
        }
        self.vertex_count = vertex_count;
        Ok(())
    }

    /// Return whether the mesh currently has no uploaded vertices.
    pub const fn is_empty(&self) -> bool {
        self.vertex_count == 0
    }

    /// Draw the mesh.
    ///
    /// # Safety
    ///
    /// A compatible shader program must be bound, `gl` must be the current
    /// context that owns this mesh, and access must be serialized according to
    /// its thread-affinity rules.
    pub unsafe fn draw(&self, gl: &Context) {
        if self.vertex_count == 0 {
            return;
        }
        unsafe {
            gl.bind_vertex_array(Some(self.vao));
            gl.draw_arrays(self.primitive.to_glow(), 0, self.vertex_count);
        }
    }

    /// Delete this mesh's GPU objects through their owning context.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this mesh's objects, access
    /// must be serialized according to its thread-affinity rules, and the
    /// objects must not already have been deleted through another API.
    pub unsafe fn destroy(self, gl: &Context) {
        unsafe {
            gl.delete_buffer(self.vbo);
            gl.delete_vertex_array(self.vao);
        }
    }
}

// SAFETY: This type stores only GL object names and CPU metadata, not a context.
// Each unsafe method requires the caller to use the owning context and obey its
// thread-affinity rules.
unsafe impl Send for GpuColoredMesh {}
unsafe impl Sync for GpuColoredMesh {}

/// Unlit shader program compatible with [`GpuColoredMesh`].
#[must_use = "GPU objects must be released with UnlitProgram::destroy"]
pub struct UnlitProgram {
    /// Linked program owned until explicit destruction through the current context.
    prog: glow::Program,
    /// Transform uniform populated from the narrowed projection at each bind.
    u_mvp: glow::UniformLocation,
    /// Fragment opacity uniform reset to one on each bind.
    u_alpha: glow::UniformLocation,
}

impl UnlitProgram {
    /// Compile the unlit shader program.
    ///
    /// # Safety
    ///
    /// `gl` must be a current, valid OpenGL context and access to it must be
    /// serialized according to the context's thread-affinity rules.
    pub unsafe fn new(gl: &Context) -> Result<Self> {
        unsafe {
            let (vs_src, fs_src) = unlit_shader_sources(gl);
            let prog = compile(gl, vs_src, fs_src)?;
            let Some(u_mvp) = gl.get_uniform_location(prog, "u_mvp") else {
                gl.delete_program(prog);
                return Err(Error::Backend("unlit shader missing u_mvp".to_string()));
            };
            let Some(u_alpha) = gl.get_uniform_location(prog, "u_alpha") else {
                gl.delete_program(prog);
                return Err(Error::Backend("unlit shader missing u_alpha".to_string()));
            };
            Ok(Self {
                prog,
                u_mvp,
                u_alpha,
            })
        }
    }

    /// Bind the program and upload the f64 projection matrix after f32 narrowing.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this program, and access
    /// must be serialized according to its thread-affinity rules.
    pub unsafe fn bind(&self, gl: &Context, projection: &Projection64) -> Result<()> {
        let matrix = projection.to_f32_array()?;
        unsafe {
            gl.use_program(Some(self.prog));
            gl.uniform_matrix_4_f32_slice(Some(&self.u_mvp), false, &matrix);
            gl.uniform_1_f32(Some(&self.u_alpha), 1.0);
        }
        Ok(())
    }

    /// Override fragment alpha until the next bind.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this program, access must be
    /// serialized according to its thread-affinity rules, and this program
    /// must be current.
    pub unsafe fn set_alpha(&self, gl: &Context, alpha: f32) -> Result<()> {
        if !alpha.is_finite() {
            return Err(Error::NonFinitePrimitive { value: "alpha" });
        }
        unsafe {
            gl.uniform_1_f32(Some(&self.u_alpha), alpha);
        }
        Ok(())
    }

    /// Delete this shader program through its owning context.
    ///
    /// # Safety
    ///
    /// `gl` must be the current context that owns this program, access must be
    /// serialized according to its thread-affinity rules, and the program must
    /// not already have been deleted through another API.
    pub unsafe fn destroy(self, gl: &Context) {
        unsafe { gl.delete_program(self.prog) }
    }
}

// SAFETY: As above, the program stores object names and uniform locations but
// not a context; callers must enforce context ownership and thread affinity.
unsafe impl Send for UnlitProgram {}
unsafe impl Sync for UnlitProgram {}

/// Select compatible vertex and fragment stages as a pair for the current context.
fn unlit_shader_sources(gl: &Context) -> (&'static str, &'static str) {
    match context_shader_dialect(gl) {
        ShaderDialect::Desktop330 => (VS_UNLIT, FS_UNLIT),
        ShaderDialect::Es300 => (VS_UNLIT_ES300, FS_UNLIT_ES300),
        ShaderDialect::Es100 => (VS_UNLIT_ES100, FS_UNLIT_ES100),
    }
}

/// Read the shading-language version from the caller’s current GL context.
fn context_shader_dialect(gl: &Context) -> ShaderDialect {
    let shading_language = unsafe { gl.get_parameter_string(glow::SHADING_LANGUAGE_VERSION) };
    shader_dialect(&shading_language)
}

/// Select the shader pair and, for ES 1.00, the vertex-array capability check.
#[derive(Clone, Copy, Debug, Eq, PartialEq)]
enum ShaderDialect {
    /// Desktop GLSL with explicit vertex attribute locations.
    Desktop330,
    /// Embedded GLSL with explicit inputs and fragment output.
    Es300,
    /// Legacy embedded GLSL with attribute bindings supplied by the linker.
    Es100,
}

/// Recognize embedded version strings by their WebGL or GLSL ES markers. An unreadable
/// embedded major version uses the ES 1.00 shaders. Other strings select desktop GLSL.
fn shader_dialect(shading_language: &str) -> ShaderDialect {
    let is_embedded = shading_language.starts_with("WebGL")
        || shading_language.contains("OpenGL ES")
        || shading_language.contains("GLSL ES");
    if !is_embedded {
        return ShaderDialect::Desktop330;
    }

    let major = shading_language
        .find(|character: char| character.is_ascii_digit())
        .and_then(|start| shading_language[start..].split('.').next())
        .and_then(|major| major.parse::<u32>().ok())
        .unwrap_or(1);
    if major >= 3 {
        ShaderDialect::Es300
    } else {
        ShaderDialect::Es100
    }
}

/// Require one recognized vertex-array extension for ES 1.00 before creating GPU objects.
fn validate_vertex_array_support<'a>(
    dialect: ShaderDialect,
    extensions: impl IntoIterator<Item = &'a str>,
) -> Result<()> {
    if dialect != ShaderDialect::Es100 {
        return Ok(());
    }
    let has_vertex_arrays = extensions.into_iter().any(|extension| {
        matches!(
            extension,
            OES_VERTEX_ARRAY_OBJECT | GL_OES_VERTEX_ARRAY_OBJECT | GL_APPLE_VERTEX_ARRAY_OBJECT
        )
    });
    if has_vertex_arrays {
        Ok(())
    } else {
        Err(Error::UnsupportedBackend {
            capability: "OES_vertex_array_object",
        })
    }
}

impl Primitive {
    /// Select the GL draw mode for independent line pairs or triangle triples.
    fn to_glow(self) -> u32 {
        match self {
            Self::Lines => glow::LINES,
            Self::Triangles => glow::TRIANGLES,
        }
    }
}

/// Compile both stages, bind the two mesh attributes and link the program. Failures release
/// objects already allocated here and return the driver diagnostic. The caller supplies
/// a current context and owns the linked program on success.
unsafe fn compile(gl: &Context, vs_src: &str, fs_src: &str) -> Result<glow::Program> {
    unsafe {
        let make = |kind: u32, src: &str| -> Result<glow::Shader> {
            let shader = gl.create_shader(kind).map_err(Error::Backend)?;
            gl.shader_source(shader, src);
            gl.compile_shader(shader);
            if !gl.get_shader_compile_status(shader) {
                let log = gl.get_shader_info_log(shader);
                gl.delete_shader(shader);
                return Err(Error::Backend(format!("shader compile error: {log}")));
            }
            Ok(shader)
        };
        let vs = make(glow::VERTEX_SHADER, vs_src)?;
        let fs = match make(glow::FRAGMENT_SHADER, fs_src) {
            Ok(fs) => fs,
            Err(error) => {
                gl.delete_shader(vs);
                return Err(error);
            }
        };
        let prog = match gl.create_program() {
            Ok(prog) => prog,
            Err(error) => {
                gl.delete_shader(vs);
                gl.delete_shader(fs);
                return Err(Error::Backend(error));
            }
        };
        gl.attach_shader(prog, vs);
        gl.attach_shader(prog, fs);
        gl.bind_attrib_location(prog, POSITION_ATTRIBUTE, "a_pos");
        gl.bind_attrib_location(prog, COLOR_ATTRIBUTE, "a_col");
        gl.link_program(prog);
        gl.delete_shader(vs);
        gl.delete_shader(fs);
        if !gl.get_program_link_status(prog) {
            let log = gl.get_program_info_log(prog);
            gl.delete_program(prog);
            return Err(Error::Backend(format!("shader link error: {log}")));
        }
        Ok(prog)
    }
}

/// Narrow a display coordinate to binary32, distinguishing nonfinite input from
/// overflow during narrowing. Rounding and underflow to signed zero are permitted.
fn f64_to_f32(value: f64, name: &'static str) -> Result<f32> {
    if !value.is_finite() {
        return Err(Error::NonFiniteProjection { value: name });
    }
    let narrowed = value as f32;
    if !narrowed.is_finite() {
        return Err(Error::F32Overflow { value: name });
    }
    Ok(narrowed)
}

/// Validate a vertex count before passing it to the signed GL draw interface.
fn vertex_count_i32(count: usize) -> Result<i32> {
    i32::try_from(count).map_err(|_| Error::VertexCountOverflow { count })
}

/// Check the six-float layout and require finite components before any buffer upload.
/// Return the number of complete vertices as a GL draw count.
fn validate_xyz_rgb_f32(values: &[f32]) -> Result<i32> {
    /// Three position components followed by three linear color components.
    const STRIDE: usize = 6;
    if !values.len().is_multiple_of(STRIDE) {
        return Err(Error::InvalidVertexDataLength {
            values: values.len(),
            stride: STRIDE,
        });
    }
    if values.iter().any(|value| !value.is_finite()) {
        return Err(Error::NonFinitePrimitive {
            value: "render vertex",
        });
    }
    vertex_count_i32(values.len() / STRIDE)
}

#[cfg(test)]
/// Exercise the shader and upload contracts without creating a window or GL context.
mod tests {
    use super::*;

    #[test]
    /// Select the expected source pair for desktop, WebGL and native embedded version strings.
    fn shader_dialect_distinguishes_webgl_versions() {
        assert_eq!(shader_dialect("WebGL GLSL ES 1.0"), ShaderDialect::Es100);
        assert_eq!(
            shader_dialect("WebGL GLSL ES 3.00 (OpenGL ES 3.0 Chromium)"),
            ShaderDialect::Es300
        );
        assert_eq!(
            shader_dialect("OpenGL ES GLSL ES 1.00"),
            ShaderDialect::Es100
        );
        assert_eq!(shader_dialect("4.60 NVIDIA"), ShaderDialect::Desktop330);
    }

    #[test]
    /// Accept all supported extension spellings and diagnose their absence on ES 1.00.
    fn es100_requires_a_vertex_array_extension_without_panicking() {
        assert!(matches!(
            validate_vertex_array_support(ShaderDialect::Es100, std::iter::empty()),
            Err(Error::UnsupportedBackend {
                capability: "OES_vertex_array_object"
            })
        ));
        for extension in [
            OES_VERTEX_ARRAY_OBJECT,
            GL_OES_VERTEX_ARRAY_OBJECT,
            GL_APPLE_VERTEX_ARRAY_OBJECT,
        ] {
            validate_vertex_array_support(ShaderDialect::Es100, [extension]).unwrap();
        }
        validate_vertex_array_support(ShaderDialect::Es300, std::iter::empty()).unwrap();
        validate_vertex_array_support(ShaderDialect::Desktop330, std::iter::empty()).unwrap();
    }

    #[test]
    /// Keep the legacy shader attribute names aligned with the bound vertex slots.
    fn shader_attribute_contract_matches_mesh_layout() {
        assert_eq!(POSITION_ATTRIBUTE, 0);
        assert_eq!(COLOR_ATTRIBUTE, 1);
        assert!(VS_UNLIT_ES100.contains("attribute vec3 a_pos;"));
        assert!(VS_UNLIT_ES100.contains("attribute vec3 a_col;"));
    }

    #[test]
    /// Require the first bytes of each shader to identify its GLSL version.
    fn shader_version_directives_are_first() {
        for source in [
            VS_UNLIT,
            FS_UNLIT,
            VS_UNLIT_ES300,
            FS_UNLIT_ES300,
            VS_UNLIT_ES100,
            FS_UNLIT_ES100,
        ] {
            assert!(source.starts_with("#version"));
        }
    }

    /// Record the two failure classes and permitted rounding at the display boundary.
    #[test]
    fn render_narrowing_distinguishes_overflow_from_nonfinite_input() {
        for value in [f64::NAN, f64::NEG_INFINITY, f64::INFINITY] {
            assert!(matches!(
                f64_to_f32(value, "x"),
                Err(Error::NonFiniteProjection { value: "x" })
            ));
        }
        for sign in [-1.0, 1.0] {
            assert!(matches!(
                f64_to_f32(sign * f64::MAX, "x"),
                Err(Error::F32Overflow { value: "x" })
            ));
            let boundary = sign as f32 * f32::MAX;
            assert_eq!(f64_to_f32(f64::from(boundary), "x").unwrap(), boundary);
            let underflow = f64_to_f32(sign * f64::MIN_POSITIVE, "x").unwrap();
            assert_eq!(underflow.to_bits(), (sign as f32 * 0.0).to_bits());
        }
    }

    #[test]
    /// Exercise the largest GL draw count and its first unrepresentable successor.
    fn vertex_count_rejects_values_outside_glsizei() {
        assert_eq!(vertex_count_i32(i32::MAX as usize).unwrap(), i32::MAX);
        if usize::BITS > 32 {
            assert!(matches!(
                vertex_count_i32(i32::MAX as usize + 1),
                Err(Error::VertexCountOverflow { .. })
            ));
        }
    }

    #[test]
    /// Reject a partial row and a nonfinite coordinate before accepting two complete vertices.
    fn flat_vertex_data_requires_complete_xyz_rgb_vertices() {
        assert!(matches!(
            validate_xyz_rgb_f32(&[0.0; 7]),
            Err(Error::InvalidVertexDataLength {
                values: 7,
                stride: 6
            })
        ));
        assert!(matches!(
            validate_xyz_rgb_f32(&[0.0, 0.0, f32::NAN, 1.0, 1.0, 1.0]),
            Err(Error::NonFinitePrimitive {
                value: "render vertex"
            })
        ));
        assert_eq!(validate_xyz_rgb_f32(&[0.0; 12]).unwrap(), 2);
    }
}

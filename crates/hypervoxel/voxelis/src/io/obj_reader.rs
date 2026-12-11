//! Position-only OBJ triangles for the surface voxelizer.

use std::{
    fs::File,
    io::{self, BufRead, BufReader},
    path::Path,
};

use glam::{DVec3, IVec3};

/// Binary64 vertex positions and triangle connectivity extracted from OBJ text.
pub struct Obj {
    /// Positions in input order, including vertices unused by a face.
    pub vertices: Vec<DVec3>,
    /// Three positive, one-based position indices per triangle, in authored order.
    pub faces: Vec<IVec3>,
    /// Componentwise vertex minima and maxima. Empty input retains inverted bounds.
    pub aabb: (DVec3, DVec3),
    /// Binary64 difference between the bounds, or zero for an empty vertex list.
    pub size: DVec3,
}

impl Obj {
    /// Load the supported triangle records from a UTF-8 file and print its bounds.
    /// Panics on I/O or input errors. [`Self::read`] returns these errors to callers.
    pub fn parse<P: AsRef<Path> + ?Sized>(path: &P) -> Self {
        #[cfg(feature = "tracy")]
        let _span = tracy_client::span!("Obj::parse");

        println!("Parsing obj file: {}", path.as_ref().display());
        let file = File::open(path).unwrap();
        let mesh = Self::read(BufReader::new(file)).unwrap();
        println!("Parsed obj file: {}", path.as_ref().display());
        println!("Vertices: {}", mesh.vertices.len());
        println!("Faces: {}", mesh.faces.len());
        println!("Size: {:?}", mesh.size);
        println!("AABB: {:?}, {:?}", mesh.aabb.0, mesh.aabb.1);
        mesh
    }

    /// Read Cartesian x/y/z from each `v` record and exactly three signed
    /// position indices from each `f` record. Positive indices can refer forward.
    /// Negative indices count back from the vertices preceding that face.
    /// Extra vertex attributes, other record types and comments are ignored.
    ///
    /// Returns an I/O error on read failure, or `InvalidData` for malformed
    /// coordinates, nonfinite positions or extent, unresolved indices, polygons
    /// and texture/normal-qualified face indices. Storage grows with the vertex
    /// and triangle counts and the longest input line.
    pub fn read(reader: impl BufRead) -> io::Result<Self> {
        let mut vertices = Vec::new();
        let mut faces = Vec::new();
        let mut min = DVec3::splat(f64::MAX);
        let mut max = DVec3::splat(f64::MIN);

        for (line_index, line) in reader.lines().enumerate() {
            let line = line?;
            let record = line.split_once('#').map_or(line.as_str(), |(text, _)| text);
            let mut tokens = record.split_whitespace();
            let invalid = |message: &str| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("line {}: {message}", line_index + 1),
                )
            };
            match tokens.next() {
                Some("v") => {
                    let mut coords = [0.0; 3];
                    for coord in &mut coords {
                        *coord = tokens
                            .next()
                            .and_then(|s| s.parse::<f64>().ok())
                            .filter(|n| n.is_finite())
                            .ok_or_else(|| invalid("expected finite vertex coordinates"))?;
                    }
                    let vertex = DVec3::from_array(coords);
                    min = min.min(vertex);
                    max = max.max(vertex);
                    vertices.push(vertex);
                }
                Some("f") => {
                    let mut face = [0; 3];
                    for corner in &mut face {
                        let index = tokens
                            .next()
                            .and_then(|s| s.parse::<i32>().ok())
                            .ok_or_else(|| invalid("expected three integer position indices"))?;
                        *corner = if index < 0 {
                            vertices
                                .len()
                                .checked_sub(index.unsigned_abs() as usize - 1)
                                .and_then(|one_based| i32::try_from(one_based).ok())
                                .unwrap_or(0)
                        } else {
                            index
                        };
                        if *corner == 0 {
                            return Err(invalid(
                                "position index is zero or outside its vertex range",
                            ));
                        }
                    }
                    if tokens.next().is_some() {
                        return Err(invalid("only triangular faces are supported"));
                    }
                    faces.push(IVec3::from_array(face));
                }
                _ => {}
            }
        }

        for (i, face) in faces.iter().enumerate() {
            if face.max_element() as usize > vertices.len() {
                return Err(io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("face {} references a missing vertex", i + 1),
                ));
            }
        }
        let size = if vertices.is_empty() {
            DVec3::ZERO
        } else {
            max - min
        };
        if !size.is_finite() {
            return Err(io::Error::new(
                io::ErrorKind::InvalidData,
                "vertex extent exceeds binary64",
            ));
        }
        Ok(Self {
            vertices,
            faces,
            aabb: (min, max),
            size,
        })
    }
}

/** Detached display buffers returned by MeshJs.to_arrays. */
export interface CsgRsMeshArrays {
  /** Packed XYZ triples in model coordinates. */
  positions: Float64Array
  /** One XYZ normal per vertex. */
  normals: Float64Array
  /** Vertex indices in triangle order. */
  indices: Uint32Array
}

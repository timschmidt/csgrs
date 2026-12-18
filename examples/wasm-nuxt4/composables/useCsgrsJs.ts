import type { CsgRsMeshArrays } from '../types'

type Package = typeof import('csgrs-js/csgrs.js')
type Mesh = InstanceType<Package['MeshJs']>

// The bundler initializes the published WASM module once per browser realm.
// Resolve its types and code from the same package, including on a clean checkout.
let loaded = false

export function useCsgrsJs() {
  async function loadWasm() {
    const csgrs = await import('csgrs-js/csgrs.js')
    loaded = true
    return csgrs
  }

  // Time construction and copying only. The client renders detached arrays
  // and has no further use for the returned mesh handles.
  async function generate(build: (csgrs: Package) => Mesh[]) {
    const csgrs = await loadWasm()
    const start = performance.now()
    const solids = build(csgrs)
    try {
      const meshes = solids.map(s => s.to_arrays() as CsgRsMeshArrays)
      return { meshes, metrics: { generation: performance.now() - start } }
    } finally {
      for (const solid of solids) solid.free()
    }
  }

  return { loadWasm, generate, isLoaded: () => loaded }
}

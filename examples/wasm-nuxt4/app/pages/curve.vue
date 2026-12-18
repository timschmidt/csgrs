<template>
  <Viewer :meshes="meshes" :metrics="metrics" />
</template>

<script setup lang="ts">
import Viewer from '../../components/Viewer.vue'
import { useCsgrsJs } from '../../composables/useCsgrsJs'

const { meshes, metrics } = await useCsgrsJs().generate(({ MeshJs, SketchJs }) => {
  const polygon = SketchJs.polygon([[-20, -10], [20, -10], [15, 10], [-15, 20]])
  const rectangle = SketchJs.rectangle(40, 20)
  const disk = SketchJs.circle(15, 32)
  // Build in local coordinates so moving a column cannot alter its sweep.
  const path = [[0, 0, 0], [0, 0, 10], [0, 5, 20], [-5, -5, 30]]
  const profiles = [polygon, rectangle, disk]
  const solids = [polygon.extrude(30), rectangle.extrudeVector(10, -10, 10), disk.sweep(path)]
  const columns = [0, 50, 95]
  // The published SketchJs.toArrays uses overlapping index triples for
  // expanded triangles. Use the mesh exporter for both rows.
  return [
    ...profiles.map((shape, i) => MeshJs.fromSketch(shape).translate(columns[i]!, 0, 0)),
    ...solids.map((shape, i) => shape.translate(columns[i]!, 50, 0)),
  ]
})
</script>

<template>
  <Viewer :meshes="meshes" :metrics="metrics" />
</template>

<script setup lang="ts">
import Viewer from '../../components/Viewer.vue'
import { useCsgrsJs } from '../../composables/useCsgrsJs'

const { meshes, metrics } = await useCsgrsJs().generate(({ MeshJs, SketchJs }) => {
  const disk = SketchJs.circle(10, 32).extrude(30)
  const sphere = MeshJs.sphere(20, 64, 64).translate(20, 0, 0)
  const box = MeshJs.cuboid(10, 10, 5).translate(0, 0, 25)
  const octahedron = MeshJs.octahedron(10).rotate(30, 0, 0).translate(-10, 5, 20)
  return [disk.difference(sphere).difference(box).difference(octahedron)]
})
</script>

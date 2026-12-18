<template>
  <Viewer :meshes="meshes" :metrics="metrics" />
</template>

<script setup lang="ts">
import Viewer from '../../components/Viewer.vue'
import { useCsgrsJs } from '../../composables/useCsgrsJs'

const { meshes, metrics } = await useCsgrsJs().generate(({ MeshJs }) => {
  return [
    MeshJs.cuboid(15, 20, 25).translate(-7.5, -10, -12.5),
    MeshJs.sphere(15, 32, 32),
    MeshJs.cylinder(10, 10, 30),
    MeshJs.octahedron(15),
    MeshJs.icosahedron(15),
    MeshJs.egg(15, 20, 16, 16),
    MeshJs.torus(10, 3, 16, 16),
    MeshJs.spur_gear_involute(2, 10, 20, 0, 0, 5, 5),
    MeshJs.teardrop(20, 30, 16, 20).rotate(90, 0, 0),
  ].map((mesh, i) => mesh.translate((i % 3) * 35, Math.floor(i / 3) * 35, 0))
})
</script>

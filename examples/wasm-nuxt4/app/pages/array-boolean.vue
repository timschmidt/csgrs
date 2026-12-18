<template>
  <Viewer :meshes="meshes" :metrics="metrics" />
</template>

<script setup lang="ts">
import Viewer from '../../components/Viewer.vue'
import { useCsgrsJs } from '../../composables/useCsgrsJs'

const { meshes, metrics } = await useCsgrsJs().generate(({ MeshJs }) => {
  const box = MeshJs.cuboid(100, 5, 5).translate(-50, -2.5, -2.5)
  const row = box.distributeLinear(100, 0, 10, 0, 10)
  const cutter = MeshJs.cuboid(100, 1500, 10).rotate(0, 0, 5).translate(50, -20, -5)
  return [row.difference(cutter)]
})
</script>

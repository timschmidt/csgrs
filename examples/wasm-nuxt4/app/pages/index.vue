<template>
  <Viewer :meshes="meshes" :metrics="metrics" />
</template>

<script setup lang="ts">
import Viewer from '../../components/Viewer.vue'
import { useCsgrsJs } from '../../composables/useCsgrsJs'

const { meshes, metrics } = await useCsgrsJs().generate(({ MeshJs }) => {
  const box = MeshJs.cuboid(20, 20, 20).translate(-10, -10, -10)
  return [box.difference(MeshJs.sphere(12.5, 16, 16))]
})
</script>

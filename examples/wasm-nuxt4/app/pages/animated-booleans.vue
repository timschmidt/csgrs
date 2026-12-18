<template>
  <div>
    <Viewer :meshes="meshes" :metrics="metrics" />
  </div>
</template>

<script setup lang="ts">

import type { CsgRsMeshArrays } from '../../types';
import { useCsgrsJs } from '../../composables/useCsgrsJs';
const { loadWasm } = useCsgrsJs();

import Viewer from '../../components/Viewer.vue';

const meshes = shallowRef<CsgRsMeshArrays[]>([]);
const metrics = ref<Record<string, number>>({});

// Register the lifecycle hooks before any asynchronous work. If the user
// leaves during import, the resolved module must not start a detached loop.
const sources: import('csgrs-js/csgrs.js').MeshJs[] = [];
let stopped = false;
let frame = 0;

onBeforeUnmount(() => {
  stopped = true;
  cancelAnimationFrame(frame);
  for (const mesh of sources) mesh.free();
});

onMounted(async () => {
  const { MeshJs } = await loadWasm();
  if (stopped) return;
  const start = performance.now();
  const box = MeshJs.cuboid(30, 30, 40);
  const main = box.translate(-15, -15, -25);
  const cutter = MeshJs.cuboid(25, 25, 25);
  const octahedron = MeshJs.octahedron(15);
  const addition = MeshJs.cuboid(15, 15, 15);
  box.free();
  sources.push(main, cutter, octahedron, addition);

  function animate(now: number) {
    const begin = performance.now();
    const angle = ((now - start) % 5000) / 5000 * Math.PI * 2;
    const x = 15 * Math.cos(angle);
    const y = 15 * Math.sin(angle);
    const z = 20 * Math.sin(angle * 2);

    // WASM operations return new handles. Release intermediate solids once
    // the viewer owns a copy of the triangle data, including on failure.
    const solids: InstanceType<typeof MeshJs>[] = [];
    function keep(mesh: InstanceType<typeof MeshJs>) {
      solids.push(mesh);
      return mesh;
    }
    try {
      const cut = keep(cutter.translate(x - 10, y - 10, z - 10));
      const octa = keep(octahedron.translate(x, 0, 0));
      const add = keep(addition.translate(-x - 10, -y - 10, z - 10));
      const carved = keep(main.difference(cut));
      const combined = keep(carved.union(add));
      const result = keep(combined.difference(octa));
      meshes.value = [result.to_arrays() as CsgRsMeshArrays];
    } finally {
      for (const solid of solids) solid.free();
    }
    metrics.value['generation per frame'] = performance.now() - begin;
    frame = requestAnimationFrame(animate);
  }

  frame = requestAnimationFrame(animate);
});
</script>

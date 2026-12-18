<template>
  <div>
    <header>
      <span id="title"><a href="https://github.com/timschmidt/csgrs/tree/main/examples/wasm-nuxt4">csgrs-js</a></span>
      <select aria-label="Example" :value="route.path" @change="goToPage">
        <option v-for="page in pages" :key="page.path" :value="page.path">{{ page.label }}</option>
      </select>
      {{ current?.description }}
    </header>
    <slot />
  </div>
</template>

<script setup lang="ts">
const pages = [
  { path: '/', label: 'Hello Boolean', description: 'Subtract a sphere from a box.' },
  { path: '/primitives', label: 'Primitives', description: 'Explore nine mesh constructors.' },
  { path: '/animated-booleans', label: 'Animated booleans', description: 'Move three solids through a box.' },
  { path: '/array-boolean', label: 'Array boolean', description: 'Cut a row of 100 boxes.' },
  { path: '/bigger-boolean', label: 'Bigger boolean', description: 'Cut three shapes from an extruded disk.' },
  { path: '/curve', label: 'Curve regions', description: 'Extrude and sweep sampled profiles.' },
]
const route = useRoute()
const current = computed(() => pages.find(page => page.path === route.path))

function goToPage(event: Event) {
  return navigateTo((event.target as HTMLSelectElement).value)
}
</script>

<style scoped>


header {
  display:block;
  position: fixed;
  background: #f5f5f5;
  z-index:1000;
  text-align: center;
}

#title {
  font-weight: bold;
  font-size: 24px;
  margin-right: 20px;
}

#title a {
  text-decoration: none;
  color: #333;
}

#title a:hover {
  text-decoration: underline;
  color: blue;
}

</style>

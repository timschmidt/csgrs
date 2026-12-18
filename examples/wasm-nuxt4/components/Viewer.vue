<template>
    <div>
        <ClientOnly>
            <TresCanvas v-if="geometries.length" window-size clear-color="#EEE" :camera="view" @before-loop.once="frameScene">
                <TresAmbientLight :intensity="2" />
                <!-- Make Z-axis up -->
                <TresAxesHelper :args="[10]" />
                <TresGridHelper :args="[100, 10]" :rotation="[Math.PI / 2, 0, 0]"/>
                <TresDirectionalLight :position="[1000, 500, 1000]" :intensity="5" />
                <TresDirectionalLight :position="[-1000, -500, 1000]" :intensity="5" />

                <template v-for="(geometry, index) in geometries" :key="index">
                    <TresMesh :geometry="geometry">
                        <TresMeshStandardMaterial color="#1565C0" :metalness="0.5"
                            :roughness="0.5" :side="DoubleSide" />
                    </TresMesh>
                    <TresMesh :geometry="geometry" :visible="showWireframe">
                        <TresMeshBasicMaterial wireframe color="#FFFFFF" :depth-test="false" />
                    </TresMesh>
                </template>
            </TresCanvas>
            <div id="debug-controls">
                <label><input type="checkbox" v-model="showWireframe">Show Wireframe</label>
                <span class="metric" v-for="(value, key) in metrics" :key="key">
                    {{ key }}: {{ Math.round(value) }} ms
                </span>
            </div>
        </ClientOnly>
    </div>
</template>

<script setup lang="ts">
import { TresCanvas, type TresContext } from '@tresjs/core'
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js'
import { Box3, PerspectiveCamera, Sphere, BufferAttribute, BufferGeometry, DoubleSide, Float32BufferAttribute } from 'three'
import type { CsgRsMeshArrays } from '../types'

const showWireframe = ref(false)
const props = defineProps<{
  meshes?: CsgRsMeshArrays[]
  metrics?: Record<string, number>
}>()

// Only the display copy uses binary32. Share its index and attributes between
// the two passes and release GPU buffers on the next frame or route change.
const geometries = shallowRef<BufferGeometry[]>([])
watch(() => props.meshes, (meshes, _, onCleanup) => {
  const next = (meshes ?? []).map(mesh => {
    const geometry = new BufferGeometry()
    geometry.setAttribute('position', new Float32BufferAttribute(mesh.positions, 3))
    geometry.setAttribute('normal', new Float32BufferAttribute(mesh.normals, 3))
    geometry.setIndex(new BufferAttribute(mesh.indices, 1))
    return geometry
  })
  geometries.value = next
  onCleanup(() => next.forEach(geometry => geometry.dispose()))
}, { immediate: true })

// Fit the first frame in both dimensions. Later animation frames must
// leave the camera under the user's control.
const view = new PerspectiveCamera(50, window.innerWidth / window.innerHeight, 0.1, 10000)
view.up.set(0, 0, 1)
let controls: OrbitControls | undefined
function frameScene({ renderer }: TresContext) {
  const bounds = new Box3()
  for (const geometry of geometries.value) {
    geometry.computeBoundingBox()
    if (geometry.boundingBox) bounds.union(geometry.boundingBox)
  }
  const { center, radius } = bounds.getBoundingSphere(new Sphere())
  const halfAngle = view.fov * Math.PI / 360
  const limit = Math.atan(Math.tan(halfAngle) * Math.min(1, view.aspect))
  const distance = 1.15 * radius / Math.sin(limit)
  view.position.set(0.3, -1, 1).setLength(distance).add(center)
  controls = new OrbitControls(view, renderer.instance.domElement)
  controls.target.copy(center)
  controls.update()
}
onBeforeUnmount(() => controls?.dispose())
</script>

<style scoped>

h1 {
    color: #333;
}

#debug-controls
{
    font-family: Arial, sans-serif;
    position: absolute;
    bottom: 10px;
    left: 10px;
    background: rgba(0,0,0, 0.5);
    padding: 10px;
    border-radius: 5px;
    color: white;
    font-size: 0.8em;
}

#debug-controls input
{
    margin-right: 1em;
}

.metric {
    display: inline-block;
    margin-left: 1em;
    color: white;
    opacity:0.8;
}

</style>

import assert from 'node:assert/strict'
import test from 'node:test'
import { chromium } from 'playwright-core'

const base = process.env.DEMO_URL || 'http://localhost:3000'

// Exercise the built app, including its real bundler glue, WASM and WebGL renderer.
test('Nuxt viewer', async t => {
  const browser = await chromium.launch({
    executablePath: process.env.CHROMIUM || '/usr/bin/chromium',
    args: ['--enable-unsafe-swiftshader']
  })
  t.after(() => browser.close())

  for (const route of ['/', '/curve', '/bigger-boolean', '/primitives', '/array-boolean', '/animated-booleans']) {
    await t.test(route, async t => {
      const page = await browser.newPage({ viewport: { width: 640, height: 480 } })
      t.after(() => page.close())
      const errors = []
      page.on('pageerror', error => errors.push(error.message))
      page.on('console', message => {
        if (message.text().includes('Multiple instances of Three.js')) errors.push(message.text())
      })
      await page.addInitScript(() => {
        // An ordinary attribute named "index" silently falls back to drawArrays.
        window.draws = []
        window.lines = 0
        const gl = WebGL2RenderingContext.prototype
        const draw = gl.drawElements
        gl.drawElements = function (mode, count, type, offset) {
          if (mode === this.LINES && count > 0) window.lines++
          if (mode === this.TRIANGLES && count > 0 && window.draws.length < 6) {
            // The pinned mesh exporter emits one vertex per triangle corner.
            // The sketch exporter's overlapping index triples lose most of the disk.
            const indices = new Uint32Array(count)
            this.getBufferSubData(this.ELEMENT_ARRAY_BUFFER, offset, indices)
            window.draws.push({ count, complete: indices.every((index, i) => index === i) })
          }
          return draw.call(this, mode, count, type, offset)
        }
        // Follow callbacks by identity across client-side route changes.
        window.frameCounts = new Map()
        const request = window.requestAnimationFrame
        window.requestAnimationFrame = callback => request(time => {
          window.frameCounts.set(callback, (window.frameCounts.get(callback) || 0) + 1)
          callback(time)
        })
      })
      await page.goto(new URL(route, base).href)
      const metric = page.locator('.metric')
      await page.locator('.metric, h1').first().waitFor({ timeout: 15000 })
      assert.equal(await metric.count(), 1, await page.locator('body').innerText())
      assert.match(await metric.innerText(), /: \d+ ms$/)
      await page.waitForFunction(() => window.draws.length > 0, null, { timeout: 5000 })
      // This is a display check only. Look for shaded blue faces away from
      // the viewport boundary, excluding the gray grid and primary-color axes.
      const png = (await page.screenshot()).toString('base64')
      const frame = await page.evaluate(async data => {
        const image = new Image()
        image.src = 'data:image/png;base64,' + data
        await image.decode()
        const { width, height } = image
        const ctx = new OffscreenCanvas(width, height).getContext('2d')
        ctx.drawImage(image, 0, 0)
        const pixels = ctx.getImageData(0, 0, width, height).data
        let visible = false
        for (let i = 0; i < pixels.length; i += 4) {
          const r = pixels[i], g = pixels[i+1], b = pixels[i+2]
          if (b <= g + 10 || g <= r + 10) continue
          visible = true
          const x = i / 4 % width
          const y = Math.floor(i / 4 / width)
          if (x === 0 || y === 0 || x === width-1 || y === height-1) return 'clipped'
        }
        return visible ? 'in view' : 'missing'
      }, png)
      assert.equal(frame, 'in view')
      if (route === '/curve') {
        const draws = await page.evaluate(() => window.draws)
        assert.deepEqual(draws.map(d => d.count).sort((a, b) => a - b), [6, 6, 36, 36, 90, 756])
        assert.ok(draws.every(d => d.complete), JSON.stringify(draws))
      }
      if (route === '/') {
        // Reset the counter so helper lines drawn at startup cannot satisfy the check.
        await page.evaluate(() => { window.lines = 0 })
        await page.getByRole('checkbox').check()
        await page.waitForFunction(() => window.lines > 0, null, { timeout: 5000 })
      }
      if (route === '/animated-booleans') {
        await page.waitForFunction(() => window.draws.length >= 5, null, { timeout: 5000 })
        await page.evaluate(() => { window.old = [...window.frameCounts.keys()] })
        await page.locator('select').selectOption({ label: 'Hello Boolean' })
        await page.waitForURL(new URL('/', base).href, { timeout: 5000 })
        await metric.filter({ hasText: /^generation: / }).waitFor({ timeout: 5000 })
        // Let outstanding callbacks settle, then detect any surviving loop.
        const counts = await page.evaluate(async () => {
          const next = () => new Promise(resolve => requestAnimationFrame(resolve))
          const snapshot = () => window.old.map(cb => window.frameCounts.get(cb))
          await next()
          const before = snapshot()
          await next()
          await next()
          return [before, snapshot()]
        })
        assert.deepEqual(counts[0], counts[1])
      }
      assert.deepEqual(errors, [])
    })
  }
})

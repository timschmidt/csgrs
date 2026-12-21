// A loader replacement must never inherit another library's opaque handles.
import { CurveRegion, Real, TriangleMesh, loadCsgrs } from "../../bindings/js/csgrs";

/** Require a binding failure and keep unrelated loader errors visible. */
function rejects(action: () => unknown, message: string): void {
  try {
    action();
  } catch (error) {
    if (error instanceof Error && error.message.includes(message)) return;
    throw error;
  }
  throw new Error("expected " + message);
}

const replacement = {
  /** A rejected change must leave dispatch with the original loader. */
  call<T>(): T { throw new Error("wrong loader"); },
};

let calls = 0;
const original = {
  /** Give the wrapper opaque tokens and count even erroneous dispatches. */
  call<T>(): T {
    calls++;
    return {} as T;
  },
};
loadCsgrs(original);
const width = Real.one();
Object.freeze(width); // readonly wrapper properties must not prevent disposal
loadCsgrs(original);
rejects(() => loadCsgrs(replacement), "loader");
const region = CurveRegion.square("real", width);
width.free();
rejects(() => loadCsgrs(replacement), "loader");
const height = Real.one();
const mesh = region.extrude(height);
height.free();
region.free();
rejects(() => loadCsgrs(replacement), "loader");
const alias = Object.create(mesh) as typeof mesh;
mesh.free();
const before = calls;
alias.free();
rejects(() => alias.handle, "released");
for (const owner of [width, region, mesh]) {
  owner.free();
  rejects(() => owner.handle, "released");
}
rejects(() => width.clone(), "released");
rejects(() => region.boundingBox(), "released");
rejects(() => mesh.inverse(), "released");
if (calls !== before) throw new Error("released handle dispatched");

loadCsgrs(replacement);
rejects(() => Real.one(), "wrong loader");
let disposing = false;
const nested = {
  /** Challenge loader selection inside construction and a throwing destructor. */
  call<T>(name: string): T {
    rejects(() => loadCsgrs(replacement), "loader");
    if (name === "csgrs_triangle_mesh_free") {
      if (disposing) throw new Error("duplicate native release");
      disposing = true;
      cube.free();
      throw new Error("release failed");
    }
    return {} as T;
  },
};
loadCsgrs(nested);
const cube = TriangleMesh.cube("f64", 1);
rejects(() => cube.free(), "release failed");
cube.free();
rejects(() => cube.handle, "released");
loadCsgrs(original);
const adopted = TriangleMesh.fromNativeHandle("real", {});
rejects(() => loadCsgrs(replacement), "loader");
adopted.free();
loadCsgrs(replacement);

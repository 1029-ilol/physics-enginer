# physics-enginer
thats not copyright not licensed and free


- `./build.sh` builds `web/physics.wasm`; `./start.command` serves the demo on http://localhost:8098.
- Tests: `cargo test --release`. Benchmark: `cargo test --release bench -- --ignored --nocapture`.
- `src/shape.rs` shapes and contact points, `src/world.rs` solver, `src/lib.rs` WASM exports, `web/engine.js` JavaScript API, `web/demo.js` scenes.

```js
import {World} from './engine.js';
const w = await World.load('physics.wasm');
w.box({x:0, y:-1, w:50, h:2, type:'static'});
const b = w.circle({x:0, y:8, r:.5, bounce:.6});
w.step(1/60);                       // 4 sub-steps by default
const [x, y] = w.view().subarray(b*8); // 8 numbers per body
```

Shapes: circle, capsule, convex polygon (up to 8 points, rounded corners optional). Joints: distance/spring, rope, hinge, weld, wheel, drag; with springs, limits, motors and a break force.
Limits: 2D only; one shape per body; swept collision against moving bodies only with `bullet: true`; best with sizes of 0.1 to 10 m.

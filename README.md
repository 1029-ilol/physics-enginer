# physics-enginer

A small 2D physics engine in Rust. It compiles to WebAssembly for the browser, also works as a plain Rust library, and has no dependencies.

- Circles, capsules and convex polygons, with friction and bounce.
- Springs, ropes, hinges, welds, wheels and motors. Joints can break.
- Fast bodies do not pass through thin walls when they are marked as `bullet`.
- The same input gives the same result on every run (tested by running a scene twice).

No copyright: public domain ([Unlicense](LICENSE)). Use it for anything.

## Use it in Rust

```toml
[dependencies]
guc_physics = { git = "https://github.com/1029-ilol/physics-enginer" }
```

```rust
use guc_physics::{math::v2, shape::Shape, world::{Kind, World}};

let mut world = World::new(v2(0.0, -10.0));
let floor = Shape::hull(&[v2(-50.0, -1.0), v2(50.0, -1.0), v2(50.0, 0.0), v2(-50.0, 0.0)], 0.0).unwrap();
world.add(Kind::Static, floor, v2(0.0, 0.0), 0.0, 1.0, 0.6, 0.0);
let ball = world.add(Kind::Dynamic, Shape::circle(0.5), v2(0.0, 8.0), 0.0, 1.0, 0.6, 0.6).unwrap();
for _ in 0..60 { world.step(1.0 / 60.0, 4); }
println!("{}", world.bodies[ball].x.y);
```

The full program is in [examples/ball.rs](examples/ball.rs): `cargo run --release --example ball`.

## Use it in the browser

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

## Help

Questions, bugs and ideas are welcome as [issues](https://github.com/1029-ilol/physics-enginer/issues). How to send a change: [CONTRIBUTING.md](CONTRIBUTING.md).

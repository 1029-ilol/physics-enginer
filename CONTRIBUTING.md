# How to help

1. For a bug, open an issue with a small scene that shows it: the bodies, their positions, and what you expected.
2. For a change, fork the repository, make a branch and open a pull request.
3. Run `cargo test --release` first. A change in behaviour needs a test in `tests/physics.rs` that fails without it.
4. If you changed `src/`, run `./build.sh` and commit `web/physics.wasm` too.

Stability tests should also run with `allow_sleep = false`: a sleeping body hides a shaking one.

By sending a change you agree that it is public domain, like the rest of the project ([Unlicense](LICENSE)).

#!/bin/sh
# Builds the engine to web/physics.wasm.
set -e
cd "$(dirname "$0")"; export PATH="$HOME/.cargo/bin:$PATH"
cargo build --release --target wasm32-unknown-unknown
cp target/wasm32-unknown-unknown/release/guc_physics.wasm web/physics.wasm
ls -l web/physics.wasm

// wasm: builds the Rust viewer to WebAssembly in viewer/pkg. Tools come from
// mise.toml (`mise exec -- npm run wasm`).
import { execFileSync } from "node:child_process";

const run = (cmd, ...args) => execFileSync(cmd, args, { stdio: "inherit" });
// No rlib: its metadata alone takes ~300 MB (viewer/Cargo.toml).
run("cargo", "rustc", "--lib", "--crate-type", "cdylib", "--locked", "--release", "--target", "wasm32-unknown-unknown", "--manifest-path", "viewer/Cargo.toml");
// Without --omit-default-module-path Vite would emit the module twice.
run("wasm-bindgen", "--target", "web", "--omit-default-module-path", "--out-dir", "viewer/pkg", "viewer/target/wasm32-unknown-unknown/release/fsd_viewer.wasm");
run("wasm-opt", "-Os", "--all-features", "viewer/pkg/fsd_viewer_bg.wasm", "-o", "viewer/pkg/fsd_viewer_bg.wasm");

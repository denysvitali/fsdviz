//! wgpu only tests a shader on the backend it runs on, and the browser reports
//! a broken one as a panic at startup. Chrome's own compiler has the last word
//! (scripts/check-shaders.mjs), as it rejects more than Naga.
use super::*;
use wgpu::naga::{front::wgsl, valid, ShaderStage};

/// Every module as the browser and the AP pane compile it.
fn all() -> impl Iterator<Item = (String, String)> {
    let layers = Wgsl::ALL.iter().flat_map(|&layer| [false, true].map(|recorded| Source::Layer { layer, recorded }));
    std::iter::once(Source::Model).chain(layers).chain(Plain::ALL.iter().map(|&p| Source::Plain(p)))
        .flat_map(|source| [true, false].map(|browser| (format!("{source:?}, {}", if browser { "browser" } else { "AP pane" }), source.wgsl(browser))))
}

/// The files, for rules about the code itself.
fn files() -> impl Iterator<Item = (String, String)> {
    let dir = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("src/render/shaders");
    std::fs::read_dir(dir).unwrap().map(|f| f.unwrap().path()).map(|path| {
        let code = std::fs::read_to_string(&path).unwrap();
        let code = code.lines().map(|l| l.split("//").next().unwrap()).collect::<Vec<_>>().join("\n");
        (path.file_name().unwrap().to_string_lossy().into_owned(), code)
    })
}

#[test]
fn every_module_validates() {
    let mut broken = Vec::new();
    for (label, src) in all() {
        let checked = wgsl::parse_str(&src).map_err(|e| e.emit_to_string(&src)).and_then(|m| {
            // The pipeline descriptors refer to these by name, so a
            // missing shared entry still leaves a valid WGSL module.
            for (name, stage) in [("vs_sky", ShaderStage::Vertex), ("fs_shadow", ShaderStage::Fragment)] {
                if !label.starts_with("Plain") && !m.entry_points.iter().any(|p| p.name == name && p.stage == stage) {
                    return Err(format!("missing shared entry point {name}"));
                }
            }
            valid::Validator::new(valid::ValidationFlags::all(), valid::Capabilities::empty()).validate(&m).map_err(|e| e.emit_to_string(&src))
        });
        if let Err(e) = checked {
            broken.push(format!("{label}: {e}"));
        }
    }
    assert!(broken.is_empty(), "{}", broken.join("\n"));
    // For check-shaders.mjs, which compiles them in Chrome.
    if let Some(dir) = std::env::var_os("FSDVIZ_SHADERS") {
        for (label, src) in all() { std::fs::write(std::path::Path::new(&dir).join(format!("{label}.wgsl")), src).unwrap(); }
    }
}

/// Splits `code` at the operators in `at` outside parentheses.
fn split<'a>(code: &'a str, at: &'a [char]) -> impl Iterator<Item = &'a str> {
    let mut depth = 0;
    code.split(move |c| {
        depth += i32::from(c == '(') - i32::from(c == ')');
        depth == 0 && at.contains(&c)
    }).map(str::trim)
}

/// Whether an expression can't be negative, judged by its own text alone:
/// sums, products and ratios of literals and of what is held at zero.
fn held_at_zero(code: &str) -> bool {
    split(code, &['+', '*', '/']).all(|part| {
        part.parse::<f32>().is_ok_and(|v| v >= 0.)
            || part.strip_suffix(')').and_then(|p| p.split_once('(')).is_some_and(|(call, args)| match call {
                "saturate" | "abs" | "smoothstep" | "fract" => split(args, &[]).count() == 1 && split(part, &['-']).count() == 1,
                "max" => split(args, &[',']).any(held_at_zero),
                "" | "vec3f" => held_at_zero(args),
                _ => false,
            })
    })
}

/// What the call at the start of `code` (just past its parenthesis) gets first.
fn first_argument(code: &str) -> &str {
    let mut depth = 1;
    let end = code.find(|c| {
        depth += i32::from(c == '(') - i32::from(c == ')');
        depth == 0 || depth == 1 && c == ','
    });
    &code[..end.unwrap()]
}

/// A cosine rounds past 1 and multisampling asks for a place past an edge. A
/// power of a negative number is NaN: one such pixel, and the bloom spreads it.
#[test]
fn powers_have_a_base_held_at_zero() {
    for ok in ["saturate(1. - s.y)", "(max(c, vec3f(0.0)) + 0.055) / 1.055", "44.0 / max(look.z, 5.0)", "max(dot(n, middle), 0.0)"] {
        assert!(held_at_zero(ok), "{ok}");
    }
    for bad in ["facing", "1. - v", "1.0 - max(dot(h, v), 0.0)", "max(a, b)", "max(seed, 0.) - 0.9", "saturate(a) - saturate(b)"] {
        assert!(!held_at_zero(bad), "{bad}");
    }
    let bad: Vec<_> = files().flat_map(|(file, code)| {
        let bases: Vec<_> = code.match_indices("pow(").filter(|(i, _)| !code[..*i].ends_with(|c: char| c.is_alphanumeric() || c == '_'))
            .map(|(i, _)| first_argument(&code[i + 4..]).to_owned()).collect();
        bases.into_iter().filter(|b| !held_at_zero(b)).map(move |b| format!("{file}: pow({b}, …)"))
    }).collect();
    assert!(bad.is_empty(), "Hold the base at zero with max or saturate:\n{}", bad.join("\n"));
}

/// The road's slope comes in with `project` (scene.wgsl). Whatever skips it
/// floats over the hills. A direction has no place, so no slope.
#[test]
fn places_reach_the_screen_through_project() {
    let mut direct = Vec::new();
    for (file, code) in files() {
        for line in code.lines().filter(|l| l.contains("frame.view_proj *")) {
            let home = file == "scene.wgsl" && line.contains("vec4f(at, 1.)");
            if !home && !line.contains(", 0.)") { direct.push(format!("{file}: {}", line.trim())); }
        }
    }
    assert!(direct.is_empty(), "Use project:\n{}", direct.join("\n"));
}

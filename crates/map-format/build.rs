fn main() {
    let root = "../../proto";
    let files = protox::compile([format!("{root}/fsdviz/map/v1/map.proto")], [root]).expect("map.proto");
    // Editing a compiler-only schema should not rebuild the viewer.
    for file in &files.file {
        println!("cargo:rerun-if-changed={root}/{}", file.name());
    }
    prost_build::Config::new().btree_map(["."]).type_attribute(".fsdviz.map.v1.Object", "#[derive(PartialOrd, Ord)]").compile_fds(files).expect("map.proto");
}

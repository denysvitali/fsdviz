fn main() {
    let root = "../../proto";
    println!("cargo:rerun-if-changed={root}");
    let files = protox::compile([format!("{root}/fsdviz/map/v1/map.proto")], [root]).expect("map.proto");
    prost_build::Config::new().btree_map(["."]).type_attribute(".fsdviz.map.v1.Object", "#[derive(PartialOrd, Ord)]").compile_fds(files).expect("map.proto");
}

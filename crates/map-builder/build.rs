fn main() {
    let schema = "../../proto/fsdviz/map/v1/landmarks.proto";
    println!("cargo:rerun-if-changed={schema}");
    println!("cargo:rerun-if-changed=../../proto/fsdviz/map/v1/map.proto");
    let files = protox::compile([schema], ["../../proto"]).unwrap();
    let path = std::path::PathBuf::from(std::env::var_os("OUT_DIR").unwrap());
    std::fs::write(path.join("landmarks.bin"), prost::Message::encode_to_vec(&files)).unwrap();
    prost_build::Config::new().extern_path(".fsdviz.map.v1", "::map_format::proto").compile_fds(files).unwrap();
}

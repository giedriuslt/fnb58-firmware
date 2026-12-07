fn main() {
    let src = std::fs::read_to_string("../../firmware/src/main.rs").unwrap();
    let head = "const BUILD: &[u8] = b\"";
    let a = src.find(head).expect("BUILD") + head.len();
    let b = a + src[a..].find('"').unwrap();
    let out = std::env::var("OUT_DIR").unwrap();
    std::fs::write(format!("{out}/build_tag"), &src[a..b]).unwrap();
    println!("cargo:rerun-if-changed=../../firmware/src/main.rs");
}

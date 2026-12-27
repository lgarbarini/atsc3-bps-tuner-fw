fn main() {
    // The included firmware sources test this firmware feature, which the host
    // tool never enables.
    println!("cargo::rustc-check-cfg=cfg(feature, values(\"usb-cdc\"))");
}

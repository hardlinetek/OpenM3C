// Embeds the application icon into OpenM3C.exe so Explorer, the taskbar and
// shortcuts show it. The window/title-bar icon is set separately at runtime.
fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rerun-if-changed=assets/openm3c.ico");

    if std::env::var("CARGO_CFG_TARGET_OS").as_deref() == Ok("windows") {
        let mut res = winresource::WindowsResource::new();
        res.set_icon("assets/openm3c.ico");
        res.compile().expect("failed to embed application icon");
    }
}

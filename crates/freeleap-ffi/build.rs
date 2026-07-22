//! Regenerates `include/freeleap.h` from the crate's public API via cbindgen.
//!
//! The generated header is committed to the repository so C consumers (and
//! the CI smoke test) can use it without running the build script first. If
//! cbindgen fails for any reason the build keeps going with the committed
//! header and only emits a warning.

use std::path::PathBuf;

fn main() {
    println!("cargo:rerun-if-changed=src/lib.rs");
    println!("cargo:rerun-if-changed=cbindgen.toml");

    let crate_dir = match std::env::var("CARGO_MANIFEST_DIR") {
        Ok(dir) => PathBuf::from(dir),
        Err(e) => {
            println!("cargo:warning=CARGO_MANIFEST_DIR not set ({e}); skipping header generation");
            return;
        }
    };
    let header = crate_dir.join("include").join("freeleap.h");

    match cbindgen::generate(&crate_dir) {
        Ok(bindings) => {
            // write_to_file only touches the file when the contents changed.
            bindings.write_to_file(&header);
        }
        Err(e) => {
            println!(
                "cargo:warning=cbindgen failed ({e}); keeping committed {}",
                header.display()
            );
        }
    }
}

build:
	cargo build

dist:
	cargo build --release -p freeleap-cli --bin fleap

run:
	cargo run -p freeleap-viewer

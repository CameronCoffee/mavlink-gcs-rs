# Linux Rust build environment for the ground station.
# Keep in step with ../rust-toolchain.toml.
FROM rust:1.100.1
RUN rustup component add clippy rustfmt
WORKDIR /src

# Linux Rust build environment for the ground station.
FROM rust:1
RUN rustup component add clippy rustfmt
WORKDIR /src

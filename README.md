# neuropawn

Rust driver for the NeuroPawn **Knight** and **Knight IMU** EEG boards over USB
serial (board ids 57, 66): 115 200 baud, `0xA0 … 0xC0` frames, 16-bit EXG samples scaled by
`4 / (2^15 - 1) / 12 / 79.57 * 1e6` µV, lead-off bytes, and (IMU) nine
little-endian `f32` accel/gyro/mag values. `config_board` sends a command and,
when not streaming, returns the board's answer.

```rust
use neuropawn::prelude::*;

fn main() -> neuropawn::Result<()> {
    let params = InputParams { serial_port: "/dev/ttyUSB0".into(), ..Default::default() };
    let mut board = Knight::new(KnightBoard::Knight, params);
    board.prepare_session()?;
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    std::thread::sleep(std::time::Duration::from_secs(1));
    let data = board.get_board_data(None, Preset::Default)?;
    board.release_session()?;
    Ok(())
}
```

The API is one `Board` trait: `prepare_session`, `start_stream`,
`get_board_data` / `get_current_board_data`, `insert_marker`, `stop_stream`,
`release_session`. Data comes back as one `Vec<f64>` per row of the board
descriptor (`descr`).

Streamers: pass `file://<path>:w`,
`streaming_board://<multicast ip>:<port>` or `plotjuggler_udp://<ip>:<port>` to
`start_stream`, or add and remove them with `add_streamer` / `delete_streamer`.

With the `rlsl-013` feature, `lsl://<name>:<group>` streams a preset to a Lab
Streaming Layer outlet (through [`rlsl`](https://crates.io/crates/rlsl), re-exported
as `neuropawn::rlsl`). `rlsl` is GPL-3.0, so a build with that feature is GPL-3.0.

MIT licensed.

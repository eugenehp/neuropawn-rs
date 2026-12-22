//! cargo run --example stream -- /dev/ttyUSB0 [knight|knight-imu]

use neuropawn::prelude::*;

fn main() -> neuropawn::Result<()> {
    let mut args = std::env::args().skip(1);
    let serial_port = args.next().unwrap_or_else(|| "/dev/ttyUSB0".into());
    let kind = match args.next().as_deref() {
        Some("knight-imu") => KnightBoard::KnightImu,
        _ => KnightBoard::Knight,
    };
    let mut board = Knight::new(
        kind,
        InputParams {
            serial_port,
            ..Default::default()
        },
    );
    board.prepare_session()?;
    board.start_stream(DEFAULT_BUFFER_SIZE, "")?;
    std::thread::sleep(std::time::Duration::from_secs(5));
    board.stop_stream()?;
    let d = board.descr(Preset::Default).expect("default preset");
    let data = board.get_board_data(None, Preset::Default)?;
    println!("{}: {} samples", d.name, data[d.timestamp_channel].len());
    for &ch in d.eeg_channels {
        println!("  channel {ch}: {:?}", &data[ch][..data[ch].len().min(5)]);
    }
    board.release_session()
}

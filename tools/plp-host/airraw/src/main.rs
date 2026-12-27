// airraw <out> <seconds> <freq_hz> <gain>: raw real u16 samples, buffered in RAM, written at the end.
use rs_spy::Airspy;
use std::time::Instant;
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let a: Vec<String> = std::env::args().collect();
    let (secs, f, g): (f64, u32, u8) = (a[2].parse()?, a[3].parse()?, a[4].parse()?);
    let dev = Airspy::open_first()?;
    let r = dev.supported_sample_rates()?[0];
    dev.set_packing(true)?; // 12-bit: 8 samples in 3 LE u32
    dev.set_freq(f)?;
    dev.set_sample_rate(0)?;
    dev.set_sensitivity_gain(g)?;
    let want = (secs * r as f64 * 3.0) as usize;
    let mut buf = vec![1u8; want + (1 << 22)]; // touched, so no page faults later
    dev.start_rx()?;
    let rd = dev.into_async_reader(16, a.get(5).map_or(245_760, |s| s.parse().unwrap()))?;
    let c = rd.control_handle();
    let (mut n, mut max_gap) = (0usize, 0f64);
    let mut t0 = None;
    let mut last = Instant::now();
    while n < want {
        match rd.recv() {
            Some(Ok(b)) => {
                let now = Instant::now();
                if t0.is_none() { t0 = Some((now, b.len())); } else { max_gap = max_gap.max((now - last).as_secs_f64()); }
                last = now;
                buf[n..n + b.len()].copy_from_slice(&b);
                n += b.len();
            }
            Some(Err(e)) => { eprintln!("stream error {e}"); break; }
            None => break,
        }
    }
    c.stop();
    let (t, first) = t0.ok_or("no data")?;
    let el = (last - t).as_secs_f64();
    while rd.recv().is_some() {}
    println!("iq_rate {r} bytes {n} in {el:.3}s = {:.4} of nominal; max gap {:.1} ms", (n - first) as f64 / el / (r as f64 * 3.0), max_gap * 1e3);
    std::fs::write(&a[1], &buf[..n])?;
    Ok(())
}

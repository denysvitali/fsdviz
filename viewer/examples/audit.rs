// Private worker for scripts/audit.mjs. Keep coordinates off the terminal.
fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut args = std::env::args().skip(1);
    let file = std::fs::File::open(args.next().ok_or("Missing recording")?)?;
    let count = args.next().ok_or("Missing sample count")?.parse()?;
    let seed = args.next().ok_or("Missing seed")?;
    let report = fsd_viewer::ui::audit::measure(file, count, &seed)?;
    serde_json::to_writer(std::io::stdout().lock(), &report)?;
    Ok(())
}

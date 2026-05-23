mod headless;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if let Err(err) = headless::run_from_cli(&args) {
        eprintln!("{err}");
        eprintln!();
        std::process::exit(1);
    }
}

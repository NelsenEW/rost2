//! Debug helper: watch how the discovered graph evolves over time.
fn main() {
    let s = rost2_dds::Session::new(rost2_dds::session::domain_from_env()).unwrap();
    let start = std::time::Instant::now();
    let secs: f64 = std::env::args().nth(1).and_then(|a| a.parse().ok()).unwrap_or(6.0);
    while start.elapsed().as_secs_f64() < secs {
        let g = s.graph();
        let disc = g.endpoints.iter().filter(|e| e.dds_topic == "ros_discovery_info").count();
        println!(
            "{:5.2}s endpoints={} discovery_writers+readers={} nodes={:?}",
            start.elapsed().as_secs_f64(),
            g.endpoints.len(),
            disc,
            g.node_names(true)
        );
        std::thread::sleep(std::time::Duration::from_millis(250));
    }
}

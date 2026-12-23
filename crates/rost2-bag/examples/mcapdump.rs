//! Debug helper: dump the records of an MCAP file.
fn main() {
    let path = std::env::args().nth(1).expect("path");
    let data = std::fs::read(&path).unwrap();
    let summary = mcap::Summary::read(&data).unwrap();
    if let Some(s) = &summary {
        println!("stats: {:?}", s.stats);
        for (id, ch) in &s.channels {
            println!("channel {id}: topic={} enc={} meta={:?}", ch.topic, ch.message_encoding, ch.metadata);
            if let Some(sc) = &ch.schema {
                println!("  schema {}: name={} enc={} data:\n{}", sc.id, sc.name, sc.encoding, String::from_utf8_lossy(&sc.data));
            }
        }
        println!("chunk indexes: {}", s.chunk_indexes.len());
        for c in &s.chunk_indexes {
            println!("  chunk compression={:?} compressed={} uncompressed={}", c.compression, c.compressed_size, c.uncompressed_size);
        }
    }
    let mut header_printed = false;
    for rec in mcap::read::LinearReader::new(&data).unwrap() {
        let rec = rec.unwrap();
        match &rec {
            mcap::records::Record::Header(h) => println!("header: {h:?}"),
            mcap::records::Record::Metadata(m) => println!("metadata: {m:?}"),
            mcap::records::Record::Message { header, data } if !header_printed => {
                header_printed = true;
                println!("first message: {header:?} {} bytes {:02x?}", data.len(), &data[..data.len().min(16)]);
            }
            _ => {}
        }
    }
}

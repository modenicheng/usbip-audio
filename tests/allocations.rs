//! The streaming path allocates nothing once its buffers are warm: a counting global allocator measures the
//! whole loopback, over TCP, as Windows drives it.

use std::alloc::{GlobalAlloc, Layout, System};
use std::io::{Read, Write};
use std::net::TcpStream;
use std::sync::atomic::{AtomicU64, AtomicUsize, Ordering};
use std::sync::Arc;
use std::time::Duration;
use usbip_audio::uac2::{Uac2Config, Uac2Device, Uac2Streams};
use usbip_audio::{MonotonicClock, Server};

struct Counting;

static ALLOCATIONS: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.alloc(layout) }
    }

    unsafe fn dealloc(&self, pointer: *mut u8, layout: Layout) {
        unsafe { System.dealloc(pointer, layout) }
    }

    unsafe fn realloc(&self, pointer: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCATIONS.fetch_add(1, Ordering::Relaxed);
        unsafe { System.realloc(pointer, layout, size) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// Records nothing: allocating here would defeat the measurement.
#[derive(Default)]
struct Sink {
    played: AtomicU64,
    captured: AtomicU64,
}

impl Uac2Streams for Sink {
    fn playback(&self, _frame: u64, samples: &[i32]) {
        self.played.fetch_add(samples.len() as u64, Ordering::Relaxed);
    }

    fn capture(&self, _frame: u64, samples: &mut [i32]) {
        self.captured.fetch_add(samples.len() as u64, Ordering::Relaxed);
        samples.fill(0);
    }
}

fn be32(bytes: &[u8]) -> u32 {
    u32::from_be_bytes(bytes[..4].try_into().unwrap())
}

fn put_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_be_bytes());
}

#[allow(clippy::too_many_arguments)]
fn submit(
    out: &mut Vec<u8>,
    seq: u32,
    direction: u32,
    endpoint: u32,
    length: u32,
    packets: u32,
    payload: &[u8],
    iso: &[(u32, u32)],
) {
    out.clear();
    for value in [1u32, seq, 0x0001_0001, direction, endpoint, 0, length, 0, packets, 0] {
        put_u32(out, value);
    }
    out.extend_from_slice(&[0; 8]);
    out.extend_from_slice(payload);
    for &(offset, len) in iso {
        for value in [offset, len, 0, 0] {
            put_u32(out, value);
        }
    }
}

/// Reads one `RET_SUBMIT` reply, header and all, into `reply`: only an IN reply carries data (`actual` bytes
/// of it), as the client moves each packet to its offset.
fn read_reply(stream: &mut TcpStream, reply: &mut [u8], inbound: bool) {
    stream.read_exact(&mut reply[..48]).unwrap();
    let actual = be32(&reply[24..28]) as usize;
    let packets = be32(&reply[32..36]) as usize;
    let data = if inbound { actual } else { 0 };
    stream.read_exact(&mut reply[48..48 + data + 16 * packets]).unwrap();
}

#[test]
fn streaming_over_usbip_allocates_nothing() {
    let config = Uac2Config {
        vendor_id: 0x1209,
        product_id: 0x0001,
        bcd_device: 0x0100,
        manufacturer: "Test".into(),
        product: "Test device".into(),
        serial: "0001".into(),
        sample_rate: 48000,
        playback_channels: 2,
        capture_channels: 2,
        playback_name: None,
        capture_name: None,
        capture_connector: false,
    };
    let device = Uac2Device::new(config, Arc::new(Sink::default())).unwrap();
    let server = Server::start(0, Arc::new(MonotonicClock::new())).unwrap();
    server.add("1-1", Arc::new(device));

    // everything below is sized here, so the measured rounds only reuse it
    let mut frame = Vec::with_capacity(8192);
    let mut reply = vec![0u8; 64 * 1024];
    let mut stream = TcpStream::connect(("127.0.0.1", server.port())).unwrap();
    stream.set_read_timeout(Some(Duration::from_secs(5))).unwrap();
    stream.set_nodelay(true).unwrap();
    frame.extend_from_slice(&[0x01, 0x11, 0x80, 0x03, 0, 0, 0, 0]);
    stream.write_all(&frame).unwrap();
    let mut busid = [0; 32];
    busid[..3].copy_from_slice(b"1-1");
    stream.write_all(&busid).unwrap();
    stream.read_exact(&mut reply[..8 + 312]).unwrap();

    let payload = [0u8; 8 * 48];
    let iso: Vec<(u32, u32)> = (0..8).map(|i| (i * 48, 48)).collect();
    let mut seq = 0u32;
    let round = |stream: &mut TcpStream, frame: &mut Vec<u8>, reply: &mut [u8], seq: &mut u32| {
        for &(direction, endpoint) in &[(0u32, 1u32), (1, 2)] {
            // only an OUT transfer carries the payload: an IN one only names its lengths
            let data = if direction == 0 { &payload[..] } else { &[][..] };
            for _ in 0..8 {
                *seq += 1;
                submit(frame, *seq, direction, endpoint, payload.len() as u32, 8, data, &iso);
                stream.write_all(frame).unwrap();
            }
            for _ in 0..8 {
                read_reply(stream, reply, direction == 1);
            }
        }
    };
    // warm up every buffer: the first transfers grow them
    round(&mut stream, &mut frame, &mut reply, &mut seq);
    round(&mut stream, &mut frame, &mut reply, &mut seq);

    for pass in 0..3 {
        let before = ALLOCATIONS.load(Ordering::Relaxed);
        round(&mut stream, &mut frame, &mut reply, &mut seq);
        let allocated = ALLOCATIONS.load(Ordering::Relaxed) - before;
        assert_eq!(allocated, 0, "round {pass}: 16 isochronous transfers allocated {allocated} times");
    }
}

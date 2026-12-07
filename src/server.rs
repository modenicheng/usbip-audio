//! A loopback-only USB/IP server. The framing follows
//! <https://www.kernel.org/doc/html/latest/usb/usbip_protocol.html>.

use crate::clock::Clock;
use crate::device::{IsoBuffers, IsoTiming, Notifier, Setup, UsbDevice, EPIPE};
use crate::scheduling::{AudioThread, TimerResolution};
use std::cmp::Reverse;
use std::collections::{BTreeMap, BinaryHeap, HashMap, VecDeque};
use std::io::{self, Read, Write};
use std::net::{Ipv4Addr, SocketAddrV4, TcpListener, TcpStream};
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, RwLock};
use std::thread;
use std::time::{Duration, Instant};

const VERSION: u16 = 0x0111;
const OP_REQ_DEVLIST: u16 = 0x8005;
const OP_REQ_IMPORT: u16 = 0x8003;
const CMD_SUBMIT: u32 = 1;
const CMD_UNLINK: u32 = 2;
const RET_SUBMIT: u32 = 3;
const RET_UNLINK: u32 = 4;
const ECONNRESET: i32 = -104;
const MAX_TRANSFER: usize = 4 * 1024 * 1024;
const MAX_ISO_PACKETS: usize = 1024;
/// An endpoint's transfers continue the previous one's timing, unless that ended longer ago than this (the
/// stream was stopped): then they restart from the present.
const RESYNC_NS: u64 = 20_000_000;
/// How long an interrupt transfer may wait for a notification it missed (none should be missed).
const INTERRUPT_POLL: Duration = Duration::from_millis(100);
static URB_ERRORS_LOGGED: AtomicU32 = AtomicU32::new(0);

struct Exported {
    device: Arc<dyn UsbDevice>,
    devnum: u32,
    active: Arc<AtomicBool>,
}

type Devices = Arc<RwLock<BTreeMap<String, Exported>>>;

/// Serves [`UsbDevice`]s on `127.0.0.1`, to be attached with `usbip.exe --tcp-port <port> attach ...`.
pub struct Server {
    devices: Devices,
    stop: Arc<AtomicBool>,
    listener: Option<thread::JoinHandle<()>>,
    port: u16,
    next_devnum: AtomicU32,
    /// One 1 ms timer-resolution request for this server's lifetime.
    _timer: TimerResolution,
    stats: Arc<Stats>,
}

impl Server {
    /// Listens on `port` of the loopback interface, 0 for any free port (see [`Server::port`]).
    pub fn start(port: u16, clock: Arc<dyn Clock>) -> io::Result<Self> {
        let listener = TcpListener::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port))?;
        let port = listener.local_addr()?.port();
        let devices: Devices = Default::default();
        let stop = Arc::new(AtomicBool::new(false));
        // Scheduler wake granularity; released when this server drops, including
        // the early return below when the listener thread cannot start.
        let timer = TimerResolution::begin();
        let stats: Arc<Stats> = Default::default();
        let (worker_devices, worker_stop, worker_stats) = (devices.clone(), stop.clone(), stats.clone());
        let worker = thread::Builder::new().name("usbip-listener".into()).spawn(move || {
            while !worker_stop.load(Ordering::Acquire) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        if worker_stop.load(Ordering::Acquire) {
                            break;
                        }
                        let devices = worker_devices.clone();
                        let stop = worker_stop.clone();
                        let clock = clock.clone();
                        let stats = worker_stats.clone();
                        let _ = thread::Builder::new().name("usbip-client".into()).spawn(move || {
                            // The URB reader must wake and submit promptly too.
                            let _audio = AudioThread::enter();
                            if let Err(error) = serve_client(stream, &devices, &stop, &clock, &stats) {
                                if !matches!(
                                    error.kind(),
                                    io::ErrorKind::UnexpectedEof
                                        | io::ErrorKind::ConnectionReset
                                        | io::ErrorKind::ConnectionAborted
                                ) {
                                    eprintln!("USB/IP client ended: {error}");
                                }
                            }
                        });
                    }
                    Err(error) => {
                        eprintln!("USB/IP accept failed: {error}");
                        thread::sleep(Duration::from_millis(100));
                    }
                }
            }
        })?;
        Ok(Self { devices, stop, listener: Some(worker), port, next_devnum: AtomicU32::new(1), _timer: timer, stats })
    }

    pub fn port(&self) -> u16 {
        self.port
    }

    /// How punctually isochronous transfers completed, and how long replying took, since the server started.
    ///
    /// The counters cover every connection of the server's lifetime and only grow: compare two snapshots.
    pub fn stats(&self) -> StatsSnapshot {
        self.stats.snapshot()
    }

    /// A handle that samples [`Server::stats`] after the server, or the thread that owns it, is gone: for a
    /// control thread that polls the transport while the server runs.
    pub fn stats_handle(&self) -> StatsHandle {
        StatsHandle(self.stats.clone())
    }

    /// Exports `device` as `busid` (at most 31 bytes, e.g. `1-1`), replacing (and unplugging) a device
    /// exported as `busid` before.
    pub fn add(&self, busid: &str, device: Arc<dyn UsbDevice>) {
        assert!(busid.len() < 32, "USB/IP bus ids are at most 31 bytes");
        let devnum = self.next_devnum.fetch_add(1, Ordering::Relaxed);
        let exported = Exported { device, devnum, active: Arc::new(AtomicBool::new(true)) };
        if let Some(previous) = self.devices.write().unwrap().insert(busid.to_owned(), exported) {
            previous.active.store(false, Ordering::Release);
        }
    }

    /// Stops exporting `busid`: its connection is closed, so Windows sees it unplugged.
    pub fn remove(&self, busid: &str) {
        if let Some(previous) = self.devices.write().unwrap().remove(busid) {
            previous.active.store(false, Ordering::Release);
        }
    }
}

impl Drop for Server {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Release);
        // wake up the blocking accept
        let _ = TcpStream::connect((Ipv4Addr::LOCALHOST, self.port));
        if let Some(worker) = self.listener.take() {
            let _ = worker.join();
        }
        for exported in self.devices.write().unwrap().values() {
            exported.active.store(false, Ordering::Release);
        }
    }
}

fn put_u16(out: &mut Vec<u8>, value: u16) {
    out.extend_from_slice(&value.to_be_bytes());
}

fn put_u32(out: &mut Vec<u8>, value: u32) {
    out.extend_from_slice(&value.to_be_bytes());
}

fn be32(bytes: &[u8]) -> u32 {
    u32::from_be_bytes(bytes[..4].try_into().unwrap())
}

fn fixed(out: &mut Vec<u8>, text: &str, width: usize) {
    let bytes = text.as_bytes();
    let used = bytes.len().min(width - 1);
    out.extend_from_slice(&bytes[..used]);
    out.resize(out.len() + width - used, 0);
}

/// The interface (class, subclass, protocol) of each interface's first alternate setting.
fn interfaces(configuration: &[u8]) -> Vec<[u8; 3]> {
    let mut found = vec![];
    let mut at = 0;
    while at + 1 < configuration.len() && configuration[at] >= 2 {
        let descriptor = &configuration[at..(at + configuration[at] as usize).min(configuration.len())];
        if descriptor.len() >= 9 && descriptor[1] == 4 && descriptor[3] == 0 {
            found.push([descriptor[5], descriptor[6], descriptor[7]]);
        }
        at += configuration[at] as usize;
    }
    found
}

/// `usbip_usb_device`, followed by `usbip_usb_interface`s for a device list.
fn device_info(busid: &str, exported: &Exported, with_interfaces: bool) -> Vec<u8> {
    let device = exported.device.device_descriptor();
    let configuration = exported.device.configuration_descriptor();
    let interfaces = interfaces(&configuration);
    let mut out = Vec::with_capacity(312 + 4 * interfaces.len());
    fixed(&mut out, &format!("/virtual/usbip-audio/{busid}"), 256);
    fixed(&mut out, busid, 32);
    put_u32(&mut out, 1); // busnum
    put_u32(&mut out, exported.devnum);
    put_u32(&mut out, exported.device.speed().usbip_value());
    put_u16(&mut out, u16::from_le_bytes([device[8], device[9]]));
    put_u16(&mut out, u16::from_le_bytes([device[10], device[11]]));
    put_u16(&mut out, u16::from_le_bytes([device[12], device[13]]));
    out.extend_from_slice(&[device[4], device[5], device[6], configuration[5], device[17]]);
    out.push(interfaces.len() as u8);
    if with_interfaces {
        for interface in interfaces {
            out.extend_from_slice(&interface);
            out.push(0);
        }
    }
    out
}

fn op_reply_header(code: u16, status: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(12);
    put_u16(&mut out, VERSION);
    put_u16(&mut out, code);
    put_u32(&mut out, status);
    out
}

fn serve_client(
    mut stream: TcpStream,
    devices: &Devices,
    stop: &AtomicBool,
    clock: &Arc<dyn Clock>,
    stats: &Arc<Stats>,
) -> io::Result<()> {
    stream.set_nonblocking(false)?;
    stream.set_read_timeout(Some(Duration::from_millis(500)))?;
    stream.set_nodelay(true)?;
    let mut preamble = [0; 8];
    read_exact_active(&mut stream, &mut preamble, stop, None)?;
    if u16::from_be_bytes([preamble[0], preamble[1]]) != VERSION {
        return Err(io::Error::new(io::ErrorKind::InvalidData, "unsupported USB/IP version"));
    }
    match u16::from_be_bytes([preamble[2], preamble[3]]) {
        OP_REQ_DEVLIST => {
            let devices = devices.read().unwrap();
            let active: Vec<_> = devices.iter().filter(|(_, e)| e.active.load(Ordering::Acquire)).collect();
            let mut out = op_reply_header(0x0005, 0);
            put_u32(&mut out, active.len() as u32);
            for (busid, exported) in active {
                out.extend_from_slice(&device_info(busid, exported, true));
            }
            stream.write_all(&out)
        }
        OP_REQ_IMPORT => {
            let mut field = [0; 32];
            read_exact_active(&mut stream, &mut field, stop, None)?;
            let end = field.iter().position(|&byte| byte == 0).unwrap_or(32);
            let busid = std::str::from_utf8(&field[..end]).map_err(|_| io::ErrorKind::InvalidData)?;
            let found = devices
                .read()
                .unwrap()
                .get(busid)
                .filter(|e| e.active.load(Ordering::Acquire))
                .map(|e| (device_info(busid, e, false), e.device.clone(), e.active.clone()));
            match found {
                Some((info, device, active)) => {
                    let mut out = op_reply_header(0x0003, 0);
                    out.extend_from_slice(&info);
                    stream.write_all(&out)?;
                    serve_imported(stream, device, &active, stop, clock, stats)
                }
                None => stream.write_all(&op_reply_header(0x0003, 1)),
            }
        }
        _ => Err(io::Error::new(io::ErrorKind::InvalidData, "unknown USB/IP operation")),
    }
}

fn read_exact_active(
    stream: &mut TcpStream,
    bytes: &mut [u8],
    stop: &AtomicBool,
    active: Option<&AtomicBool>,
) -> io::Result<()> {
    let mut offset = 0;
    while offset < bytes.len() {
        if stop.load(Ordering::Acquire) || active.is_some_and(|a| !a.load(Ordering::Acquire)) {
            return Err(io::ErrorKind::ConnectionAborted.into());
        }
        match stream.read(&mut bytes[offset..]) {
            Ok(0) => return Err(io::ErrorKind::UnexpectedEof.into()),
            Ok(count) => offset += count,
            Err(error)
                if matches!(
                    error.kind(),
                    io::ErrorKind::WouldBlock | io::ErrorKind::TimedOut | io::ErrorKind::Interrupted
                ) => {}
            Err(error) => return Err(error),
        }
    }
    Ok(())
}

/// An isochronous transfer waiting for the end of the time it covers.
struct PendingUrb {
    address: u8,
    timing: IsoTiming,
    start_frame: u32,
    /// the submitted packet descriptors (offset, length, actual length, status)
    descriptors: Vec<[u8; 16]>,
    /// OUT: each packet's length
    out_lengths: Vec<usize>,
}

/// An interrupt IN transfer waiting for the device to have data.
struct InterruptUrb {
    seq: u32,
    address: u8,
    capacity: usize,
    notifier: Notifier,
}

/// How many completed transfers' buffers a connection keeps ready to reuse.
const SPARE_URBS: usize = 16;

struct Pending {
    due: BinaryHeap<Reverse<(u64, u32)>>,
    urbs: HashMap<u32, PendingUrb>,
    /// in the order they were submitted
    interrupts: VecDeque<InterruptUrb>,
    closed: bool,
    /// the descriptors and lengths of completed transfers, for the next ones to reuse: submitting and
    /// completing an isochronous transfer allocates only while this is empty
    spare_descriptors: Vec<Vec<[u8; 16]>>,
    spare_out_lengths: Vec<Vec<usize>>,
}

impl Default for Pending {
    fn default() -> Self {
        Self {
            due: BinaryHeap::new(),
            urbs: HashMap::new(),
            interrupts: VecDeque::new(),
            closed: false,
            spare_descriptors: (0..SPARE_URBS).map(|_| Vec::with_capacity(64)).collect(),
            spare_out_lengths: (0..SPARE_URBS).map(|_| Vec::with_capacity(64)).collect(),
        }
    }
}

impl Pending {
    /// Keeps a completed transfer's buffers for the next one to reuse.
    fn recycle(&mut self, descriptors: Vec<[u8; 16]>, out_lengths: Vec<usize>) {
        if self.spare_descriptors.len() < 2 * SPARE_URBS {
            self.spare_descriptors.push(descriptors);
        }
        if self.spare_out_lengths.len() < 2 * SPARE_URBS {
            self.spare_out_lengths.push(out_lengths);
        }
    }
}

/// How punctually isochronous transfers completed, and how long replying to Windows took.
///
/// The completion thread records these with relaxed atomics only, so observing the transport costs neither an
/// allocation nor a wait. [`Server::stats`] reads a snapshot; the counters accumulate over the server's
/// lifetime, across connections.
#[derive(Default)]
struct Stats {
    playback: StreamCounters,
    capture: StreamCounters,
    /// replies written to the connection
    writes: AtomicU64,
    /// replies whose write took longer than 1 ms: the client is not keeping up
    write_1ms: AtomicU64,
    max_write_ns: AtomicU64,
    /// most bytes queued for the writer at once
    max_outbox_bytes: AtomicU64,
}

/// The completion counters of one stream.
#[derive(Default)]
struct StreamCounters {
    transfers: AtomicU64,
    /// completed later than due, by any amount
    late: AtomicU64,
    late_250us: AtomicU64,
    late_1ms: AtomicU64,
    late_5ms: AtomicU64,
    max_late_ns: AtomicU64,
    /// most transfers queued (submitted, not yet completed) when one completed
    max_queued: AtomicU64,
}

impl StreamCounters {
    /// An isochronous transfer completed `late` nanoseconds after it was due, with `queued` transfers still
    /// waiting to complete.
    fn completed(&self, late: u64, queued: usize) {
        self.transfers.fetch_add(1, Ordering::Relaxed);
        if late > 0 {
            self.late.fetch_add(1, Ordering::Relaxed);
        }
        if late > 250_000 {
            self.late_250us.fetch_add(1, Ordering::Relaxed);
        }
        if late > 1_000_000 {
            self.late_1ms.fetch_add(1, Ordering::Relaxed);
        }
        if late > 5_000_000 {
            self.late_5ms.fetch_add(1, Ordering::Relaxed);
        }
        self.max_late_ns.fetch_max(late, Ordering::Relaxed);
        self.max_queued.fetch_max(queued as u64, Ordering::Relaxed);
    }

    fn snapshot(&self) -> StreamStats {
        StreamStats {
            transfers: self.transfers.load(Ordering::Relaxed),
            late: self.late.load(Ordering::Relaxed),
            late_250us: self.late_250us.load(Ordering::Relaxed),
            late_1ms: self.late_1ms.load(Ordering::Relaxed),
            late_5ms: self.late_5ms.load(Ordering::Relaxed),
            max_late_ns: self.max_late_ns.load(Ordering::Relaxed),
            max_queued: self.max_queued.load(Ordering::Relaxed),
        }
    }
}

impl Stats {
    /// An isochronous transfer on `address` completed `late` nanoseconds after it was due, with `queued`
    /// transfers still waiting to complete.
    fn completed(&self, address: u8, late: u64, queued: usize) {
        if address & 0x80 == 0 {
            self.playback.completed(late, queued);
        } else {
            self.capture.completed(late, queued);
        }
    }

    /// Writing a reply took `elapsed` on the writer thread.
    fn wrote(&self, elapsed: Duration) {
        let ns = elapsed.as_nanos() as u64;
        self.writes.fetch_add(1, Ordering::Relaxed);
        if ns > 1_000_000 {
            self.write_1ms.fetch_add(1, Ordering::Relaxed);
        }
        self.max_write_ns.fetch_max(ns, Ordering::Relaxed);
    }

    fn snapshot(&self) -> StatsSnapshot {
        StatsSnapshot {
            playback: self.playback.snapshot(),
            capture: self.capture.snapshot(),
            writes: self.writes.load(Ordering::Relaxed),
            write_1ms: self.write_1ms.load(Ordering::Relaxed),
            max_write_ns: self.max_write_ns.load(Ordering::Relaxed),
            max_outbox_bytes: self.max_outbox_bytes.load(Ordering::Relaxed),
        }
    }
}

/// Samples a running server's transport counters: see [`Server::stats_handle`]. Clones sample the same server.
#[derive(Clone, Default)]
pub struct StatsHandle(Arc<Stats>);

impl StatsHandle {
    /// See [`Server::stats`].
    pub fn snapshot(&self) -> StatsSnapshot {
        self.0.snapshot()
    }
}

/// A snapshot of one stream's transport counters. Each counter counts up from zero.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StreamStats {
    /// isochronous transfers completed
    pub transfers: u64,
    /// transfers completed later than due, by any amount
    pub late: u64,
    /// transfers completed more than 250 µs late
    pub late_250us: u64,
    /// transfers completed more than 1 ms late
    pub late_1ms: u64,
    /// transfers completed more than 5 ms late
    pub late_5ms: u64,
    /// the longest a transfer completed after it was due
    pub max_late_ns: u64,
    /// the most transfers queued at once when one completed
    pub max_queued: u64,
}

/// A snapshot of a [`Server`]'s transport counters: see [`Server::stats`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct StatsSnapshot {
    /// Windows' playback stream (the device's OUT endpoint)
    pub playback: StreamStats,
    /// Windows' capture stream (the device's IN endpoint)
    pub capture: StreamStats,
    /// replies written to Windows
    pub writes: u64,
    /// replies whose write took longer than 1 ms
    pub write_1ms: u64,
    /// the longest reply write took
    pub max_write_ns: u64,
    /// the most bytes queued for the writer at once: a client that stopped reading shows up here
    pub max_outbox_bytes: u64,
}

/// The most replies waiting for the writer, and the most bytes they may hold: a client that stopped reading
/// must not make the completion thread wait. Past either, the connection is closed instead.
const MAX_QUEUED_REPLIES: usize = 256;
const MAX_QUEUED_BYTES: usize = 256 * 1024;
/// Buffers the writer returns for the completion thread to fill, so sending allocates neither.
const MAX_SPARE_REPLIES: usize = 32;

/// Replies waiting for the writer thread, and the buffers it has written.
struct Outbox {
    queue: VecDeque<Vec<u8>>,
    bytes: usize,
    spare: Vec<Vec<u8>>,
    /// the connection is closing, or the client stopped reading: write what is queued, then stop
    stop: bool,
}

impl Default for Outbox {
    fn default() -> Self {
        Self {
            queue: VecDeque::new(),
            bytes: 0,
            // room for the usual replies (a few hundred bytes each) from the first transfer on
            spare: (0..MAX_SPARE_REPLIES).map(|_| Vec::with_capacity(1024)).collect(),
            stop: false,
        }
    }
}

impl Outbox {
    /// Queues a copy of `reply`, or fails when the queue is full: the client stopped reading, and the
    /// completion thread must not wait for it.
    fn push(&mut self, reply: &[u8]) -> Result<(), ()> {
        let length = reply.len();
        if self.queue.len() >= MAX_QUEUED_REPLIES || self.bytes + length > MAX_QUEUED_BYTES {
            return Err(());
        }
        self.bytes += length;
        let mut queued = self.spare.pop().unwrap_or_default();
        queued.clear();
        queued.extend_from_slice(reply);
        self.queue.push_back(queued);
        Ok(())
    }
}

struct Connection {
    stats: Arc<Stats>,
    outbox: Mutex<Outbox>,
    /// a reply was queued, or the outbox is stopping
    queued: Condvar,
    /// a clone of the socket, to wake the reader and the writer when another thread closes the connection
    shutdown: TcpStream,
    pending: Mutex<Pending>,
    /// isochronous transfers submitted or unlinked, or the connection closed
    changed: Condvar,
    /// interrupt transfers submitted, or the connection closed: isochronous transfers don't wake their thread
    interrupts_changed: Condvar,
}

impl Connection {
    /// Queues `reply` for the writer thread: this neither writes nor waits for the client, and costs one copy
    /// of the reply.
    fn send(&self, reply: &[u8]) -> io::Result<()> {
        let queued = {
            let mut outbox = self.outbox.lock().unwrap();
            if outbox.stop {
                return Err(io::ErrorKind::ConnectionAborted.into());
            }
            if outbox.push(reply).is_err() {
                drop(outbox);
                self.close();
                return Err(io::Error::new(io::ErrorKind::WouldBlock, "the USB/IP client stopped reading"));
            }
            outbox.bytes
        };
        self.stats.max_outbox_bytes.fetch_max(queued as u64, Ordering::Relaxed);
        self.queued.notify_one();
        Ok(())
    }

    /// Closes the connection: the reader and writer wake, and the completer stops.
    fn close(&self) {
        self.outbox.lock().unwrap().stop = true;
        self.queued.notify_all();
        let _ = self.shutdown.shutdown(std::net::Shutdown::Both);
    }

    /// Writes queued replies, in order, until the outbox is stopped and drained, handing each buffer back for
    /// the completion thread to reuse.
    fn write_replies(&self, stream: &mut TcpStream, stats: &Stats) {
        loop {
            let mut reply = {
                let mut outbox = self.outbox.lock().unwrap();
                loop {
                    if let Some(reply) = outbox.queue.pop_front() {
                        outbox.bytes -= reply.len();
                        break reply;
                    }
                    if outbox.stop {
                        return;
                    }
                    outbox = self.queued.wait(outbox).unwrap();
                }
            };
            let started = Instant::now();
            let written = stream.write_all(&reply);
            stats.wrote(started.elapsed());
            if written.is_err() {
                self.close();
                return;
            }
            let mut outbox = self.outbox.lock().unwrap();
            reply.clear();
            if outbox.spare.len() < MAX_SPARE_REPLIES {
                outbox.spare.push(reply);
            }
        }
    }
}

/// Appends a `RET_SUBMIT` reply header (48 bytes).
fn put_ret_submit(out: &mut Vec<u8>, seq: u32, status: i32, actual: usize, start_frame: u32, packets: u32) {
    for value in [RET_SUBMIT, seq, 0, 0, 0, status as u32, actual as u32, start_frame, packets, 0] {
        put_u32(out, value);
    }
    out.extend_from_slice(&[0; 8]);
}

fn ret_submit(seq: u32, status: i32, actual: usize, start_frame: u32, packets: u32) -> Vec<u8> {
    let mut out = Vec::with_capacity(48);
    put_ret_submit(&mut out, seq, status, actual, start_frame, packets);
    out
}

/// The timing of the next transfer of `packets` on an endpoint whose previous transfer ended at `next`.
pub(crate) fn schedule(next: &mut Option<u64>, now: u64, packets: u32, packet_ns: u64) -> IsoTiming {
    let start = match *next {
        Some(next) if next.saturating_add(RESYNC_NS) >= now => next,
        _ => now - now % packet_ns,
    };
    *next = Some(start + packets as u64 * packet_ns);
    IsoTiming { start_ns: start, packet_ns }
}

fn serve_imported(
    mut stream: TcpStream,
    device: Arc<dyn UsbDevice>,
    active: &AtomicBool,
    stop: &AtomicBool,
    clock: &Arc<dyn Clock>,
    stats: &Arc<Stats>,
) -> io::Result<()> {
    let connection = Arc::new(Connection {
        stats: stats.clone(),
        outbox: Default::default(),
        queued: Condvar::new(),
        shutdown: stream.try_clone()?,
        pending: Default::default(),
        changed: Condvar::new(),
        interrupts_changed: Condvar::new(),
    });
    let writer = {
        let mut writer = stream.try_clone()?;
        let (connection, stats) = (connection.clone(), stats.clone());
        thread::Builder::new().name("usbip-writer".into()).spawn(move || {
            connection.write_replies(&mut writer, &stats);
        })?
    };
    let completer = {
        let connection = connection.clone();
        let device = device.clone();
        let clock = clock.clone();
        let stats = stats.clone();
        thread::Builder::new().name("usbip-iso".into()).spawn(move || {
            // The completion thread is the one that must not wake late.
            let _audio = AudioThread::enter();
            complete_iso(&connection, &*device, &*clock, &stats)
        })?
    };
    let interrupter = {
        let (connection, device) = (connection.clone(), device.clone());
        thread::Builder::new()
            .name("usbip-interrupt".into())
            .spawn(move || complete_interrupts(&connection, &*device))?
    };
    let result = read_urbs(&mut stream, &connection, &*device, active, stop, &**clock);
    let notifiers: Vec<Notifier> = {
        let mut pending = connection.pending.lock().unwrap();
        pending.closed = true;
        pending.interrupts.iter().map(|urb| urb.notifier.clone()).collect()
    };
    connection.changed.notify_all();
    connection.interrupts_changed.notify_all();
    notifiers.iter().for_each(Notifier::notify);
    let _ = completer.join();
    let _ = interrupter.join();
    // The reader stopped: closing the connection wakes the writer out of a blocked write (dropping what it
    // had not written yet) and stops it, so the join below cannot hang.
    connection.close();
    let _ = writer.join();
    let _ = stream.shutdown(std::net::Shutdown::Both);
    result
}

fn read_urbs(
    stream: &mut TcpStream,
    connection: &Connection,
    device: &dyn UsbDevice,
    active: &AtomicBool,
    stop: &AtomicBool,
    clock: &dyn Clock,
) -> io::Result<()> {
    let mut next_due: HashMap<u8, Option<u64>> = HashMap::new();
    // reused by every transfer, so streaming allocates neither here nor on the completion thread
    let mut payload = Vec::new();
    let mut iso = Vec::new();
    let mut buffers = IsoBuffers::default();
    loop {
        let mut header = [0; 48];
        read_exact_active(stream, &mut header, stop, Some(active))?;
        let command = be32(&header[0..4]);
        let seq = be32(&header[4..8]);
        let direction = be32(&header[12..16]);
        let ep = be32(&header[16..20]);
        match command {
            CMD_SUBMIT => {
                let length = be32(&header[24..28]) as usize;
                let start_frame = be32(&header[28..32]);
                let packets = be32(&header[32..36]);
                let iso_packets = if packets == u32::MAX { 0 } else { packets as usize };
                if length > MAX_TRANSFER || iso_packets > MAX_ISO_PACKETS || direction > 1 || ep > 15 {
                    return Err(io::Error::new(io::ErrorKind::InvalidData, "oversized USB/IP transfer"));
                }
                payload.clear();
                payload.resize(if direction == 0 { length } else { 0 }, 0);
                read_exact_active(stream, &mut payload, stop, Some(active))?;
                iso.clear();
                iso.resize(iso_packets * 16, 0);
                read_exact_active(stream, &mut iso, stop, Some(active))?;
                let address = ep as u8 | ((direction as u8) << 7);

                if ep == 0 {
                    let setup = Setup::parse(header[40..48].try_into().unwrap());
                    let reply = match device.control(setup, &payload) {
                        Ok(mut data) => {
                            data.truncate(length);
                            let actual = if direction == 0 { payload.len() } else { data.len() };
                            let mut out = ret_submit(seq, 0, actual, 0, packets);
                            if direction == 1 {
                                out.extend_from_slice(&data);
                            }
                            out
                        }
                        Err(status) => {
                            log_failure(&format!("control {setup:x?} status {status}"));
                            ret_submit(seq, status, 0, 0, packets)
                        }
                    };
                    connection.send(&reply)?;
                    continue;
                }
                if let Some(notifier) = device.interrupt_endpoint(address).filter(|_| direction == 1) {
                    let urb = InterruptUrb { seq, address, capacity: length, notifier: notifier.clone() };
                    connection.pending.lock().unwrap().interrupts.push_back(urb);
                    connection.interrupts_changed.notify_all();
                    notifier.notify();
                    continue;
                }
                let Some(endpoint) = device.iso_endpoint(address).filter(|_| iso_packets > 0) else {
                    log_failure(&format!("transfer to endpoint {address:#04x}, {iso_packets} iso packets"));
                    let reply = ret_submit(seq, EPIPE, 0, start_frame, packets);
                    connection.send(&reply)?;
                    continue;
                };
                let timing =
                    schedule(next_due.entry(address).or_default(), clock.now_ns(), packets, endpoint.packet_ns);
                let descriptors = iso.as_chunks::<16>().0;
                if direction == 0 {
                    // typical transfers have a handful of packets: keep their slices on the stack
                    const INLINE_PACKETS: usize = 32;
                    if descriptors.len() <= INLINE_PACKETS {
                        let mut slices: [&[u8]; INLINE_PACKETS] = [&[]; INLINE_PACKETS];
                        for (slice, descriptor) in slices.iter_mut().zip(descriptors) {
                            *slice = packet_bytes(descriptor, &payload);
                        }
                        device.iso_out(address, timing, &slices[..descriptors.len()], &mut buffers);
                    } else {
                        let slices: Vec<&[u8]> =
                            descriptors.iter().map(|descriptor| packet_bytes(descriptor, &payload)).collect();
                        device.iso_out(address, timing, &slices, &mut buffers);
                    }
                }
                let due = timing.start_ns + iso_packets as u64 * timing.packet_ns;
                let mut pending = connection.pending.lock().unwrap();
                let mut descriptors_kept = pending.spare_descriptors.pop().unwrap_or_default();
                descriptors_kept.clear();
                descriptors_kept.extend_from_slice(descriptors);
                // kept even for IN transfers, which don't use it: the buffers stay with capacity, so the pool
                // never hands out an empty one
                let mut out_lengths = pending.spare_out_lengths.pop().unwrap_or_default();
                out_lengths.clear();
                if direction == 0 {
                    out_lengths.extend(descriptors.iter().map(|descriptor| packet_bytes(descriptor, &payload).len()));
                }
                pending.due.push(Reverse((due, seq)));
                pending.urbs.insert(
                    seq,
                    PendingUrb { address, timing, start_frame, descriptors: descriptors_kept, out_lengths },
                );
                connection.changed.notify_all();
            }
            CMD_UNLINK => {
                let unlinked = be32(&header[20..24]);
                // a transfer still waiting is never completed; one already completed is acknowledged with 0
                let status = {
                    let mut pending = connection.pending.lock().unwrap();
                    let interrupt = pending.interrupts.iter().position(|urb| urb.seq == unlinked);
                    let interrupt = interrupt.and_then(|at| pending.interrupts.remove(at));
                    match (pending.urbs.remove(&unlinked), interrupt) {
                        (None, None) => 0,
                        _ => ECONNRESET,
                    }
                };
                let mut out = Vec::with_capacity(48);
                for value in [RET_UNLINK, seq, 0, 0, 0, status as u32] {
                    put_u32(&mut out, value);
                }
                out.resize(48, 0);
                connection.send(&out)?;
            }
            _ => return Err(io::Error::new(io::ErrorKind::InvalidData, "unknown USB/IP command")),
        }
    }
}

/// The bytes of a packet of an OUT transfer, within its payload.
fn packet_bytes<'a>(descriptor: &[u8; 16], payload: &'a [u8]) -> &'a [u8] {
    let offset = (be32(&descriptor[0..4]) as usize).min(payload.len());
    let length = (be32(&descriptor[4..8]) as usize).min(payload.len() - offset);
    &payload[offset..offset + length]
}

fn log_failure(what: &str) {
    if URB_ERRORS_LOGGED.fetch_add(1, Ordering::Relaxed) < 50 {
        eprintln!("USB/IP: refused {what}");
    }
}

/// Completes isochronous transfers at the end of the time they cover.
fn complete_iso(connection: &Connection, device: &dyn UsbDevice, clock: &dyn Clock, stats: &Stats) {
    let mut pending = connection.pending.lock().unwrap();
    // reused across completions, so the completion thread doesn't allocate
    let mut data = Vec::new();
    let mut reply = Vec::new();
    let mut capacity = Vec::new();
    let mut buffers = IsoBuffers::default();
    loop {
        if pending.closed {
            return;
        }
        let Some(&Reverse((due, seq))) = pending.due.peek() else {
            pending = connection.changed.wait(pending).unwrap();
            continue;
        };
        let now = clock.now_ns();
        if now < due {
            pending = connection.changed.wait_timeout(pending, Duration::from_nanos(due - now)).unwrap().0;
            continue;
        }
        let late = now - due;
        pending.due.pop();
        let Some(urb) = pending.urbs.remove(&seq) else {
            continue; // unlinked
        };
        let queued = pending.urbs.len();
        drop(pending);
        stats.completed(urb.address, late, queued);

        data.clear();
        let lengths: &[usize] = if urb.address & 0x80 != 0 {
            capacity.clear();
            capacity.extend(urb.descriptors.iter().map(|descriptor| be32(&descriptor[4..8]) as usize));
            device.iso_in(urb.address, urb.timing, &capacity, &mut data, &mut buffers);
            // a device that returned fewer lengths than packets would desynchronise the client
            buffers.lengths.resize(capacity.len(), 0);
            &buffers.lengths
        } else {
            &urb.out_lengths
        };
        reply.clear();
        put_ret_submit(&mut reply, seq, 0, lengths.iter().sum(), urb.start_frame, urb.descriptors.len() as u32);
        // IN data is sent packed; the client moves each packet to its offset
        reply.extend_from_slice(&data);
        for (descriptor, &length) in urb.descriptors.iter().zip(lengths) {
            reply.extend_from_slice(&descriptor[0..8]);
            put_u32(&mut reply, length as u32);
            put_u32(&mut reply, 0);
        }
        if connection.send(&reply).is_err() {
            return;
        }
        pending = connection.pending.lock().unwrap();
        pending.recycle(urb.descriptors, urb.out_lengths);
    }
}

/// Completes interrupt transfers when the device has data for them: each endpoint's oldest first.
fn complete_interrupts(connection: &Connection, device: &dyn UsbDevice) {
    let mut pending = connection.pending.lock().unwrap();
    loop {
        if pending.closed {
            return;
        }
        let Some(notifier) = pending.interrupts.front().map(|urb| urb.notifier.clone()) else {
            pending = connection.interrupts_changed.wait(pending).unwrap();
            continue;
        };
        // read before asking the device, so a notification from then on isn't missed
        let seen = notifier.count();
        let mut addresses = vec![];
        let mut completed = None;
        for (at, urb) in pending.interrupts.iter().enumerate() {
            if addresses.contains(&urb.address) {
                continue;
            }
            addresses.push(urb.address);
            if let Some(mut data) = device.interrupt_in(urb.address, urb.capacity) {
                data.truncate(urb.capacity);
                completed = Some((at, data));
                break;
            }
        }
        let Some((at, data)) = completed else {
            drop(pending);
            notifier.wait(seen, INTERRUPT_POLL);
            pending = connection.pending.lock().unwrap();
            continue;
        };
        let urb = pending.interrupts.remove(at).unwrap();
        drop(pending);
        let mut reply = ret_submit(urb.seq, 0, data.len(), 0, 0);
        reply.extend_from_slice(&data);
        if connection.send(&reply).is_err() {
            return;
        }
        pending = connection.pending.lock().unwrap();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn transfers_continue_the_endpoint_timing() {
        let mut next = None;
        let t = schedule(&mut next, 1_000_100, 8, 125_000);
        assert_eq!(t.start_ns, 1_000_000, "aligned to a packet");
        assert_eq!(next, Some(2_000_000));
        let t = schedule(&mut next, 1_200_000, 8, 125_000);
        assert_eq!(t.start_ns, 2_000_000, "submitted ahead");
        let t = schedule(&mut next, 3_000_000 + RESYNC_NS - 1, 8, 125_000);
        assert_eq!(t.start_ns, 3_000_000, "late, but catching up");
        let now = 100_000_000_000;
        let t = schedule(&mut next, now, 8, 125_000);
        assert_eq!(t.start_ns, now, "restarted after a pause");
    }

    #[test]
    fn a_client_that_stopped_reading_fills_the_outbox() {
        let mut outbox = Outbox::default();
        let reply = vec![0u8; 1024];
        let mut queued = 0;
        while queued < MAX_QUEUED_REPLIES && outbox.push(&reply).is_ok() {
            queued += 1;
        }
        assert!(outbox.push(&reply).is_err(), "the queue is bounded");
        assert_eq!(outbox.queue.len(), queued);
        assert!(outbox.bytes <= MAX_QUEUED_BYTES);
    }

    #[test]
    fn stats_count_lateness_in_buckets() {
        let stats = Stats::default();
        stats.completed(0x01, 0, 1);
        stats.completed(0x01, 250_000, 2);
        stats.completed(0x01, 250_001, 3);
        stats.completed(0x01, 1_000_001, 4);
        stats.completed(0x81, 5_000_001, 9);
        let snapshot = stats.snapshot();
        assert_eq!(
            snapshot.playback,
            StreamStats {
                transfers: 4,
                late: 3,
                late_250us: 2,
                late_1ms: 1,
                late_5ms: 0,
                max_late_ns: 1_000_001,
                max_queued: 4,
            }
        );
        assert_eq!(
            snapshot.capture,
            StreamStats {
                transfers: 1,
                late: 1,
                late_250us: 1,
                late_1ms: 1,
                late_5ms: 1,
                max_late_ns: 5_000_001,
                max_queued: 9,
            }
        );
    }

    #[test]
    fn stats_count_slow_replies() {
        let stats = Stats::default();
        stats.wrote(Duration::from_micros(400));
        stats.wrote(Duration::from_millis(1));
        stats.wrote(Duration::from_millis(12));
        let snapshot = stats.snapshot();
        assert_eq!(snapshot.writes, 3);
        assert_eq!(snapshot.write_1ms, 1, "exactly 1 ms is not over budget");
        assert_eq!(snapshot.max_write_ns, 12_000_000);
    }

    #[test]
    fn interfaces_of_first_alternate_settings() {
        let configuration = [
            9, 2, 0, 0, 2, 1, 0, 0x80, 50, //
            9, 4, 0, 0, 0, 1, 1, 0x20, 0, //
            9, 4, 1, 0, 0, 1, 2, 0x20, 0, //
            9, 4, 1, 1, 1, 1, 2, 0x20, 0, //
        ];
        assert_eq!(interfaces(&configuration), vec![[1, 1, 0x20], [1, 2, 0x20]]);
    }
}

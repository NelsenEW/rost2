// rost2 patch: a dedicated receive thread for the participant's UDP listeners.
//
// The event loop used to read its sockets itself, between processing those
// datagrams, timers, commands and sending. A large sample arrives as a burst
// of datagrams (Fast DDS: 16 x 64 KiB per MiB; Cyclone DDS: ~750 x 1.4 KiB),
// and the kernel receive buffer is capped by `net.core.rmem_max` (Linux
// default 208 KiB, so ~416 KiB effective), far below one burst. The loop only
// woke after the whole burst had been sent and found the buffer full; the rest
// was dropped and repaired by NACK rounds that overflowed the buffer again.
//
// This thread does nothing but drain the sockets into an in-process queue (the
// way Fast DDS and Cyclone DDS receive), then wakes the event loop, which
// processes the queued datagrams in arrival order. The queue is bounded in
// bytes; beyond `RX_QUEUE_MAX_BYTES` datagrams are dropped like a full socket
// would, and reliable repair recovers them.

use std::{
  collections::{HashMap, VecDeque},
  sync::{
    atomic::{AtomicBool, Ordering},
    Arc, Mutex,
  },
  thread::JoinHandle,
  time::Duration,
};

use bytes::Bytes;
#[allow(unused_imports)]
use log::{debug, error, info, trace, warn};
use mio1::{Events, Interest, Poll, Token, Waker};

use crate::{
  network::udp_listener::{PacketOrigin, UDPListener},
  polling::LoopWaker,
};

/// Bytes of received datagrams that may wait for the event loop.
pub const RX_QUEUE_MAX_BYTES: usize = 64 * 1024 * 1024;

const STOP_TOKEN: Token = Token(usize::MAX - 1);

#[derive(Default)]
struct Queue {
  packets: VecDeque<(Token, Bytes, PacketOrigin)>,
  bytes: usize,
  dropped: u64,
}

pub(crate) struct RxThread {
  queue: Arc<Mutex<Queue>>,
  stop: Arc<AtomicBool>,
  stop_waker: Arc<Waker>,
  handle: Option<JoinHandle<()>>,
}

impl RxThread {
  /// Move `listeners` to a new thread that reads them and calls
  /// `loop_waker.wake()` whenever it queued datagrams.
  pub(crate) fn spawn(
    mut listeners: HashMap<Token, UDPListener>,
    loop_waker: LoopWaker,
  ) -> std::io::Result<Self> {
    let poll = Poll::new()?;
    for (token, listener) in &mut listeners {
      poll
        .registry()
        .register(listener.mio_socket(), *token, Interest::READABLE)?;
    }
    let stop_waker = Arc::new(Waker::new(poll.registry(), STOP_TOKEN)?);
    let queue = Arc::new(Mutex::new(Queue::default()));
    let stop = Arc::new(AtomicBool::new(false));
    let (q, s) = (Arc::clone(&queue), Arc::clone(&stop));
    let handle = std::thread::Builder::new()
      .name("RustDDS rx".to_string())
      .spawn(move || Self::run(poll, listeners, q, s, loop_waker))?;
    Ok(Self {
      queue,
      stop,
      stop_waker,
      handle: Some(handle),
    })
  }

  fn run(
    mut poll: Poll,
    mut listeners: HashMap<Token, UDPListener>,
    queue: Arc<Mutex<Queue>>,
    stop: Arc<AtomicBool>,
    loop_waker: LoopWaker,
  ) {
    let mut events = Events::with_capacity(16);
    while !stop.load(Ordering::Acquire) {
      if let Err(e) = poll.poll(&mut events, Some(Duration::from_secs(1))) {
        if e.kind() == std::io::ErrorKind::Interrupted {
          continue;
        }
        error!("RustDDS rx poll failed: {e:?}");
        return;
      }
      let mut queued = false;
      for event in events.iter() {
        let token = event.token();
        let Some(listener) = listeners.get_mut(&token) else {
          continue; // STOP_TOKEN
        };
        // Edge-triggered: read until WouldBlock.
        let messages = listener.messages_bounded(usize::MAX);
        if messages.is_empty() {
          continue;
        }
        let mut q = queue.lock().unwrap();
        for (bytes, origin) in messages {
          if q.bytes + bytes.len() > RX_QUEUE_MAX_BYTES {
            q.dropped += 1;
            if q.dropped.is_power_of_two() {
              warn!(
                "RustDDS rx queue full: dropped {} datagrams so far",
                q.dropped
              );
            }
            continue;
          }
          q.bytes += bytes.len();
          q.packets.push_back((token, bytes, origin));
          queued = true;
        }
      }
      if queued {
        loop_waker.wake();
      }
    }
  }

  /// Take every queued datagram, oldest first.
  pub(crate) fn take(&self) -> VecDeque<(Token, Bytes, PacketOrigin)> {
    let mut q = self.queue.lock().unwrap();
    q.bytes = 0;
    std::mem::take(&mut q.packets)
  }
}

impl Drop for RxThread {
  fn drop(&mut self) {
    self.stop.store(true, Ordering::Release);
    if let Err(e) = self.stop_waker.wake() {
      error!("RustDDS rx stop: {e:?}");
    }
    if let Some(h) = self.handle.take() {
      let _ = h.join();
    }
  }
}

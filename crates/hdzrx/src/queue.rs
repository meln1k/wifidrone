//! Work handed from one of the watch's threads to the next (fpvDROID radio/thread_queue.h), and the buffers that go
//! round with it.
//!
//! A queue holds at most `cap` entries, and what a full queue does is its own (`Full`): drop its oldest entry, so a
//! slow stage costs pictures and never the adapter's deadline, or make the writer wait, so nothing is lost (a
//! recording decoded as fast as it goes). `close` lets the reader take what is queued and then see the end; `abort`
//! ends it at once.

use std::collections::VecDeque;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::Duration;

/// What a full queue does with the next entry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Full {
    DropOldest,
    Wait,
}

pub struct Queue<T> {
    cap: usize,
    full: Full,
    st: Mutex<State<T>>,
    ready: Condvar,
    room: Condvar,
    dropped: AtomicU64,
}

struct State<T> {
    q: VecDeque<T>,
    closed: bool,
    aborted: bool,
}

/// What a `pop` that found no entry found instead.
#[derive(Debug, PartialEq, Eq)]
pub enum Empty {
    /// Nothing came within the wait.
    Timeout,
    /// The queue was closed and is empty, or aborted.
    Closed,
}

impl<T> Queue<T> {
    pub fn new(cap: usize, full: Full) -> Self {
        Self {
            cap,
            full,
            st: Mutex::new(State {
                q: VecDeque::with_capacity(cap),
                closed: false,
                aborted: false,
            }),
            ready: Condvar::new(),
            room: Condvar::new(),
            dropped: AtomicU64::new(0),
        }
    }

    /// Full and `DropOldest`: the oldest entry goes to make room, and `lost(oldest, next)` is told first, with the
    /// entry that now follows it (`v` itself when nothing else is queued), to keep its buffer and mark the hole. Full
    /// and `Wait`: the writer waits for room (`lost` is never called). Closed: `v` is dropped.
    pub fn push(&self, mut v: T, lost: impl FnOnce(T, &mut T)) {
        {
            let st = self.st.lock().unwrap();
            let mut st = match self.full {
                Full::Wait => self
                    .room
                    .wait_while(st, |st| st.q.len() >= self.cap && !st.closed)
                    .unwrap(),
                Full::DropOldest => st,
            };
            if st.closed {
                return;
            }
            if st.q.len() >= self.cap {
                let oldest = st.q.pop_front().unwrap();
                self.dropped.fetch_add(1, Ordering::Relaxed);
                match st.q.front_mut() {
                    Some(next) => lost(oldest, next),
                    None => lost(oldest, &mut v),
                }
            }
            st.q.push_back(v);
        }
        self.ready.notify_one();
    }

    /// `push`, but `v` is first offered to the newest entry still queued: `merge(newest, v)` returning `Err(v)` means
    /// that one could not take it (a frame's strips join while the reader is behind).
    pub fn push_merging(
        &self,
        v: T,
        merge: impl FnOnce(&mut T, T) -> Result<(), T>,
        lost: impl FnOnce(T, &mut T),
    ) {
        let v = {
            let mut st = self.st.lock().unwrap();
            match st.q.back_mut() {
                Some(newest) => match merge(newest, v) {
                    Ok(()) => return,
                    Err(v) => v,
                },
                None => v,
            }
        };
        self.push(v, lost);
    }

    /// The oldest entry, waiting for one up to `wait` (None: as long as it takes).
    pub fn pop(&self, wait: Option<Duration>) -> Result<T, Empty> {
        let st = self.st.lock().unwrap();
        let none_yet = |st: &mut State<T>| st.q.is_empty() && !st.closed;
        let mut st = match wait {
            Some(wait) => self.ready.wait_timeout_while(st, wait, none_yet).unwrap().0,
            None => self.ready.wait_while(st, none_yet).unwrap(),
        };
        let v = match st.q.pop_front() {
            Some(v) if !st.aborted => v,
            _ if st.closed => return Err(Empty::Closed),
            _ => return Err(Empty::Timeout),
        };
        drop(st);
        self.room.notify_one();
        Ok(v)
    }

    /// No more entries: the reader takes those queued, then sees `Empty::Closed`.
    pub fn close(&self) {
        self.st.lock().unwrap().closed = true;
        self.ready.notify_all();
        self.room.notify_all();
    }

    /// Closed, and what is queued is not taken.
    pub fn abort(&self) {
        {
            let mut st = self.st.lock().unwrap();
            st.closed = true;
            st.aborted = true;
            st.q.clear();
        }
        self.ready.notify_all();
        self.room.notify_all();
    }

    /// Entries lost to a full queue.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

/// Buffers that go round: what a reader is done with (`give`) is what a writer fills next (`take`), so nothing is
/// allocated once the threads are in step. At most `cap` are kept.
pub struct Pool<B> {
    cap: usize,
    free: Mutex<Vec<B>>,
}

impl<B: Default> Pool<B> {
    pub fn new(cap: usize) -> Self {
        Self {
            cap,
            free: Mutex::new(Vec::new()),
        }
    }

    /// A buffer given back earlier, as it was left; a new one when there is none.
    pub fn take(&self) -> B {
        self.free.lock().unwrap().pop().unwrap_or_default()
    }

    pub fn give(&self, b: B) {
        let mut free = self.free.lock().unwrap();
        if free.len() < self.cap {
            free.push(b);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const NOW: Option<Duration> = Some(Duration::ZERO);

    #[test]
    fn a_full_queue_loses_its_oldest_and_marks_the_next() {
        let q = Queue::new(2, Full::DropOldest);
        let mark = |_: (u32, bool), next: &mut (u32, bool)| next.1 = true;
        q.push((1, false), mark);
        q.push((2, false), mark);
        q.push((3, false), mark);
        assert_eq!(q.dropped(), 1);
        assert_eq!(q.pop(NOW), Ok((2, true)));
        assert_eq!(q.pop(NOW), Ok((3, false)));
        assert_eq!(q.pop(NOW), Err(Empty::Timeout));
    }

    #[test]
    fn merging_joins_the_newest_entry() {
        let q: Queue<Vec<u32>> = Queue::new(4, Full::DropOldest);
        let join = |a: &mut Vec<u32>, b: Vec<u32>| {
            a.extend(b);
            Ok(())
        };
        q.push_merging(vec![1], join, |_, _| {});
        q.push_merging(vec![2], join, |_, _| {});
        assert_eq!(q.pop(NOW), Ok(vec![1, 2]));
        assert_eq!(q.pop(NOW), Err(Empty::Timeout));
    }

    #[test]
    fn a_closed_queue_gives_what_it_holds_then_ends_and_an_aborted_one_ends_at_once() {
        let q = Queue::new(4, Full::DropOldest);
        q.push(1, |_, _| {});
        q.push(2, |_, _| {});
        q.close();
        q.push(3, |_, _| {}); // after the close: not taken
        assert_eq!(q.pop(None), Ok(1));
        assert_eq!(q.pop(None), Ok(2));
        assert_eq!(q.pop(None), Err(Empty::Closed));

        let q = Queue::new(4, Full::DropOldest);
        q.push(1, |_, _| {});
        q.abort();
        assert_eq!(q.pop(None), Err(Empty::Closed));
    }

    #[test]
    fn a_waiting_writer_is_let_go_by_the_reader_or_by_a_close() {
        let q = std::sync::Arc::new(Queue::new(1, Full::Wait));
        q.push(1, |_, _| {});
        let w = {
            let q = q.clone();
            std::thread::spawn(move || q.push(2, |_, _| {}))
        };
        assert_eq!(q.pop(None), Ok(1));
        w.join().unwrap();
        assert_eq!(q.pop(None), Ok(2));

        q.push(3, |_, _| {});
        let w = {
            let q = q.clone();
            std::thread::spawn(move || q.push(4, |_, _| {}))
        };
        std::thread::sleep(Duration::from_millis(20));
        q.close();
        w.join().unwrap(); // (would hang without the close)
        assert_eq!(q.pop(None), Ok(3));
        assert_eq!(q.pop(None), Err(Empty::Closed));
    }
}

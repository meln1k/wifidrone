//! Work handed from one of the watch's threads to the next (fpvDROID radio/thread_queue.h).
//!
//! A queue holds at most `cap` entries. `push` never waits: a reader that falls behind loses the oldest entry, so a
//! slow stage costs pictures, never the adapter's deadline. `push_waiting` is for the one writer that must lose
//! nothing (antenna B's resampler has to see the same banks as A's).

use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Condvar, Mutex};
use std::time::Duration;

pub struct Queue<T> {
    cap: usize,
    q: Mutex<VecDeque<T>>,
    ready: Condvar,
    room: Condvar,
    dropped: AtomicU64,
}

impl<T> Queue<T> {
    pub fn new(cap: usize) -> Self {
        Self {
            cap,
            q: Mutex::new(VecDeque::with_capacity(cap)),
            ready: Condvar::new(),
            room: Condvar::new(),
            dropped: AtomicU64::new(0),
        }
    }

    /// Full: the oldest entry goes to make room. `lost(oldest, next)` is told first, with the entry that now follows
    /// it (`v` itself when nothing else is queued), to mark the hole.
    pub fn push(&self, mut v: T, lost: impl FnOnce(T, &mut T)) {
        {
            let mut q = self.q.lock().unwrap();
            if q.len() >= self.cap {
                let oldest = q.pop_front().unwrap();
                self.dropped.fetch_add(1, Ordering::Relaxed);
                match q.front_mut() {
                    Some(next) => lost(oldest, next),
                    None => lost(oldest, &mut v),
                }
            }
            q.push_back(v);
        }
        self.ready.notify_one();
    }

    /// `push`, but `v` is first offered to the newest entry still queued: `merge(newest, v)` returning `None` means
    /// that one took `v` in (a frame's strips join while the reader is behind).
    pub fn push_merging(
        &self,
        v: T,
        merge: impl FnOnce(&mut T, T) -> Option<T>,
        lost: impl FnOnce(T, &mut T),
    ) {
        let v = {
            let mut q = self.q.lock().unwrap();
            match q.back_mut() {
                Some(newest) => match merge(newest, v) {
                    None => return,
                    Some(v) => v,
                },
                None => v,
            }
        };
        self.push(v, lost);
    }

    /// Full: the writer waits for the reader to make room (or for `stop`).
    pub fn push_waiting(&self, v: T, stop: &AtomicBool) {
        {
            let mut q = self.q.lock().unwrap();
            while q.len() >= self.cap {
                if stop.load(Ordering::Relaxed) {
                    return;
                }
                q = self
                    .room
                    .wait_timeout(q, Duration::from_millis(100))
                    .unwrap()
                    .0;
            }
            q.push_back(v);
        }
        self.ready.notify_one();
    }

    /// The oldest entry, waiting up to `wait` for one, or for `wake` with `stop` set.
    pub fn pop(&self, wait: Duration, stop: &AtomicBool) -> Option<T> {
        let v = {
            let q = self.q.lock().unwrap();
            let (mut q, _) = self
                .ready
                .wait_timeout_while(q, wait, |q| q.is_empty() && !stop.load(Ordering::Relaxed))
                .unwrap();
            q.pop_front()
        };
        if v.is_some() {
            self.room.notify_one();
        }
        v
    }

    /// A `pop` that is waiting looks at its stop flag again.
    pub fn wake(&self) {
        drop(self.q.lock().unwrap());
        self.ready.notify_all();
        self.room.notify_all();
    }

    pub fn len(&self) -> usize {
        self.q.lock().unwrap().len()
    }

    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// Entries lost to a full queue.
    pub fn dropped(&self) -> u64 {
        self.dropped.load(Ordering::Relaxed)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_full_queue_loses_its_oldest_and_marks_the_next() {
        let q = Queue::new(2);
        let stop = AtomicBool::new(false);
        let mark = |_: (u32, bool), next: &mut (u32, bool)| next.1 = true;
        q.push((1, false), mark);
        q.push((2, false), mark);
        q.push((3, false), mark);
        assert_eq!(q.dropped(), 1);
        let wait = Duration::from_millis(1);
        assert_eq!(q.pop(wait, &stop), Some((2, true)));
        assert_eq!(q.pop(wait, &stop), Some((3, false)));
        assert_eq!(q.pop(wait, &stop), None);
    }

    #[test]
    fn merging_joins_the_newest_entry() {
        let q: Queue<Vec<u32>> = Queue::new(4);
        let stop = AtomicBool::new(false);
        let join = |a: &mut Vec<u32>, b: Vec<u32>| {
            a.extend(b);
            None
        };
        q.push_merging(vec![1], join, |_, _| {});
        q.push_merging(vec![2], join, |_, _| {});
        assert_eq!(q.len(), 1);
        assert_eq!(q.pop(Duration::from_millis(1), &stop), Some(vec![1, 2]));
    }
}

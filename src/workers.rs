//! Zero-dependency persistent stripe worker pool for multi-core software rendering & blitting.
//!
//! Sized to at most 4 threads (3 persistent background workers + calling thread) to match
//! CardputerZero's quad-core Raspberry Pi CM0 (4× Cortex-A53). Small workloads below `min_total`
//! execute inline on the calling thread with zero synchronization overhead.

use std::sync::atomic::{AtomicBool, AtomicUsize, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::thread;

/// Raw const pointer wrapper for sharing read-only buffers across synchronous `par_stripes` closures.
#[derive(Copy, Clone)]
pub struct SendPtr<T>(pub *const T);
impl<T> SendPtr<T> {
    #[inline]
    pub const fn as_ptr(&self) -> *const T {
        self.0
    }
}
unsafe impl<T> Send for SendPtr<T> {}
unsafe impl<T> Sync for SendPtr<T> {}

/// Raw mut pointer wrapper for writing disjoint row slices across synchronous `par_stripes` closures.
#[derive(Copy, Clone)]
pub struct SendMutPtr<T>(pub *mut T);
impl<T> SendMutPtr<T> {
    #[inline]
    pub const fn as_ptr(&self) -> *mut T {
        self.0
    }
}
unsafe impl<T> Send for SendMutPtr<T> {}
unsafe impl<T> Sync for SendMutPtr<T> {}

#[derive(Copy, Clone)]
struct Job {
    func: fn(*const (), usize, usize),
    data: *const (),
    total: usize,
    threads: usize,
}

unsafe impl Send for Job {}

struct PoolInner {
    state: Mutex<JobState>,
    cv: Condvar,
    remaining: AtomicUsize,
    done_flag: AtomicBool,
    done_mu: Mutex<()>,
    done_cv: Condvar,
}

struct JobState {
    job: Option<Job>,
    gen: u64,
}

struct WorkerPool {
    threads: usize,
    inner: Arc<PoolInner>,
}

static POOL: OnceLock<WorkerPool> = OnceLock::new();

fn pool() -> &'static WorkerPool {
    POOL.get_or_init(|| {
        let threads = thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .clamp(1, 4);

        let inner = Arc::new(PoolInner {
            state: Mutex::new(JobState { job: None, gen: 0 }),
            cv: Condvar::new(),
            remaining: AtomicUsize::new(0),
            done_flag: AtomicBool::new(true),
            done_mu: Mutex::new(()),
            done_cv: Condvar::new(),
        });

        for worker_idx in 1..threads {
            let shared = Arc::clone(&inner);
            let _ = thread::Builder::new()
                .name(format!("sz-w{worker_idx}"))
                .spawn(move || {
                    let mut seen_gen = 0u64;
                    loop {
                        let job = {
                            let mut st = shared.state.lock().unwrap_or_else(|e| e.into_inner());
                            while st.gen == seen_gen {
                                st = shared.cv.wait(st).unwrap_or_else(|e| e.into_inner());
                            }
                            seen_gen = st.gen;
                            st.job
                        };
                        if let Some(j) = job {
                            let (start, end) = stripe_range(j.total, j.threads, worker_idx);
                            if start < end {
                                (j.func)(j.data, start, end);
                            }
                            if shared.remaining.fetch_sub(1, Ordering::AcqRel) == 1 {
                                let _g = shared.done_mu.lock().unwrap_or_else(|e| e.into_inner());
                                shared.done_flag.store(true, Ordering::Release);
                                shared.done_cv.notify_one();
                            }
                        }
                    }
                });
        }

        WorkerPool { threads, inner }
    })
}

#[inline]
const fn stripe_range(total: usize, threads: usize, idx: usize) -> (usize, usize) {
    let base = total / threads;
    let rem = total % threads;
    let start = idx * base + if idx < rem { idx } else { rem };
    let len = base + if idx < rem { 1 } else { 0 };
    (start, start + len)
}

/// Execute `f(start, end)` across contiguous disjoint stripes covering `0..total`.
///
/// Runs inline on the calling thread when `total < min_total` or only 1 core is available.
/// Guarantees all stripes complete before returning, with zero heap allocation per dispatch.
pub fn par_stripes<F: Fn(usize, usize) + Sync>(total: usize, min_total: usize, f: F) {
    if total == 0 {
        return;
    }
    if total < min_total {
        f(0, total);
        return;
    }
    let p = pool();
    let threads = p.threads.min(total);
    if threads <= 1 {
        f(0, total);
        return;
    }

    // Safety: `f` is `Sync`, lives on the caller's stack for the entire duration of `par_stripes`,
    // and we synchronously wait for `done_flag` before returning and dropping `f`.
    fn trampoline<F: Fn(usize, usize) + Sync>(data: *const (), start: usize, end: usize) {
        let f = unsafe { &*(data as *const F) };
        f(start, end);
    }

    // Serialize concurrent callers so only one dispatch uses the shared pool state at a time.
    static CALL_LOCK: Mutex<()> = Mutex::new(());
    let _call_guard = CALL_LOCK.lock().unwrap_or_else(|e| e.into_inner());

    let workers = threads - 1;
    p.inner.remaining.store(workers, Ordering::Release);
    p.inner.done_flag.store(false, Ordering::Release);

    {
        let mut st = p.inner.state.lock().unwrap_or_else(|e| e.into_inner());
        let next_gen = st.gen.wrapping_add(1).max(1);
        st.gen = next_gen;
        st.job = Some(Job {
            func: trampoline::<F>,
            data: (&f as *const F) as *const (),
            total,
            threads,
        });
        p.inner.cv.notify_all();
    }

    let (s0, e0) = stripe_range(total, threads, 0);
    if s0 < e0 {
        f(s0, e0);
    }

    if !p.inner.done_flag.load(Ordering::Acquire) {
        let mut g = p.inner.done_mu.lock().unwrap_or_else(|e| e.into_inner());
        while !p.inner.done_flag.load(Ordering::Acquire) {
            g = p.inner.done_cv.wait(g).unwrap_or_else(|e| e.into_inner());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_stripe_range_covers_exact_partition() {
        for total in [1usize, 2, 3, 4, 5, 7, 17, 170, 360, 540, 1080] {
            for threads in 1..=4 {
                let mut cursor = 0usize;
                for i in 0..threads {
                    let (s, e) = stripe_range(total, threads, i);
                    assert_eq!(s, cursor, "gap at total={total} threads={threads} i={i}");
                    assert!(e >= s);
                    cursor = e;
                }
                assert_eq!(cursor, total);
            }
        }
    }

    #[test]
    fn test_par_stripes_small_odd_and_large_buffers() {
        let mut small = [0usize; 1];
        let sp = SendMutPtr(small.as_mut_ptr());
        par_stripes(1, 0, |s, e| {
            for i in s..e {
                unsafe { *sp.as_ptr().add(i) = i + 42 };
            }
        });
        assert_eq!(small[0], 42);

        let mut odd = vec![0u32; 503];
        let op = SendMutPtr(odd.as_mut_ptr());
        par_stripes(503, 1, |s, e| {
            for i in s..e {
                unsafe { *op.as_ptr().add(i) = (i as u32) * 3 + 7 };
            }
        });
        for (i, &v) in odd.iter().enumerate() {
            assert_eq!(v, (i as u32) * 3 + 7);
        }

        // Rapid repeated dispatches must remain exact and race-free.
        let mut buf = vec![0u32; 2048];
        let bp = SendMutPtr(buf.as_mut_ptr());
        for round in 1..=25u32 {
            par_stripes(2048, 64, |s, e| {
                for i in s..e {
                    unsafe { *bp.as_ptr().add(i) = round + (i as u32) };
                }
            });
            assert_eq!(buf[0], round);
            assert_eq!(buf[1023], round + 1023);
            assert_eq!(buf[2047], round + 2047);
        }
    }
}

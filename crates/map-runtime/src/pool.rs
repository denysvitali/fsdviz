//! Worker threads with a queue that forgets cancelled jobs.
use std::collections::VecDeque;
use std::sync::{mpsc, Arc, Condvar, Mutex, MutexGuard, PoisonError};

struct Queue<J> {
    jobs: Mutex<(VecDeque<(u64, J)>, bool)>,
    wake: Condvar,
}

impl<J> Queue<J> {
    fn lock(&self) -> MutexGuard<'_, (VecDeque<(u64, J)>, bool)> {
        self.jobs.lock().unwrap_or_else(PoisonError::into_inner)
    }

    fn next(&self) -> Option<(u64, J)> {
        let mut jobs = self.lock();
        loop {
            if jobs.1 {
                return None;
            }
            if let Some(job) = jobs.0.pop_front() {
                return Some(job);
            }
            jobs = self.wake.wait(jobs).unwrap_or_else(PoisonError::into_inner);
        }
    }
}

pub struct Pool<J, R> {
    queue: Arc<Queue<J>>,
    done: mpsc::Receiver<(u64, R)>,
}

impl<J: Send + 'static, R: Send + 'static> Pool<J, R> {
    pub fn new(threads: usize, work: impl Fn(J) -> R + Send + Sync + 'static) -> Self {
        let queue = Arc::new(Queue { jobs: Mutex::new((VecDeque::new(), false)), wake: Condvar::new() });
        let (send, done) = mpsc::channel();
        let work = Arc::new(work);
        for _ in 0..threads {
            let (queue, send, work) = (queue.clone(), send.clone(), work.clone());
            std::thread::spawn(move || {
                while let Some((id, job)) = queue.next() {
                    if send.send((id, work(job))).is_err() {
                        return;
                    }
                }
            });
        }
        Self { queue, done }
    }

    pub fn push(&self, id: u64, job: J) {
        self.queue.lock().0.push_back((id, job));
        self.queue.wake.notify_one();
    }

    pub fn cancel(&self, id: u64) {
        self.queue.lock().0.retain(|j| j.0 != id);
    }

    pub fn poll(&self) -> impl Iterator<Item = (u64, R)> + '_ {
        self.done.try_iter()
    }
}

impl<J, R> Drop for Pool<J, R> {
    fn drop(&mut self) {
        self.queue.lock().1 = true;
        self.queue.wake.notify_all();
    }
}

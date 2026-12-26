use super::{Done, Raw, ScanKey, Want};
use crate::analysis::parking::{feed::Shot, raw_mask, tracer::{Trace, Tracer}, SURFACE};
use crate::render::frame::Frame;
use image::{codecs::jpeg::JpegDecoder, DynamicImage, ImageDecoder};
use std::sync::mpsc::{sync_channel, Receiver, SyncSender};

enum Job {
    Raw(ScanKey, Vec<u8>),
    Fold(bool, Vec<Shot>),
}

fn decode(jpeg: &[u8]) -> Option<DynamicImage> {
    let image = JpegDecoder::new(std::io::Cursor::new(jpeg)).ok()?;
    // Match the checked scan metadata before allocating pixels.
    if image.dimensions() != (SURFACE[0] as u32, SURFACE[1] as u32) {
        return None;
    }
    DynamicImage::from_decoder(image).ok()
}

fn work(tracer: &mut Tracer, job: Job) -> Done {
    match job {
        Job::Raw(key, jpeg) => {
            let mask = decode(&jpeg).map(|i| raw_mask(i.into_rgba8().into_raw()));
            Done::Raw(Raw { key, mask, voxels: vec![] })
        }
        Job::Fold(restart, shots) => {
            let mut trace = Trace::default();
            for (i, shot) in shots.iter().enumerate() {
                // A damaged scan counts as folded, but adds nothing.
                let grey = shot.jpeg.bytes.as_deref().and_then(decode).map(|i| i.into_luma8().into_raw());
                let kerb = shot.kerb.as_ref().and_then(|k| k.bytes.as_deref());
                tracer.fold(restart && i == 0, shot.time, shot.scan(grey.unwrap_or_default(), kerb));
                if i + 1 == shots.len() {
                    trace = tracer.read();
                } else {
                    tracer.finish_scan();
                }
            }
            Done::Trace(trace)
        }
    }
}

// Lazily start one worker. The pane only asks for a scan when the
// previous one has completed, so a busy GPU never queues a backlog.
#[derive(Default)]
pub struct Decoder {
    pub busy: bool,
    worker: Option<(SyncSender<Job>, Receiver<Done>)>,
}

impl Decoder {
    pub fn submit(&mut self, f: &Frame, want: Want) {
        let job = match want {
            Want::Fold(restart, shots) => Job::Fold(restart, shots),
            Want::Raw(key) => {
                let Some(jpeg) = key.frame(f.log).and_then(|k| f.log.blob(k.surface.jpeg)) else { return };
                Job::Raw(key, jpeg.to_vec())
            }
        };
        self.send(job);
    }

    fn send(&mut self, job: Job) {
        let (submit, _) = self.worker.get_or_insert_with(|| {
            let (submit, jobs) = sync_channel::<Job>(1);
            let (send, ready) = sync_channel(1);
            std::thread::spawn(move || {
                let mut tracer = Tracer::default();
                while let Ok(job) = jobs.recv() {
                    if send.send(work(&mut tracer, job)).is_err() { break; }
                }
            });
            (submit, ready)
        });
        self.busy = submit.try_send(job).is_ok();
    }

    pub fn step(&mut self, _until: f64) -> Option<Done> {
        self.poll()
    }

    fn poll(&mut self) -> Option<Done> {
        let done = self.worker.as_ref()?.1.try_recv().ok()?;
        self.busy = false;
        Some(done)
    }
}

#[test]
fn worker_rejects_wrong_sizes_and_recovers_after_bad_jpeg() {
    use image::codecs::jpeg::JpegEncoder;
    let jpeg = |width, height| {
        let mut bytes = vec![];
        JpegEncoder::new(&mut bytes)
            .encode(&vec![255; (width * height) as usize], width, height, image::ExtendedColorType::L8)
            .unwrap();
        bytes
    };
    let mut decoder = Decoder::default();
    let mut scan = |bytes: Vec<u8>| {
        let key = ScanKey { time: 1., id: 42, volume: false };
        decoder.send(Job::Raw(key, bytes));
        assert!(decoder.busy);
        let started = std::time::Instant::now();
        loop {
            match decoder.poll() {
                Some(Done::Raw(raw)) => {
                    assert!(raw.key == key && raw.voxels.is_empty() && !decoder.busy);
                    return raw.mask;
                }
                _ => assert!(started.elapsed().as_secs() < 5),
            }
            std::thread::yield_now();
        }
    };
    assert!(scan(vec![0xff, 0xd8, 0xff]).is_none());
    assert!(scan(jpeg(8, 8)).is_none());
    let mask = scan(jpeg(510, 622)).unwrap();
    assert_eq!(mask.len(), 510 * 622 * 4);
    assert!(mask.chunks_exact(4).all(|p| p == [255, 255, 255, 235]));
}

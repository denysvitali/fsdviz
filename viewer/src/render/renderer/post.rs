//! Only spend the blur on recorded light when the frame budget allows.
use super::Renderer;
use crate::render::quality::LiveLighting;
pub(super) use map_render::Post;

impl Renderer {
    /// Whether this frame ends in the post passes, sized and graded.
    pub(super) fn prepare_post(&mut self) -> bool {
        // Software renderers (Fast) and a slowed car view go without.
        let affordable = self.budget.tone_map && match self.live {
            Some(d) => matches!(d.lighting, LiveLighting::Full | LiveLighting::Compact),
            None => !self.constrained(),
        };
        let Some(recorded) = self.recorded.filter(|_| affordable && self.parked.is_none()) else {
            // Its textures are as large as the canvas.
            if let Some(post) = &mut self.post {
                post.release();
            }
            return false;
        };
        let (gpu, size) = (&self.gpu, self.draw_size);
        let post = self.post.get_or_insert_with(|| Post::new(&gpu.device, gpu.view_format));
        post.prepare(&gpu.device, &gpu.queue, size, recorded.day.night);
        true
    }
}

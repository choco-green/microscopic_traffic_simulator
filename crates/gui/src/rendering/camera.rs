use eframe::egui::{self, Response, Vec2};

pub fn handle_zoom(ctx: &egui::Context, resp: &Response, scale: &mut f32, pan: &mut Vec2) {
    let scroll = ctx.input(|i| i.smooth_scroll_delta);
    if scroll.y == 0.0 || !resp.hovered() {
        return;
    }

    let Some(pointer) = ctx.input(|i| i.pointer.hover_pos()) else {
        return;
    };

    let old_scale = *scale;
    let new_scale = old_scale * (1.0_f32 + scroll.y * 0.01).clamp(0.001, 1000.0);

    // Adjust pan around the pointer so zooming feels anchored instead of
    // drifting toward the origin.
    let ratio = new_scale / old_scale;
    *pan = pointer - (pointer - *pan) * ratio;
    *scale = new_scale;

    ctx.request_repaint();
}

pub fn handle_pan(resp: &Response, pan: &mut Vec2) {
    if resp.dragged() {
        *pan += resp.drag_delta();
    }
}

//! Logical UI/input layout and physical framebuffer clipping share the same edges.
//! This module has no window or GPU calls, so Retina/resize behavior is testable.

pub const HEADER_HEIGHT: f32 = 74.;
pub const FOOTER_HEIGHT: f32 = 90.;
pub const MAX_SIDEBAR_WIDTH: f32 = 260.;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LayoutRect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}

impl LayoutRect {
    /// Half-open logical window coordinates: adjacent UI edges are not included.
    pub fn contains(&self, x: f32, y: f32) -> bool {
        self.w > 0.
            && self.h > 0.
            && x >= self.x
            && x < self.x + self.w
            && y >= self.y
            && y < self.y + self.h
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewerLayout {
    pub sidebar_width: f32,
    /// Top-left origin, in the same logical units as UI drawing and mouse input.
    pub stage: LayoutRect,
    /// Physical pixels with bottom-left origin, as required by Camera3D.viewport.
    pub viewport: (i32, i32, i32, i32),
    /// Physical pixels with top-left origin, as required by Macroquad's scissor.
    pub scissor: (i32, i32, i32, i32),
    /// Aspect of the final physical viewport, including rounded resize edges.
    pub aspect: f32,
}

impl ViewerLayout {
    pub fn new(
        logical_width: f32,
        logical_height: f32,
        framebuffer_width: u32,
        framebuffer_height: u32,
    ) -> Self {
        let width = finite_extent(logical_width);
        let height = finite_extent(logical_height);
        let sidebar_width = MAX_SIDEBAR_WIDTH.min(width * 0.4);
        let top = HEADER_HEIGHT.min(height);
        let bottom = (height - FOOTER_HEIGHT).max(top);
        let stage = LayoutRect {
            x: sidebar_width,
            y: top,
            w: width - sidebar_width,
            h: bottom - top,
        };
        let mut layout = Self {
            sidebar_width,
            stage,
            viewport: (0, 0, 0, 0),
            scissor: (0, 0, 0, 0),
            aspect: 1.,
        };
        if width == 0.
            || height == 0.
            || stage.w == 0.
            || stage.h == 0.
            || framebuffer_width == 0
            || framebuffer_height == 0
        {
            return layout;
        }

        // GL coordinates use i32. Physical sizes beyond that API range are
        // clamped before conversion rather than wrapping or creating negatives.
        let fb_width = framebuffer_width.min(i32::MAX as u32) as i32;
        let fb_height = framebuffer_height.min(i32::MAX as u32) as i32;
        let left = pixel_edge(sidebar_width, width, fb_width);
        let right = fb_width;
        let physical_top = pixel_edge(top, height, fb_height);
        let physical_bottom = pixel_edge(bottom, height, fb_height);
        let viewport_width = right - left;
        let viewport_height = physical_bottom - physical_top;
        if viewport_width == 0 || viewport_height == 0 {
            return layout;
        }
        layout.viewport = (
            left,
            fb_height - physical_bottom,
            viewport_width,
            viewport_height,
        );
        layout.scissor = (left, physical_top, viewport_width, viewport_height);
        layout.aspect = viewport_width as f32 / viewport_height as f32;
        layout
    }

    pub fn is_drawable(&self) -> bool {
        self.viewport.2 > 0 && self.viewport.3 > 0
    }

    pub fn contains_stage_point(&self, x: f32, y: f32) -> bool {
        self.is_drawable() && self.stage.contains(x, y)
    }
}

fn finite_extent(value: f32) -> f32 {
    if value.is_finite() { value.max(0.) } else { 0. }
}

fn pixel_edge(logical_edge: f32, logical_extent: f32, physical_extent: i32) -> i32 {
    // Convert edges, not widths independently: adjacent regions keep the same
    // rounded boundary at fractional scale, and the right edge fills the buffer.
    ((f64::from(logical_edge) / f64::from(logical_extent)) * f64::from(physical_extent))
        .round()
        .clamp(0., f64::from(physical_extent)) as i32
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn retina_viewport_fills_the_remaining_physical_window() {
        let layout = ViewerLayout::new(1280., 840., 2560, 1680);
        assert_eq!(layout.sidebar_width, 260.);
        assert_eq!(
            layout.stage,
            LayoutRect {
                x: 260.,
                y: 74.,
                w: 1020.,
                h: 676.
            }
        );
        assert_eq!(layout.viewport, (520, 180, 2040, 1352));
        assert_eq!(layout.scissor, (520, 148, 2040, 1352));
        assert_eq!(layout.viewport.0 + layout.viewport.2, 2560);
        assert_eq!(
            layout.viewport.1 + layout.viewport.3 + layout.scissor.1,
            1680
        );
        assert_eq!(layout.aspect, 2040. / 1352.);
    }

    #[test]
    fn one_x_and_two_x_share_input_regions_but_not_pixel_coordinates() {
        let one = ViewerLayout::new(1280., 840., 1280, 840);
        let two = ViewerLayout::new(1280., 840., 2560, 1680);
        assert_eq!(one.stage, two.stage);
        assert_eq!(one.viewport, (260, 90, 1020, 676));
        assert_eq!(one.scissor, (260, 74, 1020, 676));
        assert_eq!(one.aspect, two.aspect);
        for layout in [one, two] {
            assert!(layout.contains_stage_point(700., 400.));
            assert!(!layout.contains_stage_point(100., 400.)); // sidebar
            assert!(!layout.contains_stage_point(700., 30.)); // header
            assert!(!layout.contains_stage_point(700., 800.)); // footer
            assert!(layout.contains_stage_point(260., 74.));
            assert!(!layout.contains_stage_point(1280., 400.));
            assert!(!layout.contains_stage_point(700., 750.));
        }
    }

    #[test]
    fn fractional_logical_resize_uses_the_actual_framebuffer_dimensions() {
        let layout = ViewerLayout::new(855.5, 601.5, 1711, 1203);
        assert_eq!(layout.viewport, (520, 180, 1191, 875));
        assert_eq!(layout.scissor, (520, 148, 1191, 875));
        assert_eq!(layout.viewport.0 + layout.viewport.2, 1711);

        // A nonuniform one-pixel framebuffer rounding must use each axis's
        // actual ratio, not one nominal DPI scale for both axes.
        let uneven = ViewerLayout::new(1000., 700., 1501, 1050);
        assert_eq!(uneven.viewport, (390, 135, 1111, 804));
        assert_eq!(uneven.scissor, (390, 111, 1111, 804));
        assert_eq!(uneven.aspect, 1111. / 804.);
    }

    #[test]
    fn resizing_recomputes_all_stage_edges_and_keeps_ui_gutters() {
        let wide = ViewerLayout::new(1280., 840., 2560, 1680);
        let resized = ViewerLayout::new(980., 700., 1960, 1400);
        assert_eq!(
            resized.stage,
            LayoutRect {
                x: 260.,
                y: 74.,
                w: 720.,
                h: 536.
            }
        );
        assert_eq!(resized.viewport, (520, 180, 1440, 1072));
        assert_eq!(resized.scissor, (520, 148, 1440, 1072));
        assert_ne!(resized.aspect, wide.aspect);
        assert!(!resized.contains_stage_point(1000., 400.));
        assert_eq!(resized.viewport.0 + resized.viewport.2, 1960);
    }

    #[test]
    fn narrow_windows_use_the_same_scaled_sidebar_boundary_for_input_and_clip() {
        let layout = ViewerLayout::new(400., 400., 600, 600);
        assert_eq!(layout.sidebar_width, 160.);
        assert_eq!(
            layout.stage,
            LayoutRect {
                x: 160.,
                y: 74.,
                w: 240.,
                h: 236.
            }
        );
        assert_eq!(layout.viewport, (240, 135, 360, 354));
        assert!(!layout.contains_stage_point(159.99, 200.));
        assert!(layout.contains_stage_point(160., 200.));
    }

    #[test]
    fn minimized_or_too_small_windows_do_not_draw_a_forced_pixel_over_ui() {
        for (width, height, fb_width, fb_height) in [
            (1280., 164., 2560, 328),
            (1280., 80., 2560, 160),
            (0., 840., 0, 1680),
            (1280., 0., 2560, 0),
            (1280., 840., 0, 1680),
            (1280., 840., 2560, 0),
            (f32::NAN, 840., 100, 100),
            (1280., f32::INFINITY, 100, 100),
            (-5., 840., 100, 100),
        ] {
            let layout = ViewerLayout::new(width, height, fb_width, fb_height);
            assert_eq!(layout.viewport, (0, 0, 0, 0));
            assert_eq!(layout.scissor, (0, 0, 0, 0));
            assert_eq!(layout.aspect, 1.);
            assert!(!layout.is_drawable());
            assert!(!layout.contains_stage_point(700., 400.));
            assert!(layout.stage.w >= 0. && layout.stage.h >= 0.);
        }
    }
}

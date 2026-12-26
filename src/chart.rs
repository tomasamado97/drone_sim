//! A small line chart drawn with egui.

use bevy_egui::egui;

pub const GREEN: egui::Color32 = egui::Color32::from_rgb(90, 220, 120);
pub const GREY: egui::Color32 = egui::Color32::from_gray(140);
// The colours of the front and back props.
pub const ORANGE: egui::Color32 = egui::Color32::from_rgb(245, 120, 40);
pub const BLUE: egui::Color32 = egui::Color32::from_rgb(40, 190, 210);

pub struct Chart<'a> {
    /// Values at the left and right edges.
    pub x: (f32, f32),
    /// Values at the bottom and top.
    pub y: (f32, f32),
    /// Horizontal lines and their labels.
    pub marks: &'a [(f32, String)],
    /// A vertical line and its label.
    pub at: Option<(f32, String)>,
    /// Written bottom right, to say what the right edge is.
    pub end: String,
}

pub fn plot(ui: &mut egui::Ui, chart: Chart, lines: &[(&[(f32, f32)], egui::Color32)]) {
    let (area, _) = ui.allocate_exact_size(egui::vec2(ui.available_width(), 105.0), egui::Sense::hover());
    let painter = ui.painter_at(area);
    painter.rect_filled(area, 4.0, egui::Color32::from_gray(15));
    let across = |x: f32| area.left() + (x - chart.x.0) / (chart.x.1 - chart.x.0) * area.width();
    let height = |y: f32| area.bottom() - (y - chart.y.0) / (chart.y.1 - chart.y.0) * area.height();
    let faint = egui::Stroke::new(1.0, egui::Color32::from_gray(55));
    let font = egui::FontId::proportional(10.0);

    for (value, label) in chart.marks {
        painter.hline(area.x_range(), height(*value), faint);
        let at = egui::pos2(area.left() + 2.0, height(*value));
        painter.text(at, egui::Align2::LEFT_BOTTOM, label, font.clone(), GREY);
    }
    if let Some((value, label)) = chart.at {
        painter.vline(across(value), area.y_range(), faint);
        // Half way up, clear of the labels in the corners.
        let at = egui::pos2(across(value) + 3.0, area.center().y);
        painter.text(at, egui::Align2::LEFT_CENTER, label, font.clone(), GREY);
    }
    for &(points, colour) in lines {
        let points = points.iter().map(|&(x, y)| egui::pos2(across(x), height(y)));
        painter.add(egui::Shape::line(points.collect(), egui::Stroke::new(1.5, colour)));
    }
    let corner = area.right_bottom() - egui::vec2(4.0, 0.0);
    painter.text(corner, egui::Align2::RIGHT_BOTTOM, chart.end, font, GREY);
}

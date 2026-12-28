//! Pure-Rust color blob detection and NCC template matching.

use std::collections::VecDeque;

use image::RgbaImage;
use serde::Serialize;

use crate::error::{Error, Result};

/// A detected region in image-relative coordinates.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct Detection {
    pub x: u32,
    pub y: u32,
    pub width: u32,
    pub height: u32,
    pub cx: f64,
    pub cy: f64,
    pub area: usize,
    pub score: f64,
}

/// Parse `#RRGGBB` or `RRGGBB` into `[r, g, b]`.
pub fn parse_hex_color(hex: &str) -> Result<[u8; 3]> {
    let trimmed = hex.trim().strip_prefix('#').unwrap_or(hex.trim());
    if trimmed.len() != 6 || !trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
        return Err(Error::BadArguments {
            message: format!("invalid hex color '{hex}' — expected #RRGGBB or RRGGBB"),
        });
    }
    let r = u8::from_str_radix(&trimmed[0..2], 16).map_err(|_| Error::BadArguments {
        message: format!("invalid hex color '{hex}'"),
    })?;
    let g = u8::from_str_radix(&trimmed[2..4], 16).map_err(|_| Error::BadArguments {
        message: format!("invalid hex color '{hex}'"),
    })?;
    let b = u8::from_str_radix(&trimmed[4..6], 16).map_err(|_| Error::BadArguments {
        message: format!("invalid hex color '{hex}'"),
    })?;
    Ok([r, g, b])
}

/// Find 4-connected blobs matching `rgb` within per-channel `tolerance`.
pub fn find_color(
    img: &RgbaImage,
    rgb: [u8; 3],
    tolerance: u8,
    min_px: usize,
    max_px: usize,
) -> Vec<Detection> {
    let (w, h) = img.dimensions();
    if w == 0 || h == 0 {
        return Vec::new();
    }
    let wu = w as usize;
    let hu = h as usize;
    let raw = img.as_raw();
    let mut visited = vec![false; wu * hu];
    let mut queue = VecDeque::new();
    let mut out = Vec::new();
    let tol = i16::from(tolerance);

    let matches = |idx: usize| -> bool {
        let p = idx * 4;
        (i16::from(raw[p]) - i16::from(rgb[0])).abs() <= tol
            && (i16::from(raw[p + 1]) - i16::from(rgb[1])).abs() <= tol
            && (i16::from(raw[p + 2]) - i16::from(rgb[2])).abs() <= tol
    };

    for y in 0..hu {
        for x in 0..wu {
            let start = y * wu + x;
            if visited[start] || !matches(start) {
                continue;
            }
            visited[start] = true;
            queue.push_back((x, y));

            let mut min_x = x;
            let mut max_x = x;
            let mut min_y = y;
            let mut max_y = y;
            let mut sum_x: u64 = 0;
            let mut sum_y: u64 = 0;
            let mut area: usize = 0;

            while let Some((px, py)) = queue.pop_front() {
                area += 1;
                sum_x += px as u64;
                sum_y += py as u64;
                min_x = min_x.min(px);
                max_x = max_x.max(px);
                min_y = min_y.min(py);
                max_y = max_y.max(py);

                let neighbors = [
                    (px.wrapping_sub(1), py, px > 0),
                    (px + 1, py, px + 1 < wu),
                    (px, py.wrapping_sub(1), py > 0),
                    (px, py + 1, py + 1 < hu),
                ];
                for (nx, ny, ok) in neighbors {
                    if !ok {
                        continue;
                    }
                    let nidx = ny * wu + nx;
                    if !visited[nidx] && matches(nidx) {
                        visited[nidx] = true;
                        queue.push_back((nx, ny));
                    }
                }
            }

            if area >= min_px && area <= max_px {
                out.push(Detection {
                    x: min_x as u32,
                    y: min_y as u32,
                    width: (max_x - min_x + 1) as u32,
                    height: (max_y - min_y + 1) as u32,
                    cx: sum_x as f64 / area as f64,
                    cy: sum_y as f64 / area as f64,
                    area,
                    score: 1.0,
                });
            }
        }
    }

    out.sort_by_key(|a| std::cmp::Reverse(a.area));
    out
}

/// Find occurrences of `needle` inside `haystack` using normalized
/// cross-correlation (NCC) with coarse-to-fine search and greedy NMS.
pub fn find_template(
    haystack: &RgbaImage,
    needle: &RgbaImage,
    threshold: f64,
    max_results: usize,
) -> Result<Vec<Detection>> {
    let (hw, hh) = haystack.dimensions();
    let (nw, nh) = needle.dimensions();
    if nw == 0 || nh == 0 {
        return Err(Error::BadArguments {
            message: "template image is empty".to_string(),
        });
    }
    if nw > hw || nh > hh || max_results == 0 {
        return Ok(Vec::new());
    }

    let h_gray = to_gray(haystack);
    let n_gray = to_gray(needle);
    let n_count = (nw * nh) as f32;
    let n_mean = n_gray.iter().copied().sum::<f32>() / n_count;
    let mut n_zm = Vec::with_capacity(n_gray.len());
    let mut n_norm_sq = 0.0f64;
    for &v in &n_gray {
        let d = v - n_mean;
        n_zm.push(d);
        n_norm_sq += f64::from(d) * f64::from(d);
    }
    let n_norm = n_norm_sq.sqrt();
    if n_norm < 1e-6 {
        return Err(Error::BadArguments {
            message: "template image has zero variance (solid color); use --color instead".into(),
        });
    }

    let max_x = (hw - nw) as usize;
    let max_y = (hh - nh) as usize;
    let stride = if hw > 128 && hh > 128 { 2 } else { 1 };
    let coarse_thresh = (threshold - 0.1).max(-1.0);

    let hw_u = hw as usize;
    let nw_u = nw as usize;
    let nh_u = nh as usize;

    let ncc_at = |ox: usize, oy: usize| -> f64 {
        let mut sum = 0.0f64;
        for ny in 0..nh_u {
            let row = (oy + ny) * hw_u + ox;
            for nx in 0..nw_u {
                sum += f64::from(h_gray[row + nx]);
            }
        }
        let h_mean = sum / f64::from(n_count);
        let mut num = 0.0f64;
        let mut h_norm_sq = 0.0f64;
        for ny in 0..nh_u {
            let h_row = (oy + ny) * hw_u + ox;
            let n_row = ny * nw_u;
            for nx in 0..nw_u {
                let hd = f64::from(h_gray[h_row + nx]) - h_mean;
                let nd = f64::from(n_zm[n_row + nx]);
                num += hd * nd;
                h_norm_sq += hd * hd;
            }
        }
        let denom = h_norm_sq.sqrt() * n_norm;
        if denom < 1e-6 {
            0.0
        } else {
            num / denom
        }
    };

    let mut candidates: Vec<(usize, usize, f64)> = Vec::new();
    let mut y = 0usize;
    while y <= max_y {
        let mut x = 0usize;
        while x <= max_x {
            let score = ncc_at(x, y);
            if stride == 1 {
                if score >= threshold {
                    candidates.push((x, y, score));
                }
            } else if score >= coarse_thresh {
                let mut best = (x, y, score);
                let y0 = y.saturating_sub(1);
                let y1 = (y + 1).min(max_y);
                let x0 = x.saturating_sub(1);
                let x1 = (x + 1).min(max_x);
                for ry in y0..=y1 {
                    for rx in x0..=x1 {
                        let rs = ncc_at(rx, ry);
                        if rs > best.2 {
                            best = (rx, ry, rs);
                        }
                    }
                }
                if best.2 >= threshold {
                    candidates.push(best);
                }
            }
            x += stride;
        }
        y += stride;
    }

    candidates.sort_by(|a, b| b.2.total_cmp(&a.2));

    let half_w = f64::from(nw) * 0.5;
    let half_h = f64::from(nh) * 0.5;
    let area = (nw * nh) as usize;
    let mut kept: Vec<Detection> = Vec::new();

    for (x, y, score) in candidates {
        let cx = x as f64 + half_w;
        let cy = y as f64 + half_h;
        let overlaps = kept
            .iter()
            .any(|d| (d.cx - cx).abs() < half_w && (d.cy - cy).abs() < half_h);
        if overlaps {
            continue;
        }
        kept.push(Detection {
            x: x as u32,
            y: y as u32,
            width: nw,
            height: nh,
            cx,
            cy,
            area,
            score,
        });
        if kept.len() >= max_results {
            break;
        }
    }

    Ok(kept)
}

fn to_gray(img: &RgbaImage) -> Vec<f32> {
    let raw = img.as_raw();
    let mut out = Vec::with_capacity(raw.len() / 4);
    for px in raw.as_chunks::<4>().0 {
        out.push(0.299 * f32::from(px[0]) + 0.587 * f32::from(px[1]) + 0.114 * f32::from(px[2]));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use image::Rgba;

    #[test]
    fn parse_hex_color_variants() {
        assert_eq!(parse_hex_color("#ff00aa").unwrap(), [0xff, 0x00, 0xaa]);
        assert_eq!(parse_hex_color("00FF11").unwrap(), [0x00, 0xff, 0x11]);
        assert_eq!(parse_hex_color("  #123456 ").unwrap(), [0x12, 0x34, 0x56]);
        assert!(parse_hex_color("#12345").is_err());
        assert!(parse_hex_color("zzzzzz").is_err());
    }

    #[test]
    fn find_color_detects_sorted_blobs_with_tolerance_and_bounds() {
        let mut img = RgbaImage::from_pixel(20, 20, Rgba([0, 0, 0, 255]));
        // Blob 1: 3x3 = 9 px around (2..5, 2..5) with slight tolerance offset.
        for y in 2..5 {
            for x in 2..5 {
                img.put_pixel(x, y, Rgba([250, 5, 5, 255]));
            }
        }
        // Blob 2: 2x2 = 4 px around (12..14, 10..12) exact red.
        for y in 10..12 {
            for x in 12..14 {
                img.put_pixel(x, y, Rgba([255, 0, 0, 255]));
            }
        }
        // Noise pixel (1 px, filtered out by min_px = 3).
        img.put_pixel(18, 18, Rgba([255, 0, 0, 255]));

        let hits = find_color(&img, [255, 0, 0], 10, 3, 100);
        assert_eq!(hits.len(), 2);
        assert_eq!(hits[0].area, 9);
        assert_eq!(
            (hits[0].x, hits[0].y, hits[0].width, hits[0].height),
            (2, 2, 3, 3)
        );
        assert!((hits[0].cx - 3.0).abs() < 1e-6);
        assert!((hits[0].cy - 3.0).abs() < 1e-6);
        assert_eq!(hits[1].area, 4);
        assert!((hits[1].cx - 12.5).abs() < 1e-6);
        assert!((hits[1].cy - 10.5).abs() < 1e-6);

        // Max filter drops the 9-px blob.
        let small = find_color(&img, [255, 0, 0], 10, 3, 5);
        assert_eq!(small.len(), 1);
        assert_eq!(small[0].area, 4);
    }

    fn make_pattern_needle() -> RgbaImage {
        let mut needle = RgbaImage::new(8, 8);
        for y in 0..8 {
            for x in 0..8 {
                let v = (((x * 37 + y * 73) ^ (x * y * 13)) % 256) as u8;
                needle.put_pixel(x, y, Rgba([v, v.wrapping_mul(3), 255 - v, 255]));
            }
        }
        needle
    }

    fn blit(dst: &mut RgbaImage, src: &RgbaImage, ox: u32, oy: u32) {
        for y in 0..src.height() {
            for x in 0..src.width() {
                dst.put_pixel(ox + x, oy + y, *src.get_pixel(x, y));
            }
        }
    }

    #[test]
    fn find_template_exact_shifted_and_nms() {
        let needle = make_pattern_needle();
        let mut haystack = RgbaImage::from_pixel(64, 64, Rgba([20, 40, 60, 255]));
        blit(&mut haystack, &needle, 10, 15);
        blit(&mut haystack, &needle, 40, 30);

        let hits = find_template(&haystack, &needle, 0.95, 5).unwrap();
        assert_eq!(hits.len(), 2);
        let mut coords: Vec<(u32, u32)> = hits.iter().map(|d| (d.x, d.y)).collect();
        coords.sort_unstable();
        assert_eq!(coords, vec![(10, 15), (40, 30)]);
        assert!(hits[0].score > 0.99);

        // High threshold on blank image yields zero hits.
        let blank = RgbaImage::from_pixel(32, 32, Rgba([10, 20, 30, 255]));
        let none = find_template(&blank, &needle, 0.8, 5).unwrap();
        assert!(none.is_empty());
    }
}

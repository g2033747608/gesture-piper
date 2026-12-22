/** Static hand shape from the 21 MediaPipe landmarks, ported from
 * gesture-system collection/common/web/hand-shape.js (2026-12-03 "10 gestures").
 * Thresholds live in config/control.json `gesture.shape_*`; all are ratios of
 * the hand's own palm width, so they hold for world (metres) or image pixels. */
import {GESTURE} from './control-config.js';

const finitePoints = (a) => Array.isArray(a) && a.length === 21 && a.every(p => Array.isArray(p) && p.length === 3 && p.every(Number.isFinite));

// Four fingers in index-to-little order. The pair selects thumb tucked / spread.
const shapeByFingers = {
  "0000": ["fist", "like"],
  "1000": ["one", "Unknown"],
  "1100": ["two", "three2"],
  "1110": ["three", "Unknown"],
  "1111": ["four", "palm"],
  "1001": ["rock", "ILoveYou"],
};

export const HAND_SHAPES = Object.freeze(
  [...new Set(Object.values(shapeByFingers).flat())].filter(shape => shape !== "Unknown"),
);

/** Return the measurements that decide the label, including on ambiguous frames. */
export function explainHandShape(image, world, width, height, parameters = {}) {
  const p = {...GESTURE, ...parameters};
  const result = {
    shape: "Unknown", source: "none", palm_width: null, pattern: null,
    fingers: {}, thumb: null, reason: "invalid_landmarks",
  };
  let hand;
  if (finitePoints(world)) {
    hand = world;
    result.source = "world";
  } else if (finitePoints(image) && width > 0 && height > 0) {
    hand = image.map(([x, y, z]) => [x * width, y * height, z * width]);
    result.source = "image";
  } else {
    return result;
  }
  const offset = (a, b) => hand[a].map((value, axis) => value - hand[b][axis]);
  const distance = (a, b) => Math.hypot(...offset(a, b));
  const palmWidth = distance(5, 17);
  result.palm_width = palmWidth;
  if (!palmWidth) {
    result.reason = "zero_palm_width";
    return result;
  }

  result.pattern = "";
  for (const [name, base] of Object.entries({index: 5, middle: 9, ring: 13, little: 17})) {
    const pip = base + 1, dip = base + 2, tip = base + 3;
    const segments = [distance(base, pip), distance(pip, dip), distance(dip, tip)];
    const length = segments[0] + segments[1] + segments[2];
    const straightness = length > 0 ? distance(base, tip) / length : null;
    const reach = (distance(0, tip) - distance(0, pip)) / palmWidth;
    let state = "uncertain";
    if (segments.includes(0)) state = "invalid";
    else if (straightness >= p.shape_extended_straightness_min && reach >= p.shape_extended_reach_min) state = "extended";
    else if (straightness <= p.shape_flexed_straightness_max || reach <= p.shape_flexed_reach_max) state = "flexed";
    result.fingers[name] = {straightness, reach, state};
    result.pattern += state === "extended" ? "1" : state === "flexed" ? "0" : "?";
  }

  // A spread thumb sticks out past the index knuckle along the palm's width.
  const palmAxis = offset(5, 17);
  const thumbOffset = offset(4, 5);
  const spread = thumbOffset.reduce((sum, value, i) => sum + value * palmAxis[i], 0)
    / (palmWidth * palmWidth);
  const thumbReach = distance(4, 5) / palmWidth;
  const thumbTipDistance = distance(4, 2);
  const thumbBaseToJoint = distance(2, 3), thumbJointToTip = distance(3, 4);
  const thumbLength = thumbBaseToJoint + thumbJointToTip;
  result.thumb = {spread, reach: thumbReach, straightness: thumbLength > 0 ? thumbTipDistance / thumbLength : null};

  const shapes = shapeByFingers[result.pattern];
  if (!shapes) {
    result.reason = result.pattern.includes("?") ? "undetermined_finger" : "unmapped_finger_pattern";
  } else if (result.pattern === "0000") {
    // A tucked thumb can cross several fingers. Measure proximity to the folded
    // fingers, so a thumbs-up can point in any direction relative to the camera.
    const foldedKnuckles = [6, 10, 14, 18];
    const clearance = point => Math.min(...foldedKnuckles.map(k => distance(point, k))) / palmWidth;
    const tipClearance = clearance(4), jointClearance = clearance(3);
    result.thumb.tip_knuckle_clearance = tipClearance;
    result.thumb.joint_knuckle_clearance = jointClearance;
    if (thumbBaseToJoint > 0 && thumbJointToTip > 0) {
      if (tipClearance <= p.shape_fist_thumb_clearance_max) result.shape = "fist";
      else if (tipClearance >= p.shape_like_thumb_clearance_min && tipClearance > jointClearance
        && result.thumb.straightness >= p.shape_like_thumb_straightness_min) {
        result.shape = "like";
      }
    }
    result.reason = result.shape === "Unknown" ? "thumb_knuckle_clearance_or_extension" : "matched";
  } else if (spread >= p.shape_thumb_spread_min || spread <= p.shape_thumb_tucked_max) {
    result.shape = spread >= p.shape_thumb_spread_min ? shapes[1] : shapes[0];
    result.reason = result.shape === "Unknown" ? "unmapped_thumb_pose" : "matched";
  } else {
    result.reason = "thumb_spread_between_thresholds";
  }
  return result;
}

export function classifyHandShape(image, world, width, height, parameters = {}) {
  return explainHandShape(image, world, width, height, parameters).shape;
}

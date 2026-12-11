/** Map one trusted hand to the wire mode. A geometric `shape` (see
 * hand-shape.js) decides alone; hands without one keep the MediaPipe score
 * gates from config/control.json, which the Paper A parity test still covers. */
const LEGACY_RULES = {ILoveYou: ['XY_HOLD', 'motion_score_min'], Closed_Fist: ['Z_CLOSE', 'close_score_min'], Open_Palm: ['Z_OPEN', 'open_score_min']};

export function gestureMode(hand, p) {
  if (hand.shape !== undefined) {
    if (hand.shape === 'ILoveYou') return 'XY_HOLD';
    if (hand.shape === 'palm') return 'Z_OPEN';
    if (hand.shape === 'fist') return 'Z_CLOSE';
    return 'HOLD';
  }
  const rule = LEGACY_RULES[hand.gesture];
  return rule && hand.gesture_score >= p[rule[1]] ? rule[0] : 'HOLD';
}

/** After palm binding, only an explicit XY or fist gesture starts control. */
export function releasesBindingGuard(mode) {
  return mode === 'XY_HOLD' || mode === 'Z_CLOSE';
}

export function isBindingPalm(hand, p) {
  return hand.shape !== undefined ? hand.shape === 'palm'
    : hand.gesture === 'Open_Palm' && hand.gesture_score >= p.binding_score_min;
}

export function isXyGesture(hand, p) {
  return hand.shape !== undefined ? hand.shape === 'ILoveYou'
    : hand.gesture === 'ILoveYou' && hand.gesture_score >= p.motion_score_min;
}

/** A briefly unreadable XY hand may wait one short window instead of stopping.
 * A recognised non-XY shape (rock included) is a real change, never "uncertain". */
export function isUncertainGesture(hand, p) {
  if (hand.shape !== undefined) return hand.shape === 'Unknown';
  return hand.gesture === 'None' || hand.gesture === 'Unknown' ||
    hand.gesture === 'ILoveYou' && hand.gesture_score < p.motion_score_min;
}

export const SHAPE_LABELS = Object.freeze({
  palm: '张掌', fist: '握拳', ILoveYou: '🤟 ILoveYou', rock: 'rock（暂停）', like: '竖拇指',
  one: '数字1', two: '数字2', three: '数字3', three2: '数字3（拇指）', four: '数字4', Unknown: '未识别手形',
});

export function handGestureText(hand) {
  if (!hand) return '未检测';
  if (hand.shape !== undefined) return SHAPE_LABELS[hand.shape] ?? hand.shape;
  return hand.gesture || '未检测';
}

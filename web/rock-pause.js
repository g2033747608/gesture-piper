import {HAND_SHAPES} from './hand-shape.js';
import {GESTURE} from './control-config.js';

/** Rock (index + little extended, thumb tucked) latches a pause; any other
 * recognised shape held for the same window resumes it with a fresh wrist
 * anchor. Ported from gesture-system rock-pause.js; timing comes from
 * config/control.json `gesture.rock_confirm_ms` / `rock_max_gap_ms`.
 * One instance per hand. Events use capture time; a pause interval is [start, end).
 * `parameters` is read on every update: the page builds its engine before the
 * server config arrives and fills the same object afterwards. */
export class RockPause {
  constructor(controlShapes = ['fist', 'palm', 'ILoveYou'], parameters = GESTURE) {
    this.controls = new Set(controlShapes);
    this.parameters = parameters;
    this.paused = false;
    this.timedShape = null;
    this.since = 0;
    this.lastTime = null;
  }

  breakContinuity() {
    this.timedShape = null;
  }

  update(shape, captureMs) {
    const {rock_confirm_ms: confirmMs, rock_max_gap_ms: maxGapMs} = this.parameters;
    if (!(confirmMs > 0) || !(maxGapMs > 0)) throw new RangeError('rock pause timing is not configured');
    if (!Number.isFinite(captureMs) || (this.lastTime !== null && captureMs <= this.lastTime)) {
      throw new RangeError('Expected increasing hand capture timestamps in milliseconds');
    }
    // A camera stall breaks continuity; normal samples at 10 Hz still count.
    if (this.lastTime !== null && captureMs - this.lastTime > maxGapMs) this.timedShape = null;
    this.lastTime = captureMs;

    const mayResume = shape !== 'rock' && HAND_SHAPES.includes(shape);
    const control = mayResume && this.controls.has(shape);
    let timed = null;
    if (!this.paused && shape === 'rock') timed = shape;
    if (this.paused && mayResume) timed = shape;
    if (timed !== this.timedShape) {
      this.timedShape = timed;
      this.since = captureMs;
    }

    let event = null;
    let reanchor = false;
    if (timed !== null && captureMs - this.since >= confirmMs) {
      if (this.paused) {
        this.paused = false;
        reanchor = true;
        event = {type: 'end', at: captureMs};
      } else {
        this.paused = true;
        event = {type: 'start', at: this.since};
      }
      this.timedShape = null;
    }
    return {paused: this.paused, hold: this.paused || !control || reanchor, reanchor, event};
  }
}

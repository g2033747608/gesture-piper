const modes = new Map([
  ["ILoveYou", "xy"], ["Open_Palm", "z"], ["Thumb_Up", "open"], ["Thumb_Down", "close"],
]);

export class GestureIntent {
  reset() {
    this.hand = null;
    this.mode = null;
    this.wrist = null;
    this.latched = false;
    this.last = null;
  }

  update(result, now) {
    const hold = {mode: "hold"};
    const gesture = result.gestures[0]?.[0];
    const hand = result.handedness[0]?.[0];
    const wrist = result.landmarks[0]?.[0];
    if (result.landmarks.length !== 1 || !wrist || !hand || hand.score < 0.8 ||
        !gesture || gesture.score < 0.75 || !modes.has(gesture.categoryName)) {
      this.reset();
      return hold;
    }
    const mode = modes.get(gesture.categoryName);
    if (this.hand !== hand.categoryName || this.mode !== mode || now - this.last > 300) {
      this.hand = hand.categoryName;
      this.mode = mode;
      this.since = now;
      this.wrist = null;
      this.latched = false;
    }
    this.last = now;
    if (now - this.since < 200) return hold;
    if (mode === "open" || mode === "close") {
      if (this.latched) return hold;
      this.latched = true;
      return {mode};
    }
    const previous = this.wrist;
    this.wrist = wrist;
    if (!previous) return hold;
    return {mode, wrist_delta_image_xy: [wrist.x - previous.x, wrist.y - previous.y]};
  }
}

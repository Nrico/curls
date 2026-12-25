const APP = {
  name: "Curls", fetching: "Waking him up", writing: "Moving him in", done: "He should be standing there, looking around.",
  cheer: () => pick("cheer"),
  progress(bar, pct) {                                // a curl that winds up
    if (!bar.firstChild) { let d = "M6 34"; for (let i = 0; i <= 360; i++) { const a = i / 360 * 9 * 2 * Math.PI - Math.PI / 2; d += `L${(14 + i * .98 + Math.cos(a) * 17).toFixed(1)} ${(27 - Math.sin(a) * 17).toFixed(1)}`; }
      bar.innerHTML = `<svg viewBox="0 0 390 54" aria-hidden="true"><path d="${d}" fill="none" stroke="#ffffff40" stroke-width="6" stroke-linejoin="round"/><path d="${d}" fill="none" stroke="#fff" stroke-width="6" stroke-linejoin="round" pathLength="100" stroke-dasharray="100 200"/></svg>`; }
    bar.querySelectorAll("path")[1].style.strokeDashoffset = 100 - pct;
  },
};
// name on the page, clip, page color (the board tints his backdrop by mood too)
const FACES = { neutral: ["Neutral", "#c9ccd3"], happy: ["Happy", "#ffd23c"], joy: ["Overjoyed", "#7fdc6e"], grin: ["Grinning", "#ff9d5c"], surprised: ["Surprised", "#8fd6f5"], angry: ["Angry", "#b3202c", 1], sad: ["Sad", "#54708f", 1], scared: ["Scared", "#4b3a78", 1],
  skeptical: ["Skeptical", "#d9b98a"], smug: ["Smug", "#ff8fb8"], disgust: ["Disgusted", "#a8b545"], sleepy: ["Sleepy", "#34406b", 1], mischief: ["Up to something", "#e2563f", 1], thinking: ["Thinking", "#9ad9c4"], yawn: ["Yawning", "#6b5a8c", 1] };
const MOVES = { sway: ["Sway", "#c9ccd3"], look: ["Look around", "#9ad9c4"], wave: ["Wave", "#ffd23c"], stretch: ["Stretch", "#ff9d5c"], shrug: ["Shrug", "#d9b98a"], hop: ["Hop", "#7fdc6e"], cheer: ["Cheer", "#ff8fb8"], startle: ["Startle", "#8fd6f5"], sulk: ["Sulk", "#54708f", 1], tap: ["Tap a foot", "#e2563f", 1], think: ["Think", "#9ad9c4"], dance: ["Dance", "#ffd23c"] };
const face = el("img", { alt: "Curls on the board’s screen" });
let faceAt = 0, moveAt = 1, now = "";
const screen = makeBoard($("board"), { pcb: "#fff", onButton: (i, down) => {     // tap for a move, a face, or a close look, like the board
  if (!down) return; if (i === 0) pick(Object.keys(MOVES)[moveAt++ % 12]); else if (i === 1) pick(Object.keys(FACES)[++faceAt % 15]); else pick(now in FACES ? "sway" : "happy"); } });
screen.append(face);
function pick(k) {
  now = k; const [, bg, dark] = FACES[k] || MOVES[k]; face.src = `clips/${k}.webp`; document.body.style.setProperty("--bg", bg); document.body.classList.toggle("dark", !!dark);
  document.querySelectorAll("#choose button").forEach(b => { b.classList.toggle("on", b.dataset.k === k); b.setAttribute("aria-pressed", b.dataset.k === k); });
}
for (const [id, set] of [["faces", FACES], ["moves", MOVES]]) for (const k in set) { const b = el("button", { type: "button", textContent: set[k][0], onclick: () => pick(k) }); b.dataset.k = k; $(id).append(el("li", {}, b)); }
pick("wave");


// Use the same pen artwork for the color picker, drawing cursor, and queue animation.
export function penImage(color) {
  const svg = `<svg xmlns="http://www.w3.org/2000/svg" width="36" height="36" viewBox="0 0 36 36"><g transform="rotate(22 18 18)" stroke="${color}" stroke-width="2.2" stroke-linejoin="round"><path fill="white" d="M13 12 17 4q1-2 2 0l4 8v17q0 3-3 3h-4q-3 0-3-3z"/><path fill="${color}" d="M13 17h10v8H13z"/></g></svg>`
  return "data:image/svg+xml;charset=utf-8," + encodeURIComponent(svg)
}

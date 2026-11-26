import { describe, expect, it } from "vitest";
import { rotatedBounds } from "./mapRender";

describe("rotatedBounds", () => {
  it("is the drawing itself when not turned", () => {
    expect(rotatedBounds(300, 200, 0)).toEqual({ width: 300, height: 200 });
  });

  it("swaps width and height at 90 degrees", () => {
    expect(rotatedBounds(300, 200, Math.PI / 2)).toEqual({ width: 200, height: 300 });
  });

  it("grows a little for a few degrees, enough to hold every corner", () => {
    const t = (3 * Math.PI) / 180;
    const b = rotatedBounds(400, 600, t);
    expect(b.width).toBe(Math.ceil(400 * Math.cos(t) + 600 * Math.sin(t)));
    expect(b.height).toBe(Math.ceil(400 * Math.sin(t) + 600 * Math.cos(t)));
    expect(rotatedBounds(400, 600, -t)).toEqual(b);
  });
});

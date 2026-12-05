/* eslint-disable @typescript-eslint/no-unused-expressions */
import { describe, it, expect } from "vitest";

import { Vec2 } from "../../../common/Vec2";
import { CircleShape } from "../../../collision/shape/CircleShape";
import { World } from "../../World";
import { WinchJoint } from "../WinchJoint";

describe("two-dynamic winch", () => {
  it("does not blow up with two dynamic bodies", () => {
    const world = new World(new Vec2(0, -10));
    const a = world.createBody({ type: "dynamic", position: new Vec2(0, 5) });
    a.createFixture(new CircleShape(0.2), 1);
    const b = world.createBody({ type: "dynamic", position: new Vec2(0, 2) });
    b.createFixture(new CircleShape(0.2), 1);
    const winch = new WinchJoint({
      bodyA: a,
      bodyB: b,
      localAnchorA: new Vec2(0, 0),
      localAnchorB: new Vec2(0, 0),
      maxLength: 4,
      pullRate: 0.6,
    });
    world.createJoint(winch);
    for (let i = 0; i < 60; i++) world.step(1 / 60);
    const d = Vec2.distance(winch.getAnchorA(), winch.getAnchorB());
    expect(Number.isFinite(a.getPosition().y)).be.true;
    expect(Number.isFinite(b.getPosition().y)).be.true;
    expect(d).be.lessThan(winch.getMaxLength() + 0.01);
    expect(d).be.greaterThan(0);
  });
});

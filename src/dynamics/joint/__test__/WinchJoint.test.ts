/* eslint-disable @typescript-eslint/no-unused-expressions */
import { describe, it, expect } from "vitest";

import { Vec2 } from "../../../common/Vec2";
import { BoxShape } from "../../../collision/shape/BoxShape";
import { World } from "../../World";
import { Serializer } from "../../../serializer/index";

import schema from "../../../serializer/schema.json";
import Ajv from "ajv";

import { WinchJoint } from "../WinchJoint";

const EPS = 1e-9;

// Hook (static, no fixture) at (0, 6), box (dynamic, half extents 0.3, density
// 1, friction 0) starting with its center at (0, 2). The rope runs from the
// hook to the midpoint of the box's top edge and is 4 units long initially.
function makeWorld(pullRate: number) {
  const world = new World(new Vec2(0, -10));

  const hook = world.createBody({ type: "static", position: new Vec2(0, 6) });

  const box = world.createBody({ type: "dynamic", position: new Vec2(0, 2) });
  box.createFixture(new BoxShape(0.3, 0.3), { density: 1, friction: 0 });

  const winch = new WinchJoint({
    bodyA: hook,
    bodyB: box,
    localAnchorA: new Vec2(0, 0),
    localAnchorB: new Vec2(0, 0.3),
    maxLength: 4,
    pullRate,
  });
  world.createJoint(winch);

  return { world, hook, box, winch };
}

// The pull-in rate is a per-second quantity handled by the joint itself; each
// beat changes the rope length by rate * dt, recorded on the start-of-beat
// length, so the first beat keeps the initial length.
function beat(world: World): void {
  world.step(1 / 60);
}

describe("WinchJoint", function (): void {
  it("matches the setup: mass 0.36, rope 4 long", function (): void {
    const { box, winch } = makeWorld(0);
    expect(box.getMass()).closeTo(0.36, EPS);
    expect(winch.getMaxLength()).closeTo(4, EPS);
    expect(winch.getPullRate()).closeTo(0, EPS);
  });

  it("pulls the box up past its start height and keeps it awake", function (): void {
    const { world, box, winch } = makeWorld(0.6);

    for (let i = 1; i <= 30; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(3.71, EPS);
    expect(box.getPosition().y).closeTo(1.99, 1e-3);
    expect(box.isAwake()).be.true;

    for (let i = 31; i <= 31; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(3.7, EPS);
    expect(box.getPosition().y).closeTo(2, 1e-3);
    // the box must not fall asleep just as it reaches the start height
    expect(box.isAwake()).be.true;

    for (let i = 32; i <= 40; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(3.61, EPS);
    expect(box.getPosition().y).closeTo(2.09, 1e-3);
    expect(box.getLinearVelocity().y).closeTo(0, 1e-9);
    expect(box.isAwake()).be.true;

    for (let i = 41; i <= 60; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(3.41, EPS);
    expect(box.getPosition().y).closeTo(2.29, 1e-3);
    expect(box.isAwake()).be.true;

    for (let i = 61; i <= 120; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(2.81, EPS);
    expect(box.getPosition().y).closeTo(2.89, 1e-3);
    expect(box.getLinearVelocity().y).closeTo(0, 1e-9);
    expect(box.isAwake()).be.true;
  });

  it("keeps the first beat at length 4 and the box in free fall to 1.7", function (): void {
    const { world, box, winch } = makeWorld(0.6);
    beat(world);
    expect(winch.getMaxLength()).closeTo(4, EPS);
    expect(box.getPosition().y).closeTo(1.7, 1e-3);
    expect(box.getLinearVelocity().x).closeTo(0, EPS);
    expect(box.getPosition().x).closeTo(0, EPS);
  });

  it("lets the box sleep at 1.7 when the winch is stopped", function (): void {
    const { world, box, winch } = makeWorld(0);

    for (let i = 0; i < 60; i++) beat(world);

    expect(winch.getMaxLength()).closeTo(4, EPS);
    expect(box.getPosition().y).closeTo(1.7, 1e-3);
    expect(box.getLinearVelocity().x).closeTo(0, EPS);
    expect(box.getLinearVelocity().y).closeTo(0, EPS);
    expect(box.isAwake()).be.false;
  });

  it("pays the rope out and the box drops while staying awake", function (): void {
    const { world, box, winch } = makeWorld(-0.3);

    for (let i = 0; i < 20; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(4.095, EPS);
    expect(box.getPosition().y).closeTo(1.605, 1e-3);
    expect(box.getLinearVelocity().y).closeTo(0, EPS);

    for (let i = 0; i < 20; i++) beat(world);
    expect(winch.getMaxLength()).closeTo(4.195, EPS);
    expect(box.getPosition().y).closeTo(1.505, 1e-3);
    // paying out, the box follows the lengthening rope without building up
    // velocity and it never settles or sleeps
    expect(box.getLinearVelocity().y).closeTo(0, EPS);
    expect(box.isAwake()).be.true;
  });

  it("keeps the per-second pull rate when the beat length changes", function (): void {
    const dt = 1 / 30;
    const { world, box, winch } = makeWorld(0.6);

    for (let i = 0; i < 20; i++) world.step(dt);
    // 0.6 per second over 20 beats of 1/30 s shortens the rope by 0.38
    expect(winch.getMaxLength()).closeTo(3.62, EPS);
    expect(box.getPosition().y).closeTo(2.08, 1e-3);
    expect(box.getLinearVelocity().y).closeTo(0, EPS);
    expect(box.isAwake()).be.true;

    for (let i = 0; i < 20; i++) world.step(dt);
    expect(winch.getMaxLength()).closeTo(3.22, EPS);
    expect(box.getPosition().y).closeTo(2.48, 1e-3);
    expect(box.getLinearVelocity().y).closeTo(0, EPS);
    expect(box.isAwake()).be.true;
  });

  it("round-trips a work order written at the end of beat 30", function (): void {
    const sim = makeWorld(0.6);
    for (let i = 0; i < 30; i++) beat(sim.world);
    expect(sim.winch.getMaxLength()).closeTo(3.71, EPS);
    expect(sim.box.getPosition().y).closeTo(1.99, 1e-3);

    const ticket = Serializer.toJson(sim.world);

    // the work order carries the pull-in rate and the current rope length
    const jointData = ticket.find((entry: any) => entry.type === WinchJoint.TYPE) as any;
    expect(jointData.pullRate).closeTo(0.6, EPS);
    expect(jointData.maxLength).closeTo(3.71, EPS);
    expect(jointData.userData).be.undefined;
    expect((ticket.find((entry: any) => entry.type === "static") as any).userData).be.undefined;
    expect((ticket.find((entry: any) => entry.type === "dynamic") as any).userData).be.undefined;

    const restored = Serializer.fromJson(ticket);
    const restoredBox = restored.getBodyList()!;
    const restoredWinch = restored.getJointList() as WinchJoint;
    expect(restoredBox.isDynamic()).be.true;
    expect(restoredWinch).instanceOf(WinchJoint);
    expect(restoredWinch.getPullRate()).closeTo(0.6, EPS);
    expect(restoredWinch.getMaxLength()).closeTo(3.71, EPS);
    expect(restoredBox.getMass()).closeTo(0.36, EPS);

    // re-serializing the freshly restored world yields the same work order
    expect(Serializer.toJson(restored)).to.deep.equal(ticket);

    for (let i = 0; i < 30; i++) restored.step(1 / 60);
    expect(restoredWinch.getMaxLength()).closeTo(3.41, EPS);
    expect(restoredBox.getPosition().y).closeTo(2.29, 1e-3);
    expect(restoredBox.isAwake()).be.true;
  });

  it("round-trips a work order written before any pulling", function (): void {
    const sim = makeWorld(0.6);
    const ticket = Serializer.toJson(sim.world);
    const restored = Serializer.fromJson(ticket);

    const restoredBox = restored.getBodyList()!;
    const restoredWinch = restored.getJointList() as WinchJoint;
    expect(restoredBox.isDynamic()).be.true;

    for (let i = 0; i < 30; i++) restored.step(1 / 60);
    expect(restoredWinch.getMaxLength()).closeTo(3.71, EPS);
    expect(restoredBox.getPosition().y).closeTo(1.99, 1e-3);
    expect(restoredBox.isAwake()).be.true;
  });

  it("produces a work order the archive validator accepts", function (): void {
    const ajv = new Ajv();
    const validate = ajv.compile(schema);

    const { world } = makeWorld(0.6);
    world.step(1 / 60);
    const ticket = Serializer.toJson(world);

    const valid = validate(ticket);
    expect(valid, valid ? "" : JSON.stringify(validate.errors)).be.true;
  });
});

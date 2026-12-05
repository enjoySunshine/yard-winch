/*
 * Planck.js
 *
 * Copyright (c) Erin Catto, Ali Shakiri
 *
 * This source code is licensed under the MIT license found in the
 * LICENSE file in the root directory of this source tree.
 */

import { options } from "../../util/options";
import { SettingsInternal as Settings } from "../../Settings";
import { Vec2, Vec2Value } from "../../common/Vec2";
import { Rot } from "../../common/Rot";
import { Joint, JointOpt, JointDef } from "../Joint";
import { Body } from "../Body";
import { TimeStep } from "../Solver";

/** @internal */ const _CONSTRUCTOR_FACTORY = typeof CONSTRUCTOR_FACTORY === "undefined" ? false : CONSTRUCTOR_FACTORY;
/** @internal */ const math_min = Math.min;
/** @internal */ const math_abs = Math.abs;

/** @internal */ enum LimitState {
  inactiveLimit = 0,
  atUpperLimit = 1,
  atLowerLimit = 2,
  equalLimits = 3,
}

/**
 * Winch joint definition. This requires two body anchor points, a rope length
 * and the rate at which the rope is pulled in. Note: by default the connected
 * objects will not collide. see collideConnected in JointDef.
 */
export interface WinchJointOpt extends JointOpt {
  /**
   * The maximum length of the rope.
   * Warning: this must be larger than linearSlop or the joint will have no effect.
   */
  maxLength?: number;
  /**
   * Rope pull-in rate in length units per second. A positive value pulls the
   * rope in (shortens it), zero keeps the length fixed and a negative value
   * pays the rope out (lengthens it).
   */
  pullRate?: number;
}

/**
 * Winch joint definition. This requires two body anchor points, a rope length
 * and the rate at which the rope is pulled in. Note: by default the connected
 * objects will not collide. see collideConnected in JointDef.
 */
export interface WinchJointDef extends JointDef, WinchJointOpt {
  /**
   * The local anchor point relative to bodyA's origin.
   */
  localAnchorA: Vec2Value;
  /**
   * The local anchor point relative to bodyB's origin.
   */
  localAnchorB: Vec2Value;
}

/** @internal */ const DEFAULTS = {
  maxLength: 0.0,
  pullRate: 0.0,
};

declare module "./WinchJoint" {
  /** @hidden @deprecated Use new keyword. */
  // @ts-expect-error
  function WinchJoint(def: WinchJointDef): WinchJoint;
  /** @hidden @deprecated Use new keyword. */
  // @ts-expect-error
  function WinchJoint(def: WinchJointOpt, bodyA: Body, bodyB: Body, anchor: Vec2Value): WinchJoint;
}

/**
 * A winch joint is a rope (a one-way maximum-distance constraint) whose length
 * changes over time at a constant pull-in rate. It never pushes the bodies
 * apart: while the rope is slack a hanging dynamic body drops until it takes
 * up the slack, and once the rope is taut it hangs from (or is hauled in by)
 * the winch.
 *
 * The pull-in rate is a per-second quantity. The rope length used during a
 * beat is the length recorded at the start of that beat, so the very first
 * beat keeps the initial rope length and the shortening is recorded for the
 * next beat.
 *
 * While hauling in a taut rope the winch moves the attached bodies through the
 * position solver rather than through their own velocity, so the bodies are
 * kept awake for as long as the winch is actively pulling them.
 */
// @ts-expect-error
export class WinchJoint extends Joint {
  static TYPE = "winch-joint" as const;

  /** @internal */ m_type: "winch-joint";
  /** @internal */ m_localAnchorA: Vec2;
  /** @internal */ m_localAnchorB: Vec2;

  /** @internal */ m_maxLength: number;
  /** @internal */ m_pullRate: number;
  /** @internal */ m_firstStep: boolean;

  /** @internal */ m_mass: number;
  /** @internal */ m_impulse: number;
  /** @internal */ m_length: number;
  /** @internal */ m_state: number; // TODO enum
  /**
   * The position solver runs several iterations per beat; the slack-rope
   * repositioning must only happen on the first one of each beat.
   * @internal
   */
  m_slackSolved: boolean;

  // Solver temp
  /** @internal */ m_u: Vec2;
  /** @internal */ m_rA: Vec2;
  /** @internal */ m_rB: Vec2;
  /** @internal */ m_localCenterA: Vec2;
  /** @internal */ m_localCenterB: Vec2;
  /** @internal */ m_invMassA: number;
  /** @internal */ m_invMassB: number;
  /** @internal */ m_invIA: number;
  /** @internal */ m_invIB: number;

  constructor(def: WinchJointDef);
  constructor(def: WinchJointOpt, bodyA: Body, bodyB: Body, anchor?: Vec2Value);
  constructor(def: WinchJointDef, bodyA?: Body, bodyB?: Body, anchor?: Vec2Value) {
    // @ts-ignore
    if (_CONSTRUCTOR_FACTORY && !(this instanceof WinchJoint)) {
      return new WinchJoint(def, bodyA, bodyB, anchor);
    }

    def = options(def, DEFAULTS);
    super(def, bodyA, bodyB);
    bodyA = this.m_bodyA;
    bodyB = this.m_bodyB;

    this.m_type = WinchJoint.TYPE;
    this.m_localAnchorA = Vec2.clone(anchor ? bodyA.getLocalPoint(anchor) : def.localAnchorA || Vec2.neo(-1.0, 0.0));
    this.m_localAnchorB = Vec2.clone(anchor ? bodyB.getLocalPoint(anchor) : def.localAnchorB || Vec2.neo(1.0, 0.0));

    this.m_maxLength = def.maxLength;
    this.m_pullRate = def.pullRate;
    this.m_firstStep = true;

    this.m_mass = 0.0;
    this.m_impulse = 0.0;
    this.m_length = 0.0;
    this.m_state = LimitState.inactiveLimit;
    this.m_slackSolved = false;

    // Limit:
    // C = norm(pB - pA) - L
    // u = (pB - pA) / norm(pB - pA)
    // Cdot = dot(u, vB + cross(wB, rB) - vA - cross(wA, rA))
    // J = [-u -cross(rA, u) u cross(rB, u)]
    // K = J * invM * JT
    // = invMassA + invIA * cross(rA, u)^2 + invMassB + invIB * cross(rB, u)^2
  }

  /** @hidden */
  _serialize(): object {
    return {
      type: this.m_type,
      bodyA: this.m_bodyA,
      bodyB: this.m_bodyB,
      collideConnected: this.m_collideConnected,

      localAnchorA: this.m_localAnchorA,
      localAnchorB: this.m_localAnchorB,
      maxLength: this.m_maxLength,
      pullRate: this.m_pullRate,
      // Whether the winch has already taken its first beat. A work order
      // written before any pulling keeps it false, so the loaded winch still
      // holds its initial rope length on its first restored beat.
      firstStep: this.m_firstStep,
    };
  }

  /** @hidden */
  static _deserialize(data: any, world: any, restore: any): WinchJoint {
    data = { ...data };
    data.bodyA = restore(Body, data.bodyA, world);
    data.bodyB = restore(Body, data.bodyB, world);
    const joint = new WinchJoint(data);
    if (typeof data.firstStep === "boolean") {
      joint.m_firstStep = data.firstStep;
    }
    return joint;
  }

  /** @hidden */
  _reset(def: Partial<WinchJointDef>): void {
    if (Number.isFinite(def.maxLength)) {
      this.m_maxLength = def.maxLength;
    }
    if (Number.isFinite(def.pullRate)) {
      this.m_pullRate = def.pullRate;
    }
  }

  /**
   * The local anchor point relative to bodyA's origin.
   */
  getLocalAnchorA(): Vec2 {
    return this.m_localAnchorA;
  }

  /**
   * The local anchor point relative to bodyB's origin.
   */
  getLocalAnchorB(): Vec2 {
    return this.m_localAnchorB;
  }

  /**
   * Set the maximum length of the rope.
   */
  setMaxLength(length: number): void {
    this.m_maxLength = length;
  }

  /**
   * Get the maximum length of the rope.
   */
  getMaxLength(): number {
    return this.m_maxLength;
  }

  /**
   * Set the rope pull-in rate in length units per second. A positive rate
   * pulls the rope in, a negative rate pays it out and zero stops the winch.
   */
  setPullRate(rate: number): void {
    this.m_pullRate = rate;
  }

  /**
   * Get the rope pull-in rate in length units per second.
   */
  getPullRate(): number {
    return this.m_pullRate;
  }

  getLimitState(): number {
    // TODO LimitState
    return this.m_state;
  }

  /**
   * Get the anchor point on bodyA in world coordinates.
   */
  getAnchorA(): Vec2 {
    return this.m_bodyA.getWorldPoint(this.m_localAnchorA);
  }

  /**
   * Get the anchor point on bodyB in world coordinates.
   */
  getAnchorB(): Vec2 {
    return this.m_bodyB.getWorldPoint(this.m_localAnchorB);
  }

  /**
   * Get the reaction force on bodyB at the joint anchor in Newtons.
   */
  getReactionForce(inv_dt: number): Vec2 {
    return Vec2.mulNumVec2(this.m_impulse, this.m_u).mul(inv_dt);
  }

  /**
   * Get the reaction torque on bodyB in N*m.
   */
  getReactionTorque(inv_dt: number): number {
    return 0.0;
  }

  /**
   * Runs at the start of every beat, before the awake islands are built. It
   * records the rope shortening (or lengthening when paying out) on the length
   * at the start of the beat, skipping the very first beat so that the initial
   * rope length is kept. The winch moves the attached bodies through the
   * position solver rather than through their own velocity, so a body hanging
   * from an active winch would otherwise fall asleep and the joint would never
   * be solved again; the bodies are woken up here and kept awake while the
   * winch is hauling in or paying out and the rope is taking their weight.
   */
  initAwake(step: TimeStep): void {
    if (!this.m_firstStep) {
      this.m_maxLength -= this.m_pullRate * step.dt;
    }
    this.m_firstStep = false;

    if (this.m_pullRate === 0.0) {
      return;
    }

    const length = Vec2.distance(
      this.m_bodyA.getWorldPoint(this.m_localAnchorA),
      this.m_bodyB.getWorldPoint(this.m_localAnchorB),
    );

    // Only keep bodies awake while the rope is actually taut against them.
    if (length < this.m_maxLength - Settings.linearSlop) {
      return;
    }

    if (this.m_bodyA.isDynamic()) {
      this.m_bodyA.setAwake(true);
    }
    if (this.m_bodyB.isDynamic()) {
      this.m_bodyB.setAwake(true);
    }
  }

  initVelocityConstraints(step: TimeStep): void {
    this.m_slackSolved = false;

    this.m_localCenterA = this.m_bodyA.m_sweep.localCenter;
    this.m_localCenterB = this.m_bodyB.m_sweep.localCenter;
    this.m_invMassA = this.m_bodyA.m_invMass;
    this.m_invMassB = this.m_bodyB.m_invMass;
    this.m_invIA = this.m_bodyA.m_invI;
    this.m_invIB = this.m_bodyB.m_invI;

    const cA = this.m_bodyA.c_position.c;
    const aA = this.m_bodyA.c_position.a;
    const vA = this.m_bodyA.c_velocity.v;
    let wA = this.m_bodyA.c_velocity.w;

    const cB = this.m_bodyB.c_position.c;
    const aB = this.m_bodyB.c_position.a;
    const vB = this.m_bodyB.c_velocity.v;
    let wB = this.m_bodyB.c_velocity.w;

    const qA = Rot.neo(aA);
    const qB = Rot.neo(aB);

    this.m_rA = Rot.mulSub(qA, this.m_localAnchorA, this.m_localCenterA);
    this.m_rB = Rot.mulSub(qB, this.m_localAnchorB, this.m_localCenterB);
    this.m_u = Vec2.zero();
    this.m_u.addCombine(1, cB, 1, this.m_rB);
    this.m_u.subCombine(1, cA, 1, this.m_rA);

    this.m_length = this.m_u.length();

    const C = this.m_length - this.m_maxLength;
    if (C > 0.0) {
      this.m_state = LimitState.atUpperLimit;
    } else {
      this.m_state = LimitState.inactiveLimit;
    }

    if (this.m_length > Settings.linearSlop) {
      this.m_u.mul(1.0 / this.m_length);
    } else {
      this.m_u.setZero();
      this.m_mass = 0.0;
      this.m_impulse = 0.0;
      return;
    }

    // Compute effective mass.
    const crA = Vec2.crossVec2Vec2(this.m_rA, this.m_u);
    const crB = Vec2.crossVec2Vec2(this.m_rB, this.m_u);
    const invMass = this.m_invMassA + this.m_invIA * crA * crA + this.m_invMassB + this.m_invIB * crB * crB;

    this.m_mass = invMass != 0.0 ? 1.0 / invMass : 0.0;

    if (step.warmStarting) {
      // Scale the impulse to support a variable time step.
      this.m_impulse *= step.dtRatio;

      const P = Vec2.mulNumVec2(this.m_impulse, this.m_u);

      vA.subMul(this.m_invMassA, P);
      wA -= this.m_invIA * Vec2.crossVec2Vec2(this.m_rA, P);

      vB.addMul(this.m_invMassB, P);
      wB += this.m_invIB * Vec2.crossVec2Vec2(this.m_rB, P);
    } else {
      this.m_impulse = 0.0;
    }

    this.m_bodyA.c_velocity.v.setVec2(vA);
    this.m_bodyA.c_velocity.w = wA;
    this.m_bodyB.c_velocity.v.setVec2(vB);
    this.m_bodyB.c_velocity.w = wB;
  }

  solveVelocityConstraints(step: TimeStep): void {
    const vA = this.m_bodyA.c_velocity.v;
    let wA = this.m_bodyA.c_velocity.w;
    const vB = this.m_bodyB.c_velocity.v;
    let wB = this.m_bodyB.c_velocity.w;

    // A slack rope does not constrain the motion, but a body that simply hangs
    // from the rope is positioned by the winch: drop the velocity that gravity
    // accumulated during the beat so the body follows the rope length instead
    // of accelerating through it. The accumulated rope impulse is discarded.
    if (this.m_state != LimitState.atUpperLimit) {
      this.m_impulse = 0.0;
      if (this.m_bodyA.isDynamic()) {
        vA.setZero();
      }
      if (this.m_bodyB.isDynamic()) {
        vB.setZero();
      }
      this.m_bodyA.c_velocity.v = vA;
      this.m_bodyA.c_velocity.w = wA;
      this.m_bodyB.c_velocity.v = vB;
      this.m_bodyB.c_velocity.w = wB;
      return;
    }

    // Cdot = dot(u, v + cross(w, r))
    const vpA = Vec2.addCrossNumVec2(vA, wA, this.m_rA);
    const vpB = Vec2.addCrossNumVec2(vB, wB, this.m_rB);
    const Cdot = Vec2.dot(this.m_u, Vec2.sub(vpB, vpA));

    let impulse = -this.m_mass * Cdot;
    const oldImpulse = this.m_impulse;
    this.m_impulse = math_min(0.0, this.m_impulse + impulse);
    impulse = this.m_impulse - oldImpulse;

    const P = Vec2.mulNumVec2(impulse, this.m_u);
    vA.subMul(this.m_invMassA, P);
    wA -= this.m_invIA * Vec2.crossVec2Vec2(this.m_rA, P);
    vB.addMul(this.m_invMassB, P);
    wB += this.m_invIB * Vec2.crossVec2Vec2(this.m_rB, P);

    this.m_bodyA.c_velocity.v = vA;
    this.m_bodyA.c_velocity.w = wA;
    this.m_bodyB.c_velocity.v = vB;
    this.m_bodyB.c_velocity.w = wB;
  }

  /**
   * This returns true if the position errors are within tolerance.
   */
  solvePositionConstraints(step: TimeStep): boolean {
    const cA = this.m_bodyA.c_position.c;
    let aA = this.m_bodyA.c_position.a;
    const cB = this.m_bodyB.c_position.c;
    let aB = this.m_bodyB.c_position.a;

    const qA = Rot.neo(aA);
    const qB = Rot.neo(aB);

    const rA = Rot.mulSub(qA, this.m_localAnchorA, this.m_localCenterA);
    const rB = Rot.mulSub(qB, this.m_localAnchorB, this.m_localCenterB);
    const u = Vec2.zero();
    u.addCombine(1, cB, 1, rB);
    u.subCombine(1, cA, 1, rA);

    const length = u.normalize();
    const C = length - this.m_maxLength;

    if (math_abs(C) <= Settings.linearSlop) {
      return true;
    }

    if (C > 0.0) {
      // Taut rope: enforce the maximum distance as a hard constraint. The
      // standard per-iteration correction cap would leave a slowly winched
      // rope perpetually stretched, so the full over-length is corrected here.
      const impulse = -this.m_mass * C;
      const P = Vec2.mulNumVec2(impulse, u);

      cA.subMul(this.m_invMassA, P);
      aA -= this.m_invIA * Vec2.crossVec2Vec2(rA, P);
      cB.addMul(this.m_invMassB, P);
      aB += this.m_invIB * Vec2.crossVec2Vec2(rB, P);

      this.m_bodyA.c_position.c.setVec2(cA);
      this.m_bodyA.c_position.a = aA;
      this.m_bodyB.c_position.c.setVec2(cB);
      this.m_bodyB.c_position.a = aB;

      return false;
    }

    // Slack rope: it cannot pull the bodies together. A dynamic body hanging
    // from a slack rope drops under gravity and takes up the slack, so on the
    // first position iteration of the beat project each dynamic body so its
    // anchor lies exactly on the rope-length sphere. Later iterations leave
    // the now-positioned bodies untouched.
    if (!this.m_slackSolved) {
      this.m_slackSolved = true;
      this.projectToRopeLimit();
    }
    return true;
  }

  /**
   * Moves every dynamic body so its anchor sits on the sphere of the current
   * rope length around the other body's anchor, taking up the slack along the
   * line between the anchors. Static bodies are not moved. The body is
   * positioned absolutely (not shifted from its gravity-integrated location),
   * so the winch fully determines where a hanging body rests rather than
   * adding to the free-fall displacement.
   */
  private projectToRopeLimit(): void {
    const project = (body: Body, localAnchor: Vec2, other: Body, otherLocalAnchor: Vec2): void => {
      if (!body.isDynamic()) {
        return;
      }

      const otherAnchor = other.getWorldPoint(otherLocalAnchor);
      const center = body.c_position.c;
      const rotation = Rot.neo(body.c_position.a);
      const anchorOffset = Rot.mulVec2(rotation, localAnchor).sub(body.m_sweep.localCenter);

      const selfAnchor = Vec2.add(center, anchorOffset);
      const delta = Vec2.sub(selfAnchor, otherAnchor);
      const distance = delta.length();

      // Coincident anchors cannot define a direction: leave the body alone.
      if (distance <= Settings.linearSlop) {
        return;
      }

      // Only take up slack (move the anchor out to the rope length); never
      // pull an already-taut rope inward here.
      if (distance < this.m_maxLength) {
        delta.mul(1.0 / distance);
        const targetAnchor = Vec2.combine(1, otherAnchor, this.m_maxLength, delta);
        // The anchor is offset from the center by a fixed local vector, so the
        // center is placed at the target anchor minus that offset.
        center.setVec2(Vec2.sub(targetAnchor, anchorOffset));
      }
    };

    project(this.m_bodyA, this.m_localAnchorA, this.m_bodyB, this.m_localAnchorB);
    project(this.m_bodyB, this.m_localAnchorB, this.m_bodyA, this.m_localAnchorA);
  }
}

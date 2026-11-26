/** A three.js model of a robot whose joints follow a joint vector. */

import {
  BoxGeometry,
  Color,
  CylinderGeometry,
  Group,
  Mesh,
  MeshStandardMaterial,
  Quaternion,
  SphereGeometry,
  Vector3,
  type Object3D,
} from 'three';
import { computeChainOffsets, type RobotModel, type Triple } from '../robots/models';
import { at } from '../timeparam/vector';

const UP = new Vector3(0, 1, 0);

/** Returns a cylinder whose axis runs from `start` to `end`. */
function buildRod(
  start: Vector3,
  end: Vector3,
  radius: number,
  material: MeshStandardMaterial,
): Mesh {
  const length = start.distanceTo(end);
  const rod = new Mesh(new CylinderGeometry(radius, radius, length, 20), material);
  rod.position.copy(start).add(end).multiplyScalar(0.5);
  if (length > 0) {
    rod.quaternion.setFromUnitVectors(UP, end.clone().sub(start).normalize());
  }
  return rod;
}

/** Returns a short drum on the joint axis, the visual cue for a revolute joint. */
function buildJointDrum(axis: Triple, radius: number, material: MeshStandardMaterial): Mesh {
  const drum = new Mesh(
    new CylinderGeometry(radius * 1.25, radius * 1.25, radius * 2.4, 24),
    material,
  );
  drum.quaternion.setFromUnitVectors(UP, new Vector3(...axis));
  return drum;
}

export class RobotView {
  readonly root = new Group();
  private readonly rotors: { group: Group; axis: Vector3 }[] = [];
  private readonly linkMaterial: MeshStandardMaterial;
  private readonly jointMaterial: MeshStandardMaterial;
  private readonly bodyMaterial: MeshStandardMaterial;

  constructor(
    private readonly model: RobotModel,
    color: string,
    bodyColor: string,
  ) {
    const tint = new Color(color);
    this.linkMaterial = new MeshStandardMaterial({ color: tint, metalness: 0.2, roughness: 0.45 });
    this.jointMaterial = new MeshStandardMaterial({
      color: tint.clone().multiplyScalar(0.55),
      metalness: 0.3,
      roughness: 0.5,
    });
    this.bodyMaterial = new MeshStandardMaterial({
      color: bodyColor,
      metalness: 0.1,
      roughness: 0.7,
    });
    this.buildBody();
    model.chains.forEach((chain) => {
      let parent: Object3D = this.root;
      const base = new Group();
      base.position.set(...chain.basePosition);
      parent.add(base);
      parent = base;
      chain.joints.forEach((joint) => {
        const origin = new Vector3(...joint.origin);
        if (origin.length() > 0) {
          parent.add(buildRod(new Vector3(), origin, joint.linkRadius, this.linkMaterial));
        }
        const mount = new Group();
        mount.position.copy(origin);
        parent.add(mount);
        mount.add(buildJointDrum(joint.axis, joint.linkRadius, this.jointMaterial));
        const rotor = new Group();
        mount.add(rotor);
        this.rotors.push({ group: rotor, axis: new Vector3(...joint.axis) });
        parent = rotor;
      });
      const tool = new Vector3(...chain.toolOffset);
      parent.add(buildRod(new Vector3(), tool, 0.02, this.linkMaterial));
      const tip = new Mesh(new SphereGeometry(0.03, 20, 12), this.jointMaterial);
      tip.position.copy(tool);
      parent.add(tip);
    });
    this.setJoints(model.homePose);
  }

  /** Adds the static pedestal or humanoid torso, which no joint moves. */
  private buildBody(): void {
    if (!this.model.hasHumanoidBody) {
      const pedestal = new Mesh(new CylinderGeometry(0.11, 0.13, 0.08, 32), this.bodyMaterial);
      pedestal.position.set(0, 0, 0.04);
      pedestal.quaternion.setFromUnitVectors(UP, new Vector3(0, 0, 1));
      this.root.add(pedestal);
      return;
    }
    const torso = new Mesh(new BoxGeometry(0.2, 0.36, 0.5), this.bodyMaterial);
    torso.position.set(0, 0, 1.17);
    const shoulders = buildRod(
      new Vector3(0, -0.24, 1.38),
      new Vector3(0, 0.24, 1.38),
      0.05,
      this.bodyMaterial,
    );
    const neck = buildRod(
      new Vector3(0, 0, 1.42),
      new Vector3(0, 0, 1.5),
      0.035,
      this.bodyMaterial,
    );
    const head = new Mesh(new SphereGeometry(0.1, 32, 16), this.bodyMaterial);
    head.position.set(0, 0, 1.6);
    const visor = new Mesh(new BoxGeometry(0.03, 0.14, 0.05), this.jointMaterial);
    visor.position.set(0.09, 0, 1.61);
    const pelvis = new Mesh(new BoxGeometry(0.18, 0.3, 0.12), this.bodyMaterial);
    pelvis.position.set(0, 0, 0.88);
    const legs = [-0.09, 0.09].flatMap((side) => [
      buildRod(new Vector3(0, side, 0.84), new Vector3(0.03, side, 0.45), 0.055, this.bodyMaterial),
      buildRod(new Vector3(0.03, side, 0.45), new Vector3(0, side, 0.06), 0.05, this.bodyMaterial),
    ]);
    const feet = [-0.09, 0.09].map((side) => {
      const foot = new Mesh(new BoxGeometry(0.22, 0.1, 0.05), this.bodyMaterial);
      foot.position.set(0.04, side, 0.025);
      return foot;
    });
    this.root.add(torso, shoulders, neck, head, visor, pelvis, ...legs, ...feet);
  }

  setJoints(joints: readonly number[]): void {
    const offsets = computeChainOffsets(this.model);
    let rotorIndex = 0;
    this.model.chains.forEach((chain, chainIndex) => {
      chain.joints.forEach((_, jointIndex) => {
        const rotor = at(this.rotors, rotorIndex);
        rotor.group.quaternion.copy(
          new Quaternion().setFromAxisAngle(
            rotor.axis,
            at(joints, at(offsets, chainIndex) + jointIndex),
          ),
        );
        rotorIndex++;
      });
    });
  }

  /** Makes the arm see-through, so overlaid robots stay readable. */
  setOpacity(opacity: number): void {
    for (const material of [this.linkMaterial, this.jointMaterial, this.bodyMaterial]) {
      material.transparent = opacity < 1;
      material.opacity = opacity;
      material.depthWrite = opacity >= 1;
    }
  }
}

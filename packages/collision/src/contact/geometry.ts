export interface ContactGeometry {
  a: number;
  b: number;
  nx: number;
  ny: number;
  nz: number;
  depth: number;
  feature: number;
  restGap?: number;
  material?: import("../material/material.js").MixedMaterial;
  subshapeA: number;
  subshapeB: number;
  rax: number;
  ray: number;
  raz: number;
  rbx: number;
  rby: number;
  rbz: number;
  friction: number;
  restitution: number;
  sensor: boolean;
}
export function createContactGeometry(): ContactGeometry {
  return {
    a: 0,
    b: 0,
    nx: 0,
    ny: 0,
    nz: 0,
    depth: 0,
    feature: 0,
    subshapeA: 0,
    subshapeB: 0,
    rax: 0,
    ray: 0,
    raz: 0,
    rbx: 0,
    rby: 0,
    rbz: 0,
    friction: 0,
    restitution: 0,
    sensor: false,
  };
}
export type ContactVisitor = (contact: Readonly<ContactGeometry>) => void;

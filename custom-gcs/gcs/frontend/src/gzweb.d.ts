// gzweb (Gazebo's browser viewer, npm "gzweb") ships no type declarations.
// Only the part Sim3DPanel uses -- see node_modules/gzweb/src/SceneManager.ts.
declare module "gzweb" {
  import type { Observable } from "rxjs";

  export interface SceneManagerConfig {
    elementId?: string;
    websocketUrl?: string;
    websocketKey?: string;
    enableLights?: boolean;
  }

  export class SceneManager {
    constructor(config?: SceneManagerConfig);
    destroy(): void;
    resize(): void;
    resetView(): void;
    follow(entityName: string): void;
    moveTo(entityName: string): void;
    thirdPersonFollow(entityName: string): void;
    getConnectionStatusAsObservable(): Observable<boolean>;
  }
}

// three.js (gzweb's own dependency, the same module instance) ships no types
// here either. Only what Sim3DPanel's drone marker and top view use.
declare module "three" {
  type Vec3 = { x: number; y: number; z: number; set(x: number, y: number, z: number): void };
  export class Object3D {
    position: Vec3;
    rotation: Vec3;
    name: string;
    renderOrder: number;
    add(...o: Object3D[]): this;
  }
  export class Group extends Object3D {}
  export class Mesh extends Object3D {
    constructor(geometry?: unknown, material?: unknown);
  }
  export class RingGeometry {
    constructor(inner?: number, outer?: number, segments?: number);
  }
  export class CylinderGeometry {
    constructor(top?: number, bottom?: number, height?: number, segments?: number);
  }
  export class MeshBasicMaterial {
    constructor(params?: Record<string, unknown>);
  }
  export const DoubleSide: number;
  export class Box3 {
    min: { x: number; y: number; z: number };
    max: { x: number; y: number; z: number };
    setFromObject(o: unknown): this;
  }
}

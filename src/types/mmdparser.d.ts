declare module 'three/examples/jsm/libs/mmdparser.module.js' {
  export class Parser {
    parsePmx(buffer: ArrayBuffer, forMeshBuilder?: boolean): unknown;
    parsePmd(buffer: ArrayBuffer, forMeshBuilder?: boolean): unknown;
  }
  export const MMDParser: {
    Parser: typeof Parser;
  };
}

declare module 'three/addons/libs/mmdparser.module.js' {
  export * from 'three/examples/jsm/libs/mmdparser.module.js';
}

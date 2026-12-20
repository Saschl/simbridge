import { IKernelFunctionThis } from 'gpu.js';

type TerrainSampleBounds = [left: number, top: number, right: number, bottom: number];

export function terrainSampleBounds(left: number, top: number, width: number, height: number): TerrainSampleBounds {
  return [left, top, left + width, top + height];
}

// GPU.js cannot pass memory-optimized textures to helpers. Return the column,
// row and detail flag as a vector so each kernel can read the selected texture.
export function terrainSampleCoordinates(
  x: number,
  y: number,
  bounds: TerrainSampleBounds,
  packed: boolean,
): [column: number, row: number, detail: number] {
  const stride = packed ? 2 : 1;
  if (x >= bounds[0] && y >= bounds[1] && x < bounds[2] && y < bounds[3]) {
    return [(x - bounds[0]) * stride, y - bounds[1], 1];
  }
  return [Math.floor(x / 2) * stride, Math.floor(y / 2), 0];
}

/**
 * Rebuilds one signed 16-bit elevation from its low and high byte, each read as byte / 255.
 * Values from 32768 up are the negative half: water (-1) is stored as 255, 255.
 */
export function decodeTerrainElevation(lowChannel: number, highChannel: number): number {
  const low = Math.round(lowChannel * 255);
  const high = Math.round(highChannel * 255);
  const value = low + high * 256;
  return value >= 32768 ? value - 65536 : value;
}

/** Self-test kernel: reads one packed elevation exactly the way the terrain kernels index it. */
export function readPackedTerrainElevation(this: IKernelFunctionThis, map: number[][]): number {
  return decodeTerrainElevation(map[this.thread.y][this.thread.x * 2], map[this.thread.y][this.thread.x * 2 + 1]);
}

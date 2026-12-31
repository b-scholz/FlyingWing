// the usual printer of a brand for a design's build volume [width, depth, height]; beds: printer -> its own (bambu.js: BAMBU_BEDS, prusa.js: PRUSA_BEDS);
// first: the ones to prefer, the first of them if none has that volume
export const printerFor = (bed, beds, first = beds["X1 Carbon"] ? ["X1 Carbon", "A1"] : ["CORE One", "MK4S"]) => [...first, ...Object.keys(beds)].find((p) => String(beds[p]) === String(bed)) || first[0];
// the printers a design is meant for, by slicer: the brand whose printer has the design's build volume, and its models that hold it;
// none (another brand): {}. all: { bambu: BAMBU_BEDS, prusa: PRUSA_BEDS }
export function printersOf(bed, all) {
  const out = {};
  for (const slicer of ["bambu", "prusa"]) {
    const beds = all[slicer], names = Object.keys(beds);
    if (bed && names.some((p) => String(beds[p]) === String(bed))) out[slicer] = names.filter((p) => beds[p].every((v, i) => v >= bed[i]));
  }
  return out;
}

// the usual printer of a brand for a design's build volume [width, depth, height]; beds: printer -> its own (bambu.js: BAMBU_BEDS, prusa.js: PRUSA_BEDS);
// first: the ones to prefer, the first of them if none has that volume
export const printerFor = (bed, beds, first = beds["X1 Carbon"] ? ["X1 Carbon", "A1"] : ["CORE One", "MK4S"]) => [...first, ...Object.keys(beds)].find((p) => String(beds[p]) === String(bed)) || first[0];

// the usual Bambu Lab printer for a design's build volume [width, depth, height]; beds: printer -> its own (bambu.js: BAMBU_BEDS)
export const printerFor = (bed, beds) => ["X1 Carbon", "A1", ...Object.keys(beds)].find((p) => String(beds[p]) === String(bed)) || "X1 Carbon";
